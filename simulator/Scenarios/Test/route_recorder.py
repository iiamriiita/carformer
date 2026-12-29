"""
route_recorder.py — Drive-and-record a quadrant's route, then auto-densify it.

One-stop replacement for the two-step PVHA workflow
(waypoint_recorder.py -> densify_route.py) for quadrants whose maps need
densely-captured waypoints to feed the lane walker reliably. You DRIVE the
ego (driver-eye camera, ambient autopilot traffic for realism), waypoints
are appended automatically every few metres of travel (plus manual G), and
when the session ends the just-recorded route is densified in-process via
densify_route.run() — writing both <quadrant>/route.json and
<quadrant>/route_dense.json.

First target: NVHA on Town03. Town03's intersection graph is denser than
Town07's; sparse input waypoints there cause the lane walker to densify
onto the wrong branch. Auto-capture (default every 5 m, denser than PVHA's
manual cadence) keeps the input dense enough to disambiguate junctions.

Shared infra is imported, not duplicated:
  - common.{world,ego,camera}        — connection, ego spawn, camera attach
  - waypoint_recorder.Marks          — ego/parking/route marks + undo + resume
  - drive_test.four_wheeled_blueprints — ambient-traffic blueprint filter
  - densify_route.run                — end-of-session densification

Defaults to localhost:2000 (assumes the SSH tunnel — see Scenarios/CLAUDE.md).
Run from inside the project venv (Python 3.12 on the laptop; 3.10 on the
workstation — the source is 3.10-compatible).

A top-view minimap (right-hand side panel) shows the whole map's road network
with a live green ego dot (+ heading), so you can see where on the map you are
while recording. Hide it with --no-minimap. Ambient traffic is OFF by default
(--num-npcs N to add it).

Usage:
    python Test/route_recorder.py --quadrant NVHA --map Town03 --auto-capture-m 5
    python Test/route_recorder.py --quadrant NVHA                 # map from NVHA/config.yaml
    python Test/route_recorder.py --quadrant NVHA --resume ../NVHA/route.json
    python Test/route_recorder.py --quadrant NVHA --num-npcs 15        # add ambient traffic
    python Test/route_recorder.py --quadrant NVHA --auto-capture-m 0   # manual G only
    python Test/route_recorder.py --quadrant NVHA --no-densify-on-save # route.json only

Driving controls (same mapping as the runner / waypoint_recorder):
    W / Up           — throttle
    S / Down / Space — brake
    A / Left, D / Right — steer
    R                — toggle reverse
    Esc / Q          — quit (saves + densifies on the way out)

Marking keys (all act on the EGO's current transform):
    E  — set ego_spawn pose
    P  — set parking spot pose (radius 5.0 m)
    G  — append a route waypoint now (also resets the auto-capture counter)
    U  — undo the most recent mark
    Z  — save to --output now
    O  — print current state JSON to stdout

Route data is x/y/z/yaw from the ego's transform only — no throttle/brake/steer.
"""

import argparse
import json
import math
import os
import random
import sys
import time
from pathlib import Path

import carla
import pygame
import yaml

THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent
# Scenarios/ on the path for `common.*`; Test/ for the sibling tool modules
# (waypoint_recorder, drive_test, densify_route). Test/ is sys.path[0] when
# this file is run directly, but we add it explicitly so imports are robust.
sys.path.insert(0, str(SCENARIOS_DIR))
sys.path.insert(0, str(THIS_DIR))

from common import camera as camera_mod
from common import ego as ego_mod
from common import world as world_mod

import densify_route
from drive_test import (
    four_wheeled_blueprints,
    build_minimap,
    MINIMAP_PANEL_W,
    MINIMAP_MARGIN,
    MINIMAP_NPC_REFRESH_S,
)
from waypoint_recorder import Marks, pose_dict_from_transform, PARKING_RADIUS_M


# ----- Defaults -----------------------------------------------------------
DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_NUM_NPCS = 0       # ambient traffic off by default; pass --num-npcs N to enable
DEFAULT_AUTO_CAPTURE_M = 5.0
FLASH_SECONDS = 2.0


# ----- Atomic save --------------------------------------------------------
def atomic_save_route(path, marks, map_name):
    """Write the route JSON via <path>.tmp then os.replace — never corrupts
    the file on crash. Same shape waypoint_recorder writes."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(marks.to_dict(map_name), f, indent=2)
        f.write("\n")
    os.replace(tmp, path)
    marks.dirty = False


# ----- Ambient traffic ----------------------------------------------------
# Same pattern as drive_test.py; reuses its four_wheeled_blueprints() filter
# but prints with the [route_recorder] prefix per this tool's convention.
def spawn_traffic(client, world, tm, num_npcs, ego_spawn_index):
    """Spawn up to num_npcs autopilot vehicles at random unused spawn points.
    Returns the list of successfully spawned NPC actors."""
    npcs = []
    if num_npcs <= 0:
        print("[route_recorder] spawned 0 NPCs (traffic disabled)")
        return npcs

    blueprints = four_wheeled_blueprints(world)
    if not blueprints:
        print("[route_recorder] no four-wheeled vehicle blueprints available; "
              "skipping traffic")
        return npcs

    spawn_points = world.get_map().get_spawn_points()
    candidates = [sp for i, sp in enumerate(spawn_points) if i != ego_spawn_index]
    random.shuffle(candidates)

    for sp in candidates[:num_npcs]:
        bp = random.choice(blueprints)
        if bp.has_attribute("color"):
            colors = bp.get_attribute("color").recommended_values
            if colors:
                bp.set_attribute("color", random.choice(colors))
        bp.set_attribute("role_name", "autopilot")
        npc = world.try_spawn_actor(bp, sp)
        if npc is not None:
            npc.set_autopilot(True, tm.get_port())
            npcs.append(npc)

    tm.global_percentage_speed_difference(0)
    print(f"[route_recorder] spawned {len(npcs)}/{num_npcs} NPCs")
    return npcs


def destroy_traffic(client, npcs):
    """Batch-destroy all spawned NPCs."""
    if not npcs:
        return
    try:
        client.apply_batch([carla.command.DestroyActor(n) for n in npcs])
        print(f"[route_recorder] destroyed {len(npcs)} NPCs")
    except Exception as e:
        print(f"[route_recorder] (traffic destroy error: {e}); "
              f"falling back to per-actor")
        for n in npcs:
            try:
                n.destroy()
            except Exception:
                pass


# ----- Quadrant scaffolding -----------------------------------------------
def resolve_map_and_bootstrap(quadrant_dir, quadrant, map_arg):
    """Resolve the map name (from --map or <quadrant>/config.yaml) and, if the
    config.yaml is absent, create a minimal stub before connecting to CARLA.
    Returns the resolved map name."""
    config_path = quadrant_dir / "config.yaml"

    cfg_map = None
    if config_path.is_file():
        with open(config_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        cfg_map = cfg.get("map")

    chosen_map = map_arg or cfg_map
    if not chosen_map:
        raise SystemExit(
            f"[route_recorder] cannot determine map: {config_path} is absent "
            f"or has no 'map' field, and --map was not given. Pass --map.")

    if not config_path.is_file():
        quadrant_dir.mkdir(parents=True, exist_ok=True)
        stub = {
            "id": quadrant,
            "name": f"{quadrant} (autogenerated stub -- fill in)",
            "map": chosen_map,
            "route_file": "route.json",
        }
        with open(config_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(stub, f, sort_keys=False)
        print(f"[route_recorder] created {config_path} "
              f"(minimal stub; edit later)")

    return chosen_map


# ----- Args ---------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="Drive-and-record a quadrant's route, then auto-densify it.")
    p.add_argument("--quadrant", required=True,
                   help="Quadrant folder name, e.g. NVHA.")
    p.add_argument("--map", default=None,
                   help="Map name. Default: read <quadrant>/config.yaml's "
                        "'map'. Required if config.yaml is absent or has no "
                        "map field.")
    p.add_argument("--output", default=None,
                   help="Where to save the route JSON "
                        "(default <quadrant>/route.json).")
    p.add_argument("--resume", default=None,
                   help="Existing route.json to continue from. Spawns at its "
                        "LAST route waypoint instead of ego_spawn, so a path "
                        "can be extended across sessions.")
    p.add_argument("--spawn-index", type=int, default=0,
                   help="CARLA map spawn-point index for the ego (default 0). "
                        "Used only when --resume is not given.")
    p.add_argument("--auto-capture-m", type=float, default=DEFAULT_AUTO_CAPTURE_M,
                   help="Auto-append a route waypoint every N metres of "
                        f"forward travel (default {DEFAULT_AUTO_CAPTURE_M}). "
                        "G still force-adds manually. 0 = manual G only.")
    p.add_argument("--num-npcs", type=int, default=DEFAULT_NUM_NPCS,
                   help=f"Ambient autopilot vehicles during recording "
                        f"(default {DEFAULT_NUM_NPCS} = off; pass N to enable).")
    p.add_argument("--no-minimap", action="store_true",
                   help="Hide the top-view minimap side panel (camera only).")
    p.add_argument("--densify-on-save", action=argparse.BooleanOptionalAction,
                   default=True,
                   help="Densify the route at end of session, writing "
                        "<quadrant>/route_dense.json (default: on; "
                        "--no-densify-on-save writes route.json only).")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--width", type=int, default=None,
                   help="Camera/pygame width (default from camera.py).")
    p.add_argument("--height", type=int, default=None,
                   help="Camera/pygame height (default from camera.py).")
    p.add_argument("--sensor-tick", type=float, default=None,
                   help="Seconds between camera frames server-side (default "
                        "from camera.py, ~10 FPS). Lower it (e.g. 0.033 ~30 "
                        "FPS) for a smoother feed onsite; raise it for low "
                        "bandwidth.")
    return p.parse_args()


# ----- Main ---------------------------------------------------------------
def main():
    args = parse_args()

    quadrant_dir = SCENARIOS_DIR / args.quadrant
    chosen_map = resolve_map_and_bootstrap(quadrant_dir, args.quadrant, args.map)

    output_path = Path(args.output) if args.output else (quadrant_dir / "route.json")

    # Load any --resume route before connecting (no CARLA needed for this).
    marks = Marks()
    resume_tail_pose = None
    if args.resume:
        resume_path = Path(args.resume)
        if resume_path.is_file():
            with open(resume_path, "r", encoding="utf-8") as f:
                marks.load_from_dict(json.load(f))
            print(f"[route_recorder] resumed from {resume_path}: "
                  f"{marks.summary()}")
            if marks.route:
                resume_tail_pose = dict(marks.route[-1])
            else:
                print("[route_recorder] resumed route is empty; "
                      "falling back to --spawn-index.")
        else:
            print(f"[route_recorder] --resume {resume_path} not found; "
                  f"starting empty.")

    client = None
    vehicle = None
    camera = None
    npcs = []

    try:
        client, world = world_mod.connect(
            host=args.host, port=args.port,
            expect_map=chosen_map, auto_switch=True,
        )
        map_name = world.get_map().name
        print(f"[route_recorder] map: {map_name}")

        # Spawn pose: resume tail, else a map spawn point.
        spawn_points = world.get_map().get_spawn_points()
        if resume_tail_pose is not None:
            spawn_pose = {
                "x": resume_tail_pose["x"],
                "y": resume_tail_pose["y"],
                "z": resume_tail_pose.get("z", 0.0),
                "yaw": resume_tail_pose.get("yaw", 0.0),
            }
            ego_spawn_index = -1
            print("[route_recorder] spawning ego at the last waypoint of the "
                  "resumed route.")
        else:
            if not spawn_points:
                raise SystemExit("[route_recorder] map has no spawn points; "
                                 "cannot spawn ego.")
            idx = max(0, min(args.spawn_index, len(spawn_points) - 1))
            sp = spawn_points[idx]
            spawn_pose = {
                "x": sp.location.x, "y": sp.location.y,
                "z": sp.location.z, "yaw": sp.rotation.yaw,
            }
            ego_spawn_index = idx
            print(f"[route_recorder] spawning ego at spawn_points[{idx}] of "
                  f"{len(spawn_points)}.")

        vehicle = ego_mod.spawn_ego(world, spawn_pose)

        cam_kwargs = {}
        if args.width is not None:
            cam_kwargs["width"] = args.width
        if args.height is not None:
            cam_kwargs["height"] = args.height
        if args.sensor_tick is not None:
            cam_kwargs["sensor_tick"] = args.sensor_tick
        camera, stream = camera_mod.attach(world, vehicle, **cam_kwargs)

        tm = client.get_trafficmanager()
        npcs = spawn_traffic(client, world, tm, args.num_npcs, ego_spawn_index)

        pygame.init()
        width = args.width if args.width is not None else camera_mod.DEFAULT_WIDTH
        height = args.height if args.height is not None else camera_mod.DEFAULT_HEIGHT

        # Top-view minimap (right side panel): static road network drawn once
        # (zero per-frame CARLA cost), with a live green ego dot + heading.
        # Same helper as drive_test.py. Falls back to camera-only if the map
        # exposes no waypoints.
        minimap = None
        panel_w = 0
        if not args.no_minimap:
            minimap = build_minimap(world, MINIMAP_PANEL_W, height)
            if minimap is not None:
                panel_w = MINIMAP_PANEL_W
                print("[route_recorder] top-view minimap enabled (right panel)")
            else:
                print("[route_recorder] minimap unavailable (no map "
                      "waypoints); camera only")

        display = pygame.display.set_mode((width + panel_w, height))
        pygame.display.set_caption(f"CARLA route recorder — {args.quadrant} "
                                   f"({map_name})")
        clock = pygame.time.Clock()
        font = pygame.font.SysFont("monospace", 14)

        flash_msg = ""
        flash_until = 0.0

        def flash(msg, echo=True):
            nonlocal flash_msg, flash_until
            flash_msg = msg
            flash_until = time.monotonic() + FLASH_SECONDS
            if echo:
                print(msg)

        auto_capture_m = args.auto_capture_m
        auto_str = f"{auto_capture_m:.1f} m" if auto_capture_m > 0 else "off (G only)"

        print("[route_recorder] driving: WASD/arrows = drive, Space = brake, "
              "R = reverse, Esc/Q quit")
        print("[route_recorder] marks: E=ego_spawn P=parking G=route U=undo "
              "Z=save O=print")
        print(f"[route_recorder] auto-capture every {auto_str}; "
              f"densify-on-save={args.densify_on_save}")

        control = carla.VehicleControl()
        running = True

        # Auto-capture: accumulate path length since the last appended route
        # waypoint; cross --auto-capture-m -> append + reset.
        dist_since_capture = 0.0
        prev_loc_xy = None
        auto_count = 0

        # Minimap NPC dots are refreshed on a throttle (one snapshot RPC, not
        # one per NPC). With traffic off this stays an empty list.
        npc_screen_pts = []
        last_npc_refresh = 0.0

        while running:
            clock.tick(60)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_r:
                        control.reverse = not control.reverse
                        flash(f"R: reverse {'ON' if control.reverse else 'OFF'}")
                    elif event.key == pygame.K_e:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.set_ego(pose)
                        flash(f"E: ego_spawn at ({pose['x']:.1f}, "
                              f"{pose['y']:.1f}, {pose['z']:.1f}) "
                              f"yaw={pose['yaw']:.1f}")
                    elif event.key == pygame.K_p:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.set_parking(pose)
                        flash(f"P: parking at ({pose['x']:.1f}, "
                              f"{pose['y']:.1f}, {pose['z']:.1f}) "
                              f"yaw={pose['yaw']:.1f} r={PARKING_RADIUS_M}")
                    elif event.key == pygame.K_g:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.append_route(pose)
                        # Manual add resets the auto counter so manual and
                        # auto captures don't double up next to each other.
                        dist_since_capture = 0.0
                        flash(f"G: route +1 (now {len(marks.route)} pts)")
                    elif event.key == pygame.K_u:
                        undone = marks.undo()
                        if undone is None:
                            flash("U: nothing to undo")
                        else:
                            flash(f"U: undid last {undone}")
                    elif event.key == pygame.K_z:
                        atomic_save_route(output_path, marks, map_name)
                        flash(f"Z: saved -> {output_path}")
                    elif event.key == pygame.K_o:
                        print(json.dumps(marks.to_dict(map_name), indent=2))
                        flash("O: state printed to stdout")

            keys = pygame.key.get_pressed()
            ego_mod.apply_keyboard_control(vehicle, control, keys)

            tf = vehicle.get_transform()
            loc = tf.location
            yaw = tf.rotation.yaw
            vel = vehicle.get_velocity()
            speed_kmh = 3.6 * (vel.x ** 2 + vel.y ** 2 + vel.z ** 2) ** 0.5

            # Auto-capture accumulation (path length, not straight-line).
            if prev_loc_xy is not None:
                dist_since_capture += math.hypot(loc.x - prev_loc_xy[0],
                                                 loc.y - prev_loc_xy[1])
            prev_loc_xy = (loc.x, loc.y)
            if auto_capture_m > 0 and dist_since_capture >= auto_capture_m:
                marks.append_route(pose_dict_from_transform(tf))
                dist_since_capture = 0.0
                auto_count += 1
                # Low-verbosity: brief HUD flash always, full stdout line only
                # every 10th auto-capture (per-capture stdout would spam).
                flash(f"auto +1 (now {len(marks.route)} pts)", echo=False)
                if auto_count % 10 == 0:
                    print(f"[route_recorder] auto +1 (now {len(marks.route)} "
                          f"pts; {auto_count} auto-captures this session)")

            if stream.surface is not None:
                display.blit(stream.surface, (0, 0))
            else:
                display.fill((20, 20, 30))

            dirty_mark = " *" if marks.dirty else ""
            rev_mark = "  REV" if control.reverse else ""
            hud_lines = [
                f"Map: {map_name}   Quadrant: {args.quadrant}",
                f"Pos: ({loc.x:7.1f}, {loc.y:7.1f}, {loc.z:6.1f})  "
                f"yaw={yaw:6.1f}{rev_mark}",
                f"Speed: {speed_kmh:5.1f} km/h",
                f"Marks: {marks.summary()}{dirty_mark}",
                f"Auto-capture: {auto_str}   NPCs: {len(npcs)}",
                "WASD drive | Space brake | R reverse | Esc quit",
                "E=ego  P=park  G=route  U=undo  Z=save  O=print",
            ]
            now = time.monotonic()
            if flash_msg and now < flash_until:
                hud_lines.append(flash_msg)
            for i, line in enumerate(hud_lines):
                surf = font.render(line, True, (255, 255, 255))
                shadow = font.render(line, True, (0, 0, 0))
                display.blit(shadow, (11, 11 + i * 18))
                display.blit(surf, (10, 10 + i * 18))

            # Top-view minimap side panel: static road network + live green
            # ego dot (with heading) + any NPC dots.
            if minimap is not None:
                to_screen = minimap["to_screen"]
                panel = minimap["surface"].copy()

                if npcs and now - last_npc_refresh > MINIMAP_NPC_REFRESH_S:
                    last_npc_refresh = now
                    pts = []
                    try:
                        snapshot = world.get_snapshot()
                        for n in npcs:
                            asnap = snapshot.find(n.id)
                            if asnap is not None:
                                nl = asnap.get_transform().location
                                pts.append(to_screen(nl.x, nl.y))
                    except Exception:
                        pts = npc_screen_pts
                    npc_screen_pts = pts

                for (nx, ny) in npc_screen_pts:
                    pygame.draw.circle(panel, (255, 170, 40), (nx, ny), 3)

                ex, ey = to_screen(loc.x, loc.y)
                hx = ex + int(math.cos(math.radians(yaw)) * 14)
                hy = ey + int(math.sin(math.radians(yaw)) * 14)
                pygame.draw.line(panel, (0, 255, 120), (ex, ey), (hx, hy), 2)
                pygame.draw.circle(panel, (0, 255, 120), (ex, ey), 5)

                label = font.render("TOP VIEW  ego=green", True, (150, 160, 180))
                panel.blit(label, (MINIMAP_MARGIN, height - 22))

                display.blit(panel, (width, 0))
                pygame.draw.line(display, (60, 60, 70),
                                 (width, 0), (width, height), 1)

            pygame.display.flip()

    finally:
        # 1) Save on exit (Esc/Q, window close, exception) if anything changed.
        if marks.dirty:
            print(f"[route_recorder] saving on exit to {output_path} "
                  f"({marks.summary()})")
            try:
                atomic_save_route(output_path, marks, map_name)
            except Exception as e:
                print(f"[route_recorder] (save-on-exit error: {e})")

        # 2) Densify the recorded route in-process. Wrapped so a densify
        #    failure can never lose the already-saved route.json nor block
        #    actor cleanup below.
        if args.densify_on_save:
            standard_route = quadrant_dir / "route.json"
            if output_path.resolve() != standard_route.resolve():
                print(f"[route_recorder] note: densification reads "
                      f"{standard_route}, but --output was {output_path}.")
            if len(marks.route) < 2:
                print(f"[route_recorder] skipping densification — route has "
                      f"{len(marks.route)} waypoint(s); need >= 2.")
            else:
                print("[route_recorder] densifying recorded route via CARLA "
                      "lane walk (the window may appear frozen briefly) ...")
                try:
                    result = densify_route.run(
                        quadrant=args.quadrant,
                        host=args.host, port=args.port,
                    )
                    print(f"[route_recorder] densification complete -> "
                          f"{result['out_path']} ({result['n_samples']} "
                          f"samples)")
                except (Exception, SystemExit) as e:
                    print(f"[route_recorder] densification FAILED: {e}")
                    print(f"[route_recorder] recorded route is safe at "
                          f"{output_path}; re-run "
                          f"`python Test/densify_route.py --quadrant "
                          f"{args.quadrant}` later.")

        # 3) Cleanup, in order.
        if client is not None:
            destroy_traffic(client, npcs)
        if camera is not None:
            camera_mod.destroy(camera)
        if vehicle is not None:
            ego_mod.destroy(vehicle)
        pygame.quit()
        print("[route_recorder] quit")


if __name__ == "__main__":
    main()
