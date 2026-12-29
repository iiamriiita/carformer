"""
drive_test.py — Pure drive test for scouting a CARLA map.

Spawns an ego vehicle, attaches a driver-eye RGB camera, sprinkles the map with
autopilot ambient traffic, and lets you drive around with WASD while flipping
through weather/time-of-day presets on the fly. There is NO waypoint marking,
NO roadblock/coin placement, and NO JSON I/O — this is purely for exploring a
map by driving it and previewing lighting before committing to a
waypoint-recording pass.

First use case: scouting Town03 for the NVHA quadrant's 20-minute one-way route
through varied streets/intersections, and previewing what dusk and night look
like there.

A top-view minimap is drawn in a right-hand side panel: the whole map's road
network with a live green dot (+ heading) for the ego and orange dots for the
NPCs, so you can see where on the map you're driving. It's rendered
client-side from the map geometry (zero extra CARLA bandwidth). Hide it with
--no-minimap.

It reuses the same shared infrastructure as the rest of the pipeline:
  - common.world  — connection + (auto_switch) map loading
  - common.ego    — ego spawn + keyboard control
  - common.camera — driver-eye camera + frame streaming

Defaults to localhost:2000 (assumes the SSH tunnel — see Scenarios/CLAUDE.md).
Run from inside the project venv.

Usage:
    python Test/drive_test.py
    python Test/drive_test.py --map Town03 --num-npcs 20 --weather clearsunset
    python Test/drive_test.py --map Town03 --weather night --spawn-index 5
    python Test/drive_test.py --num-npcs 0          # no ambient traffic
    python Test/drive_test.py --sensor-tick 0.2     # ~5 FPS — less sticky over a slow tunnel

Driving controls (same mapping as the runner / waypoint_recorder):
    W / Up           — throttle
    S / Down / Space — brake
    A / Left, D / Right — steer
    R                — toggle reverse
    Esc / Q          — quit

Weather hotkeys (apply instantly, flash a HUD message):
    1 — clearnoon    (baseline daylight)
    2 — clearsunset  (dusk)
    3 — night
    4 — fog
    5 — hardrain
    6 — nightrain
"""

import argparse
import math
import random
import sys
import time
from pathlib import Path

import carla
import pygame

THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent
sys.path.insert(0, str(SCENARIOS_DIR))

from common import camera as camera_mod
from common import ego as ego_mod
from common import world as world_mod


# ----- Defaults -----------------------------------------------------------
DEFAULT_MAP = "Town03"
DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_NUM_NPCS = 20
DEFAULT_WEATHER = "clearnoon"

FLASH_SECONDS = 2.0

# Top-view minimap (right-hand side panel) tuning.
MINIMAP_PANEL_W = 360          # width of the side panel in pixels
MINIMAP_MARGIN = 14            # inner margin so roads don't touch the edge
MINIMAP_WP_SPACING_M = 3.0     # density of the road-network sample for drawing
MINIMAP_NPC_REFRESH_S = 0.2    # how often NPC dots are refreshed (one RPC each)

# Two-wheelers to blacklist if the blueprint doesn't expose number_of_wheels.
TWO_WHEELER_IDS = (
    "vehicle.harley-davidson.low_rider",
    "vehicle.kawasaki.ninja",
    "vehicle.yamaha.yzf",
    "vehicle.bh.crossbike",
    "vehicle.gazelle.omafiets",
    "vehicle.diamondback.century",
    "vehicle.vespa.zx125",
)


# ----- Weather presets ----------------------------------------------------
def build_weather_presets():
    """preset_name -> carla.WeatherParameters. Built lazily so carla is
    imported before any classmethod / constructor is touched."""
    return {
        "clearnoon": carla.WeatherParameters.ClearNoon,
        "clearsunset": carla.WeatherParameters.ClearSunset,
        "night": carla.WeatherParameters(
            cloudiness=10.0,
            precipitation=0.0,
            fog_density=0.0,
            sun_altitude_angle=-30.0,
            sun_azimuth_angle=0.0,
        ),
        "fog": carla.WeatherParameters(
            cloudiness=80.0,
            fog_density=80.0,
            fog_distance=10.0,
            sun_altitude_angle=20.0,
        ),
        "hardrain": carla.WeatherParameters.HardRainSunset,
        "nightrain": carla.WeatherParameters(
            cloudiness=80.0,
            precipitation=80.0,
            precipitation_deposits=80.0,
            sun_altitude_angle=-25.0,
            fog_density=20.0,
        ),
    }


# Pygame key -> preset name. Order mirrors the docstring cheatsheet.
WEATHER_HOTKEYS = [
    (pygame.K_1, "clearnoon"),
    (pygame.K_2, "clearsunset"),
    (pygame.K_3, "night"),
    (pygame.K_4, "fog"),
    (pygame.K_5, "hardrain"),
    (pygame.K_6, "nightrain"),
]


# ----- Traffic ------------------------------------------------------------
def four_wheeled_blueprints(world):
    """Return vehicle blueprints with exactly four wheels (cars/trucks/vans),
    excluding bicycles and motorcycles."""
    out = []
    for bp in world.get_blueprint_library().filter("vehicle.*"):
        if bp.has_attribute("number_of_wheels"):
            if bp.get_attribute("number_of_wheels").as_int() == 4:
                out.append(bp)
        elif bp.id not in TWO_WHEELER_IDS:
            out.append(bp)
    return out


def spawn_traffic(client, world, tm, num_npcs, ego_spawn_index):
    """Spawn up to num_npcs autopilot vehicles at random unused spawn points.
    Returns the list of successfully spawned NPC actors."""
    npcs = []
    if num_npcs <= 0:
        print("[drive_test] spawned 0/0 NPCs (traffic disabled)")
        return npcs

    blueprints = four_wheeled_blueprints(world)
    if not blueprints:
        print("[drive_test] no four-wheeled vehicle blueprints available; "
              "skipping traffic")
        return npcs

    spawn_points = world.get_map().get_spawn_points()
    candidates = [sp for i, sp in enumerate(spawn_points) if i != ego_spawn_index]
    random.shuffle(candidates)

    requested = num_npcs
    for sp in candidates[:requested]:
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

    # Default cruising speed for the ambient fleet.
    tm.global_percentage_speed_difference(0)

    print(f"[drive_test] spawned {len(npcs)}/{requested} NPCs")
    return npcs


def destroy_traffic(client, npcs):
    """Batch-destroy all spawned NPCs."""
    if not npcs:
        return
    try:
        client.apply_batch([carla.command.DestroyActor(n) for n in npcs])
        print(f"[drive_test] destroyed {len(npcs)} NPCs")
    except Exception as e:
        print(f"[drive_test] (traffic destroy error: {e}); falling back to per-actor")
        for n in npcs:
            try:
                n.destroy()
            except Exception:
                pass


# ----- Top-view minimap ---------------------------------------------------
def build_minimap(world, panel_w, panel_h):
    """Precompute a static top-down render of the map's road network into a
    pygame Surface, plus a world->panel projection function. Returns a dict
    {"surface", "to_screen"} or None if the map exposes no waypoints.

    Drawn once at startup (no per-frame CARLA cost); the live ego/NPC dots are
    drawn on a per-frame copy in the main loop. North-up is not enforced — the
    view uses CARLA's own x(right)/y(down) orientation, matching the simulator
    spectator's top view."""
    carla_map = world.get_map()
    waypoints = carla_map.generate_waypoints(MINIMAP_WP_SPACING_M)
    pts = [(wp.transform.location.x, wp.transform.location.y) for wp in waypoints]
    if not pts:
        return None

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    span_x = max(max_x - min_x, 1.0)
    span_y = max(max_y - min_y, 1.0)

    avail_w = panel_w - 2 * MINIMAP_MARGIN
    avail_h = panel_h - 2 * MINIMAP_MARGIN
    scale = min(avail_w / span_x, avail_h / span_y)
    # Centre the (aspect-preserved) map inside the panel.
    off_x = MINIMAP_MARGIN + (avail_w - span_x * scale) / 2.0
    off_y = MINIMAP_MARGIN + (avail_h - span_y * scale) / 2.0

    def to_screen(wx, wy):
        return (int(off_x + (wx - min_x) * scale),
                int(off_y + (wy - min_y) * scale))

    surface = pygame.Surface((panel_w, panel_h))
    surface.fill((12, 14, 20))
    for (wx, wy) in pts:
        surface.set_at(to_screen(wx, wy), (70, 80, 95))

    return {"surface": surface, "to_screen": to_screen}


# ----- Args ---------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="Pure drive test for scouting a CARLA map with traffic + "
                    "live weather control.")
    p.add_argument("--map", default=DEFAULT_MAP,
                   help=f"Map to switch to if the server isn't already on it "
                        f"(default {DEFAULT_MAP}).")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--spawn-index", type=int, default=0,
                   help="Which CARLA map spawn point to start the ego at "
                        "(default 0).")
    p.add_argument("--num-npcs", type=int, default=DEFAULT_NUM_NPCS,
                   help=f"Number of autopilot ambient vehicles to spawn "
                        f"(default {DEFAULT_NUM_NPCS}; 0 disables traffic).")
    p.add_argument("--weather", default=DEFAULT_WEATHER,
                   help="Initial weather preset: clearnoon, clearsunset, "
                        "night, fog, hardrain, nightrain "
                        f"(default {DEFAULT_WEATHER}).")
    p.add_argument("--width", type=int, default=None,
                   help="Camera/pygame width (default from camera.py).")
    p.add_argument("--height", type=int, default=None,
                   help="Camera/pygame height (default from camera.py).")
    p.add_argument("--sensor-tick", type=float, default=None,
                   help="Seconds between camera frames server-side "
                        f"(default {camera_mod.DEFAULT_SENSOR_TICK}s ~ "
                        f"{1.0 / camera_mod.DEFAULT_SENSOR_TICK:.0f} FPS). "
                        "Raise it to send fewer (still full-resolution) "
                        "frames over a slow tunnel and reduce stickiness, "
                        "e.g. 0.2 (~5 FPS) or 0.33 (~3 FPS). Omit for full "
                        "quality near the workstation.")
    p.add_argument("--no-minimap", action="store_true",
                   help="Hide the top-view minimap side panel (camera only).")
    return p.parse_args()


# ----- Main ---------------------------------------------------------------
def main():
    args = parse_args()

    presets = build_weather_presets()
    weather_name = args.weather.lower()
    if weather_name not in presets:
        raise SystemExit(
            f"Unknown --weather '{args.weather}'. Choose from: "
            f"{', '.join(presets.keys())}")

    # Connect; world_mod.connect handles the load_world switch (with the
    # extended timeout) if the server's current map doesn't match --map.
    client, world = world_mod.connect(
        host=args.host, port=args.port,
        expect_map=args.map, auto_switch=True,
    )
    map_name = world.get_map().name
    print(f"[drive_test] map: {map_name}")

    # Pick an ego spawn point and reshape into the dict ego.spawn_ego expects.
    spawn_points = world.get_map().get_spawn_points()
    if not spawn_points:
        raise SystemExit("Map has no spawn points; cannot spawn ego.")
    idx = max(0, min(args.spawn_index, len(spawn_points) - 1))
    sp = spawn_points[idx]
    spawn_pose = {
        "x": sp.location.x,
        "y": sp.location.y,
        "z": sp.location.z,
        "yaw": sp.rotation.yaw,
    }
    print(f"[drive_test] spawning ego at spawn_points[{idx}] of "
          f"{len(spawn_points)}")

    vehicle = ego_mod.spawn_ego(world, spawn_pose)

    # Driver-eye camera, same mount as the runner — keep camera.py's resolution
    # defaults for SSH-tunnel bandwidth friendliness.
    cam_kwargs = {}
    if args.width is not None:
        cam_kwargs["width"] = args.width
    if args.height is not None:
        cam_kwargs["height"] = args.height
    if args.sensor_tick is not None:
        cam_kwargs["sensor_tick"] = args.sensor_tick
    camera, stream = camera_mod.attach(world, vehicle, **cam_kwargs)
    eff_tick = args.sensor_tick if args.sensor_tick is not None \
        else camera_mod.DEFAULT_SENSOR_TICK
    print(f"[drive_test] camera sensor_tick={eff_tick}s "
          f"(~{1.0 / eff_tick:.1f} FPS server-side)")

    # Ambient traffic via the Traffic Manager.
    tm = client.get_trafficmanager()
    npcs = spawn_traffic(client, world, tm, args.num_npcs, idx)

    # Apply the initial weather preset.
    world.set_weather(presets[weather_name])
    print(f"[drive_test] weather -> {weather_name}")

    pygame.init()
    width = args.width if args.width is not None else camera_mod.DEFAULT_WIDTH
    height = args.height if args.height is not None else camera_mod.DEFAULT_HEIGHT

    # Build the top-view minimap (right side panel). Drawn once; zero per-frame
    # CARLA cost. Falls back to camera-only if the map has no waypoints.
    minimap = None
    panel_w = 0
    if not args.no_minimap:
        minimap = build_minimap(world, MINIMAP_PANEL_W, height)
        if minimap is not None:
            panel_w = MINIMAP_PANEL_W
            print("[drive_test] top-view minimap enabled (right panel)")
        else:
            print("[drive_test] minimap unavailable (no map waypoints); "
                  "camera only")

    display = pygame.display.set_mode((width + panel_w, height))
    pygame.display.set_caption(f"CARLA drive test — {map_name}")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("monospace", 14)

    flash_msg = ""
    flash_until = 0.0

    def flash(msg):
        nonlocal flash_msg, flash_until
        flash_msg = msg
        flash_until = time.monotonic() + FLASH_SECONDS
        print(msg)

    print("[drive_test] driving: WASD/arrows = drive, Space = brake, "
          "R = reverse, Esc/Q quit")
    print("[drive_test] weather: 1=clearnoon 2=clearsunset 3=night 4=fog "
          "5=hardrain 6=nightrain")

    control = carla.VehicleControl()
    running = True

    # Minimap NPC dots are refreshed on a throttle (one snapshot RPC, not one
    # per NPC) so they don't cost a CARLA round-trip every frame.
    npc_screen_pts = []
    last_npc_refresh = 0.0

    try:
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
                        flash(f"[drive_test] reverse "
                              f"{'ON' if control.reverse else 'OFF'}")
                    else:
                        for hk_key, hk_name in WEATHER_HOTKEYS:
                            if event.key == hk_key:
                                weather_name = hk_name
                                world.set_weather(presets[hk_name])
                                flash(f"[drive_test] weather -> {hk_name}")
                                break

            keys = pygame.key.get_pressed()
            ego_mod.apply_keyboard_control(vehicle, control, keys)

            tf = vehicle.get_transform()
            loc = tf.location
            yaw = tf.rotation.yaw
            vel = vehicle.get_velocity()
            speed_kmh = 3.6 * (vel.x ** 2 + vel.y ** 2 + vel.z ** 2) ** 0.5

            if stream.surface is not None:
                display.blit(stream.surface, (0, 0))
            else:
                display.fill((20, 20, 30))

            rev_mark = "  REV" if control.reverse else ""
            hud_lines = [
                f"Map: {map_name}",
                f"Weather: {weather_name}",
                f"Pos: ({loc.x:7.1f}, {loc.y:7.1f}, {loc.z:6.1f})  "
                f"yaw={yaw:6.1f}{rev_mark}",
                f"Speed: {speed_kmh:5.1f} km/h",
                f"NPCs: {len(npcs)}",
                "WASD drive | Space brake | R reverse | Esc quit",
                "Weather: 1=noon 2=sunset 3=night 4=fog 5=rain 6=nightrain",
            ]
            now = time.monotonic()
            if flash_msg and now < flash_until:
                hud_lines.append(flash_msg)
            for i, line in enumerate(hud_lines):
                surf = font.render(line, True, (255, 255, 255))
                shadow = font.render(line, True, (0, 0, 0))
                display.blit(shadow, (11, 11 + i * 18))
                display.blit(surf, (10, 10 + i * 18))

            # Top-view minimap side panel: static road network + live ego dot
            # (with heading) + NPC dots.
            if minimap is not None:
                to_screen = minimap["to_screen"]
                panel = minimap["surface"].copy()

                if now - last_npc_refresh > MINIMAP_NPC_REFRESH_S:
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

                label = font.render("TOP VIEW  ego=green  npc=orange",
                                    True, (150, 160, 180))
                panel.blit(label, (MINIMAP_MARGIN, height - 22))

                display.blit(panel, (width, 0))
                pygame.draw.line(display, (60, 60, 70),
                                 (width, 0), (width, height), 1)

            pygame.display.flip()

    finally:
        print("[drive_test] cleaning up ...")
        destroy_traffic(client, npcs)
        camera_mod.destroy(camera)
        ego_mod.destroy(vehicle)
        pygame.quit()
        print("[drive_test] quit")


if __name__ == "__main__":
    main()
