"""
waypoint_recorder.py — Record waypoints by DRIVING the route, not flying over it.

Spawns an ego vehicle at one of the map's existing spawn points, attaches a
driver-eye RGB camera, and streams the view to a pygame window. WASD drives
the car; E/P/G/U/Z/O mark + save waypoints from the ego's current transform.

Why ego-attached instead of fly-cam: the previous fly-cam recorder captured
"wherever the camera was hovering" as each anchor's pose, which gave noisy z
(camera altitude rather than road surface) and ambiguous x/y at intersections.
Downstream, `lane_edges` projects each anchor onto CARLA's OpenDRIVE waypoint
graph via map.get_waypoint(); a fly-cam anchor a few metres off-centre at a
junction was being projected to a parallel road, jumping the lane outline. By
recording from the ego's transform you get exactly the road-surface pose your
wheels are on — the correct lane, the correct elevation, the correct yaw.

Defaults to localhost:2000 (assumes the SSH tunnel — see Scenarios/CLAUDE.md).
Run from inside the project venv (Python 3.12).

Usage:
    python waypoint_recorder.py --output ../PVHA/route.json
    python waypoint_recorder.py --output ../PVHA/route.json --resume ../PVHA/route.json
    python waypoint_recorder.py --output ../PVHA/route.json --spawn-index 3

Driving controls (same mapping as the runner):
    W / Up        — throttle
    S / Down / Space — brake
    A / Left, D / Right — steer
    R             — toggle reverse (handy if you missed a turn)
    Esc / Q       — quit (auto-saves to --output if anything was marked since last save)

Marking keys (all act on the EGO's current transform):
    E             — set ego_spawn pose
    P             — set parking spot pose (radius defaults to 5.0 m)
    G             — append a route waypoint  (R was the old key but is now reverse)
    U             — undo the most recent mark
    Z             — save to --output now     (S was the old key but is now brake)
    O             — print current state JSON to stdout

JSON format written to --output is unchanged from the fly-cam version:
    {
      "map": "Carla/Maps/Town07",
      "ego_spawn": {"x": ..., "y": ..., "z": ..., "yaw": ...},
      "parking":   {"x": ..., "y": ..., "z": ..., "yaw": ..., "radius": 5.0},
      "route":     [{"x": ..., "y": ..., "z": ..., "yaw": ...}, ...]
    }
"""

import argparse
import json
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


# ----- Defaults -----------------------------------------------------------
DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_TIMEOUT = 180.0

PARKING_RADIUS_M = 5.0
FLASH_SECONDS = 2.0


# ----- Waypoint state -----------------------------------------------------
class Marks:
    """Holds ego/parking/route + an undo stack of (op_kind, prev_value) tuples."""

    def __init__(self):
        self.ego_spawn = None
        self.parking = None
        self.route = []
        self.history = []
        self.dirty = False

    def set_ego(self, pose):
        self.history.append(("ego", self.ego_spawn))
        self.ego_spawn = pose
        self.dirty = True

    def set_parking(self, pose):
        pose_with_r = dict(pose)
        pose_with_r["radius"] = PARKING_RADIUS_M
        self.history.append(("parking", self.parking))
        self.parking = pose_with_r
        self.dirty = True

    def append_route(self, pose):
        self.history.append(("route", None))
        self.route.append(pose)
        self.dirty = True

    def undo(self):
        if not self.history:
            return None
        op, prev = self.history.pop()
        if op == "ego":
            self.ego_spawn = prev
        elif op == "parking":
            self.parking = prev
        elif op == "route" and self.route:
            self.route.pop()
        self.dirty = True
        return op

    def summary(self):
        ego_str = "yes" if self.ego_spawn else "no"
        park_str = "yes" if self.parking else "no"
        return f"ego_spawn:{ego_str}  parking:{park_str}  route:{len(self.route)} pts"

    def to_dict(self, map_name):
        return {
            "map": map_name,
            "ego_spawn": self.ego_spawn,
            "parking": self.parking,
            "route": list(self.route),
        }

    def load_from_dict(self, d):
        self.ego_spawn = d.get("ego_spawn")
        self.parking = d.get("parking")
        self.route = list(d.get("route") or [])
        self.history = []
        self.dirty = False


def pose_dict_from_transform(transform):
    """Build the same x/y/z/yaw dict shape that route.json expects, sourced
    from a carla.Transform (i.e., the ego vehicle's current pose)."""
    return {
        "x": float(transform.location.x),
        "y": float(transform.location.y),
        "z": float(transform.location.z),
        "yaw": float(transform.rotation.yaw),
    }


def save_json(path, marks, map_name):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(marks.to_dict(map_name), f, indent=2)
    marks.dirty = False


# ----- Args ---------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--output", default="waypoints.json",
                   help="Where to save (default: waypoints.json). "
                        "For PVHA use: --output ../PVHA/route.json")
    p.add_argument("--resume", default=None,
                   help="Load an existing JSON and keep adding to it")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--spawn-index", type=int, default=0,
                   help="Which CARLA map spawn point to start at (default 0). "
                        "Drive from there to wherever you want to begin marking.")
    p.add_argument("--width", type=int, default=None,
                   help="Camera/pygame width (default from camera.py).")
    p.add_argument("--height", type=int, default=None,
                   help="Camera/pygame height (default from camera.py).")
    p.add_argument("--sensor-tick", type=float, default=None,
                   help="Server-side camera tick in seconds "
                        "(default from camera.py).")
    return p.parse_args()


# ----- Main ---------------------------------------------------------------
def main():
    args = parse_args()

    print(f"Connecting to CARLA at {args.host}:{args.port} ...")
    client = carla.Client(args.host, args.port)
    client.set_timeout(DEFAULT_TIMEOUT)
    world = client.get_world()
    map_name = world.get_map().name
    print(f"Using already-loaded map: {map_name}")

    # Pick a spawn point on the map and re-shape it into the dict ego.spawn_ego
    # expects.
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
    print(f"Spawning ego at map spawn_points[{idx}] of {len(spawn_points)}.")

    vehicle = ego_mod.spawn_ego(world, spawn_pose)

    # Camera attaches with the same driver-eye mount as the PVHA runner uses,
    # so what you see while recording matches what participants will see while
    # driving.
    cam_kwargs = {}
    if args.width is not None:
        cam_kwargs["width"] = args.width
    if args.height is not None:
        cam_kwargs["height"] = args.height
    if args.sensor_tick is not None:
        cam_kwargs["sensor_tick"] = args.sensor_tick
    camera, stream = camera_mod.attach(world, vehicle, **cam_kwargs)

    marks = Marks()
    if args.resume:
        resume_path = Path(args.resume)
        if resume_path.exists():
            with open(resume_path, "r", encoding="utf-8") as f:
                marks.load_from_dict(json.load(f))
            print(f"Resumed from {resume_path}: {marks.summary()}")
        else:
            print(f"--resume {resume_path} not found, starting empty.")

    pygame.init()
    width = args.width if args.width is not None else camera_mod.DEFAULT_WIDTH
    height = args.height if args.height is not None else camera_mod.DEFAULT_HEIGHT
    display = pygame.display.set_mode((width, height))
    pygame.display.set_caption(f"CARLA waypoint recorder — {map_name}")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("monospace", 14)

    flash_msg = ""
    flash_until = 0.0

    def flash(msg):
        nonlocal flash_msg, flash_until
        flash_msg = msg
        flash_until = time.monotonic() + FLASH_SECONDS
        print(msg)

    print("Driving: WASD/arrows = drive, Space = brake, R = reverse, Esc/Q quit")
    print("Marks:   E=ego_spawn  P=parking  G=route point  U=undo  Z=save  O=print state")

    control = carla.VehicleControl()
    running = True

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
                        flash(f"R: reverse {'ON' if control.reverse else 'OFF'}")
                    elif event.key == pygame.K_e:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.set_ego(pose)
                        flash(f"E: ego_spawn at ({pose['x']:.1f}, {pose['y']:.1f}, "
                              f"{pose['z']:.1f}) yaw={pose['yaw']:.1f}")
                    elif event.key == pygame.K_p:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.set_parking(pose)
                        flash(f"P: parking at ({pose['x']:.1f}, {pose['y']:.1f}, "
                              f"{pose['z']:.1f}) yaw={pose['yaw']:.1f} "
                              f"r={PARKING_RADIUS_M}")
                    elif event.key == pygame.K_g:
                        pose = pose_dict_from_transform(vehicle.get_transform())
                        marks.append_route(pose)
                        flash(f"G: route +1 (now {len(marks.route)} pts)")
                    elif event.key == pygame.K_u:
                        undone = marks.undo()
                        if undone is None:
                            flash("U: nothing to undo")
                        else:
                            flash(f"U: undid last {undone}")
                    elif event.key == pygame.K_z:
                        save_json(args.output, marks, map_name)
                        flash(f"Z: saved -> {args.output}")
                    elif event.key == pygame.K_o:
                        state = marks.to_dict(map_name)
                        print(json.dumps(state, indent=2))
                        flash("O: state printed to stdout")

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

            dirty_mark = " *" if marks.dirty else ""
            rev_mark = "  REV" if control.reverse else ""
            hud_lines = [
                f"Map: {map_name}",
                f"Pos: ({loc.x:7.1f}, {loc.y:7.1f}, {loc.z:6.1f})  yaw={yaw:6.1f}{rev_mark}",
                f"Speed: {speed_kmh:5.1f} km/h",
                f"Marks: {marks.summary()}{dirty_mark}",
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

            pygame.display.flip()

    finally:
        if marks.dirty:
            print(f"Auto-saving on exit to {args.output} ({marks.summary()})")
            try:
                save_json(args.output, marks, map_name)
            except Exception as e:
                print(f"  (autosave error: {e})")
        print("Cleaning up ...")
        camera_mod.destroy(camera)
        ego_mod.destroy(vehicle)
        pygame.quit()


if __name__ == "__main__":
    main()
