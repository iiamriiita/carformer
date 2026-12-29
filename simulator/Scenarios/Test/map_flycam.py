"""
map_flycam.py — Interactive free-flying camera for inspecting CARLA maps.

Connects to the CARLA server, spawns a free RGB camera, and streams its view
to a pygame window. WASD + mouse + QE to fly around.

Default behavior: connects to localhost:2000 (assuming SSH tunnel is active)
and attaches to whatever map is currently loaded on the server.

To switch maps: do NOT call load_world from the client (it can wedge the
server). Instead, restart the CARLA server with the desired map as the first
positional argument, on the workstation:
    pkill -f CarlaUE4
    cd ~/carla_0916
    nohup ./CarlaUE4.sh /Game/Carla/Maps/Town07 -RenderOffScreen > ~/carla.log 2>&1 &

Defaults are tuned for SSH-tunneled WiFi: low resolution, throttled framerate.
For LAN-direct connections, bump --width/--height for visual quality.

Run from inside the project venv (Python 3.12).

Usage:
    python map_flycam.py                                  # default 480x360 over localhost
    python map_flycam.py --host <server-ip>              # direct LAN connection
    python map_flycam.py --width 800 --height 600         # bigger frames (needs LAN)
    python map_flycam.py --sensor-tick 0.1                # cap server to ~10 FPS

Controls:
    Mouse       — look around (yaw + pitch)
    W / S       — fly forward / back (along camera facing)
    A / D       — strafe left / right
    E / Q       — fly up / down (world Z)
    Shift       — hold to fly 4x faster
    Tab         — release the mouse cursor (e.g. to click outside the window)
    Esc         — quit

Requirements (already in venv):
    carla, pygame, numpy
"""

import argparse
import weakref

import carla
import numpy as np
import pygame


# ----- Defaults (tuned for SSH-tunneled WiFi) -----------------------------
DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_WIDTH = 480
DEFAULT_HEIGHT = 360
DEFAULT_FOV = 90.0
DEFAULT_SENSOR_TICK = 0.066   # ~15 FPS server-side

MOVE_SPEED_MPS = 15.0
BOOST_MULT = 4.0
MOUSE_SENSITIVITY = 0.15
START_HEIGHT_M = 30.0


# ----- Camera frame receiver ----------------------------------------------
class CameraStream:
    def __init__(self):
        self.surface = None
        self.frame_id = 0

    def attach(self, sensor):
        weak_self = weakref.ref(self)
        sensor.listen(lambda image: CameraStream._on_frame(weak_self, image))

    @staticmethod
    def _on_frame(weak_self, image):
        self = weak_self()
        if self is None:
            return
        image.convert(carla.ColorConverter.Raw)
        surf = pygame.image.frombuffer(
            bytes(image.raw_data),
            (image.width, image.height),
            "BGRA",
        )
        self.surface = surf
        self.frame_id += 1


# ----- Args ---------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default=DEFAULT_HOST,
                   help=f"CARLA RPC host (default: {DEFAULT_HOST} — assumes SSH tunnel)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--width", type=int, default=DEFAULT_WIDTH,
                   help=f"Camera width in pixels (default: {DEFAULT_WIDTH})")
    p.add_argument("--height", type=int, default=DEFAULT_HEIGHT,
                   help=f"Camera height in pixels (default: {DEFAULT_HEIGHT})")
    p.add_argument("--fov", type=float, default=DEFAULT_FOV)
    p.add_argument("--sensor-tick", type=float, default=DEFAULT_SENSOR_TICK,
                   help=f"Server-side seconds-between-frames (default: {DEFAULT_SENSOR_TICK} ≈ "
                        f"{int(1/DEFAULT_SENSOR_TICK)} FPS). Lower = more frames + more bandwidth.")
    return p.parse_args()


# ----- Main ---------------------------------------------------------------
def main():
    args = parse_args()

    print(f"Connecting to CARLA at {args.host}:{args.port} ...")
    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)

    world = client.get_world()
    print(f"Attached to currently loaded map: {world.get_map().name}")
    print(f"  (to change maps, restart the CARLA server with the desired map)")

    # Starting pose: above the first spawn point, looking down
    spawn_points = world.get_map().get_spawn_points()
    if spawn_points:
        sp = spawn_points[0]
        start_loc = carla.Location(sp.location.x, sp.location.y,
                                    sp.location.z + START_HEIGHT_M)
        start_rot = carla.Rotation(pitch=-30.0, yaw=sp.rotation.yaw, roll=0.0)
    else:
        start_loc = carla.Location(0.0, 0.0, 50.0)
        start_rot = carla.Rotation(pitch=-30.0, yaw=0.0, roll=0.0)

    # Free RGB camera (parented to nothing — moved via set_transform each tick)
    cam_bp = world.get_blueprint_library().find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", str(args.width))
    cam_bp.set_attribute("image_size_y", str(args.height))
    cam_bp.set_attribute("fov", str(args.fov))
    cam_bp.set_attribute("sensor_tick", str(args.sensor_tick))
    camera = world.spawn_actor(cam_bp, carla.Transform(start_loc, start_rot))
    print(f"Camera spawned: {args.width}x{args.height}, tick={args.sensor_tick}s "
          f"(~{int(1/args.sensor_tick)} fps).")

    # Pygame window
    pygame.init()
    display = pygame.display.set_mode((args.width, args.height))
    pygame.display.set_caption(f"CARLA fly-cam — {world.get_map().name}")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("monospace", 12)
    pygame.mouse.set_visible(False)
    pygame.event.set_grab(True)
    pygame.mouse.get_rel()

    stream = CameraStream()
    stream.attach(camera)

    yaw = start_rot.yaw
    pitch = start_rot.pitch
    pos = np.array([start_loc.x, start_loc.y, start_loc.z], dtype=float)
    mouse_captured = True
    running = True

    print("Controls: WASD/QE move, mouse look, Shift boost, Tab toggle mouse, Esc quit")

    try:
        while running:
            dt = clock.tick(60) / 1000.0

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_TAB:
                        mouse_captured = not mouse_captured
                        pygame.mouse.set_visible(not mouse_captured)
                        pygame.event.set_grab(mouse_captured)
                        if mouse_captured:
                            pygame.mouse.get_rel()

            if mouse_captured:
                dx, dy = pygame.mouse.get_rel()
                yaw += dx * MOUSE_SENSITIVITY
                pitch -= dy * MOUSE_SENSITIVITY
                pitch = max(-89.0, min(89.0, pitch))

            keys = pygame.key.get_pressed()
            speed = MOVE_SPEED_MPS * (BOOST_MULT if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT] else 1.0)
            rot = carla.Rotation(pitch=pitch, yaw=yaw, roll=0.0)
            f = rot.get_forward_vector()
            r = rot.get_right_vector()
            fwd_v = np.array([f.x, f.y, f.z])
            right_v = np.array([r.x, r.y, r.z])
            up_v = np.array([0.0, 0.0, 1.0])

            move = np.zeros(3)
            if keys[pygame.K_w]: move += fwd_v
            if keys[pygame.K_s]: move -= fwd_v
            if keys[pygame.K_d]: move += right_v
            if keys[pygame.K_a]: move -= right_v
            if keys[pygame.K_e]: move += up_v
            if keys[pygame.K_q]: move -= up_v

            n = np.linalg.norm(move)
            if n > 0:
                pos += (move / n) * speed * dt

            camera.set_transform(carla.Transform(
                carla.Location(float(pos[0]), float(pos[1]), float(pos[2])),
                carla.Rotation(pitch=pitch, yaw=yaw, roll=0.0),
            ))

            if stream.surface is not None:
                display.blit(stream.surface, (0, 0))
            else:
                display.fill((20, 20, 30))

            hud_lines = [
                f"{world.get_map().name}",
                f"({pos[0]:6.0f}, {pos[1]:6.0f}, {pos[2]:4.0f})",
                f"yaw={yaw:5.0f}  fps={clock.get_fps():3.0f}  rx#{stream.frame_id}",
            ]
            for i, line in enumerate(hud_lines):
                surf = font.render(line, True, (255, 255, 255))
                shadow = font.render(line, True, (0, 0, 0))
                display.blit(shadow, (7, 7 + i * 14))
                display.blit(surf, (6, 6 + i * 14))

            pygame.display.flip()

    finally:
        print("Cleaning up ...")
        try:
            camera.stop()
            camera.destroy()
        except Exception as e:
            print(f"  (camera cleanup error: {e})")
        pygame.quit()


if __name__ == "__main__":
    main()
