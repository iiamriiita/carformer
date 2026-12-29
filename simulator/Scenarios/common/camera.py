"""
camera.py — Attach an RGB camera to the ego and stream frames to pygame.

Map-agnostic. Single concern: convert CARLA camera output into a pygame
Surface the main loop can blit each frame. HUD overlays do not live here;
they draw on top of the camera surface in the runner.
"""

import collections
import math
import weakref

import carla
import pygame


DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480
DEFAULT_FOV = 90.0
DEFAULT_SENSOR_TICK = 0.1  # ~10 FPS server-side — tuned for SSH tunnel bandwidth

# ── field of view and aspect ratio ───────────────────────────────────────────
# CARLA's camera `fov` attribute is the HORIZONTAL field of view. The vertical
# field is whatever falls out of the image aspect ratio:
#
#     fx = width / (2 * tan(hfov / 2))        # focal length in pixels
#     vfov = 2 * atan(height / (2 * fx))
#
# So holding `fov` fixed while widening the aspect ratio SHRINKS the vertical
# field, and because fx grows with width the whole image is magnified. Going
# from 1920x1080 to 3840x1080 at fov=90 halves the vertical field
# (58.7° -> 31.4°) and doubles fx (960 -> 1920): the view looks zoomed in even
# though the camera never moved. This is the expected projection, not a bug —
# but it silently crops overhead traffic lights and gantry signs out of frame,
# which matters for a driving task.
#
# REF_ASPECT/DEFAULT_FOV define the reference framing every quadrant was tuned
# against (16:9 at 90° -> 58.7° vertical). `hfov_preserving_vfov()` maps that
# reference onto any other aspect ratio.
REF_ASPECT = 16.0 / 9.0

# The horizontal FOV the CURRENTLY attached camera is using. AR overlays
# (lane edges, coins, billboards, parking arrow) project world points with
# `fx = width / (2 * tan(fov / 2))`, so they must use the camera's real FOV —
# reading the DEFAULT_FOV constant instead puts every projected point at the
# wrong screen position the moment a runner overrides the FOV. run_segment.py
# rebinds this once, before any handler sets up; overlays read it per frame.
ACTIVE_FOV = DEFAULT_FOV


def hfov_preserving_vfov(width, height,
                         ref_fov=DEFAULT_FOV, ref_aspect=REF_ASPECT):
    """Horizontal FOV that keeps the reference VERTICAL field at a new aspect.

    Returns `ref_fov` unchanged for a `ref_aspect` image, widens it for
    anything wider. 3840x1080 (32:9) -> 126.87°, which restores both the
    58.7° vertical field and the pixel scale of a 1920x1080 fov=90 view.

    Note this is a framing choice, not a correctness fix: a 127° horizontal
    FOV is only geometrically veridical if the participant's eyes sit about
    half a panel-width from the screen. See `hfov_for_geometry()`.
    """
    if height <= 0:
        return ref_fov
    return math.degrees(2.0 * math.atan(
        math.tan(math.radians(ref_fov) / 2.0) * (width / height) / ref_aspect
    ))


def hfov_for_geometry(panel_width_mm, eye_distance_mm):
    """Horizontal FOV that makes on-screen scale match the real world.

    The veridical FOV depends only on the physical panel and where the
    participant's head is — not on the pixel count. Use this when speed and
    distance perception matter more than how much sky is in frame; the
    vertical field is then simply whatever the panel's height allows.
    """
    if eye_distance_mm <= 0:
        return DEFAULT_FOV
    return math.degrees(
        2.0 * math.atan((panel_width_mm / 2.0) / eye_distance_mm))


def resolve_fov(raw, width, height):
    """Turn a config/CLI FOV value into degrees for `width` x `height`.

    `None` (the key absent) -> DEFAULT_FOV, so existing setups are unchanged.
    `"auto"` -> hfov_preserving_vfov(). Anything else is read as degrees.
    Shared by run_segment.py and the standalone NVHA runners so every entry
    point spells `auto` the same way.
    """
    if raw is None:
        return DEFAULT_FOV
    if str(raw).strip().lower() == "auto":
        return hfov_preserving_vfov(width, height)
    return float(raw)


def vfov_for(width, height, hfov):
    """Vertical FOV implied by an image size and horizontal FOV (degrees)."""
    if width <= 0:
        return 0.0
    fx = width / (2.0 * math.tan(math.radians(hfov) / 2.0))
    return math.degrees(2.0 * math.atan(height / (2.0 * fx)))

# Default camera mount, relative to the vehicle origin: driver-side (LHD)
# eye line, pushed slightly AHEAD of the dashboard so neither the simulated
# steering wheel nor the dash is in frame — the participant drives a physical
# wheel rig, and a seat-position camera would show two steering wheels.
# Verified on the Seat Leon (the default ego): at x=0.8 only the hood is
# visible, like a real driver's view; at x<=0.5 the virtual wheel appears.
# Callers can still override per-quadrant via config `camera_mount:` /
# attach()'s cam_* kwargs.
DEFAULT_CAM_X = 0.8        # m forward (ahead of the dash; wheel out of frame)
DEFAULT_CAM_Y = -0.35      # m right (negative = left / driver side, LHD)
DEFAULT_CAM_Z = 1.2        # m up
DEFAULT_CAM_PITCH = -2.0   # deg


class CameraStream:
    """Owns the latest RGB frame as a pygame Surface, plus the camera's world
    transform at the moment that frame was captured (for AR overlays that
    project world coords onto the image)."""

    # How many engine images to keep alive behind the surfaces handed out.
    _KEEP_IMAGES = 4

    def __init__(self):
        self.surface = None
        self.frame_id = 0
        self.last_transform = None
        self._images = collections.deque(maxlen=self._KEEP_IMAGES)

    def _on_frame(self, image):
        image.convert(carla.ColorConverter.Raw)
        # ZERO-COPY: the surface is a view of the engine image's own buffer.
        # bytes(image.raw_data) copied the whole frame (16 MB at 3840x1080)
        # on this sensor thread every frame, holding the GIL the render loop
        # needs. The image must outlive the surface, so the last few are kept
        # here: a frame the loop is still drawing is at most one or two
        # behind the newest, never four.
        self._images.append(image)
        surface = pygame.image.frombuffer(
            image.raw_data,
            (image.width, image.height),
            "BGRA",
        )
        # The camera's alpha channel is always 255; without this every blit
        # of the frame is a per-pixel alpha blend instead of a plain copy.
        surface.set_alpha(None)
        self.surface = surface
        self.last_transform = image.transform
        self.frame_id += 1


SPECTATOR_PARK_Z_M = 2000.0   # absolute, so repeated runs do not climb


def park_spectator(world):
    """Point the engine's own spectator view straight up at the sky.

    -RenderOffScreen hides the engine window but its spectator viewport is
    still rendered every frame — a second full scene render nobody sees. It
    also votes on each vehicle's mesh LOD against the driver camera, which
    shows as the ego's hood flickering between detail levels. Looking at the
    sky from high up leaves no mesh in that view.
    """
    try:
        spectator = world.get_spectator()
        loc = spectator.get_transform().location
        spectator.set_transform(carla.Transform(
            carla.Location(loc.x, loc.y, SPECTATOR_PARK_Z_M),
            carla.Rotation(pitch=90.0),
        ))
    except Exception as e:
        print(f"  (spectator park error: {e})")


def attach(world, vehicle, width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT,
           fov=DEFAULT_FOV, sensor_tick=DEFAULT_SENSOR_TICK,
           cam_x=DEFAULT_CAM_X, cam_y=DEFAULT_CAM_Y, cam_z=DEFAULT_CAM_Z,
           cam_pitch=DEFAULT_CAM_PITCH):
    """Spawn a front-facing RGB camera. Returns (camera_sensor, CameraStream).

    cam_x/cam_y/cam_z/cam_pitch position the mount relative to the vehicle
    origin; defaults are the driver-side ahead-of-dash view.

    Publishes `fov` as the module's ACTIVE_FOV so AR overlays project against
    the FOV actually in use. Done here rather than in the runner so a custom
    FOV cannot be passed without the overlays following it."""
    global ACTIVE_FOV
    ACTIVE_FOV = float(fov)

    # Here rather than in the runners so no entry point can attach the driver
    # camera and leave the spectator rendering the scene a second time.
    park_spectator(world)

    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(width))
    bp.set_attribute("image_size_y", str(height))
    bp.set_attribute("fov", str(fov))
    bp.set_attribute("sensor_tick", str(sensor_tick))
    # No motion blur: it smears the picture at low frame rates and costs a
    # post-process pass. CARLA's default is 0.45.
    if bp.has_attribute("motion_blur_intensity"):
        bp.set_attribute("motion_blur_intensity", "0.0")

    transform = carla.Transform(
        carla.Location(x=cam_x, y=cam_y, z=cam_z),
        carla.Rotation(pitch=cam_pitch),
    )
    camera = world.spawn_actor(bp, transform, attach_to=vehicle)

    stream = CameraStream()
    weak_stream = weakref.ref(stream)

    def on_frame(image):
        s = weak_stream()
        if s is not None:
            s._on_frame(image)

    camera.listen(on_frame)
    return camera, stream


def destroy(camera):
    """Clean shutdown. Safe to call even if already destroyed."""
    try:
        camera.stop()
    except Exception:
        pass
    try:
        camera.destroy()
    except Exception as e:
        print(f"  (camera destroy error: {e})")
