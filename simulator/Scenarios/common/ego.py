"""
ego.py — Spawn the participant's vehicle and route keyboard input to its controls.

Map-agnostic. Caller supplies the spawn pose (typically from route.json)
or, for free-roam scenarios like NVLA, uses spawn_ego_first_available().

This file owns:
  - Selecting and spawning the ego vehicle blueprint
  - The keyboard -> carla.VehicleControl mapping (called once per frame)
  - Cleanup (destroying the vehicle on shutdown)

It does NOT own the camera, the HUD, or any route logic.
"""

import os

import carla
import pygame


DEFAULT_BLUEPRINT = "vehicle.tesla.model3"

STEER_RATE     = 0.005    
STEER_RETURN   = 0.02     
MAX_STEER      = 0.7

THROTTLE_LEVEL = 0.5
BRAKE_LEVEL    = 1.0


def spawn_ego(world, spawn_pose, blueprint_id=DEFAULT_BLUEPRINT):
    """Spawn ego at spawn_pose (dict with x, y, z, yaw). Returns carla.Vehicle."""
    bp = world.get_blueprint_library().find(blueprint_id)
    bp.set_attribute("role_name", "hero")
    transform = carla.Transform(
        carla.Location(spawn_pose["x"], spawn_pose["y"], spawn_pose["z"]),
        carla.Rotation(yaw=spawn_pose["yaw"]),
    )
    vehicle = world.try_spawn_actor(bp, transform)
    if vehicle is None:
        transform.location.z += 0.5
        vehicle = world.try_spawn_actor(bp, transform)
    if vehicle is None:
        raise RuntimeError(
            f"Could not spawn ego at {spawn_pose}. "
            f"Map may not be loaded, or spawn point is occupied/invalid."
        )
    print(f"Spawned ego at ({spawn_pose['x']:.1f}, {spawn_pose['y']:.1f}, "
          f"{spawn_pose['z']:.1f}) yaw={spawn_pose['yaw']:.1f}")
    return vehicle


def spawn_ego_first_available(world, blueprint_id=DEFAULT_BLUEPRINT):
    """
    Spawn ego at the first available spawn point on the loaded map.

    Used by free-roam scenarios (NVLA v1) that have no recorded
    route.json spawn pose. Tries all spawn points in order; if all are
    occupied, retries the first with z+2.0 as a last resort — matching
    the carla_ros_node fallback pattern for large maps.

    Returns carla.Vehicle.
    """
    bp = world.get_blueprint_library().find(blueprint_id)
    bp.set_attribute("role_name", "hero")

    spawn_points = world.get_map().get_spawn_points()
    if not spawn_points:
        raise RuntimeError("No spawn points found on this map.")

    for i, sp in enumerate(spawn_points):
        vehicle = world.try_spawn_actor(bp, sp)
        if vehicle is not None:
            print(
                f"Spawned ego at spawn point {i}: "
                f"({sp.location.x:.1f}, {sp.location.y:.1f}, {sp.location.z:.1f}) "
                f"yaw={sp.rotation.yaw:.1f}"
            )
            return vehicle

    # Last resort — elevate first spawn point by 2 m (carla_ros_node pattern).
    sp = spawn_points[0]
    sp.location.z += 2.0
    vehicle = world.try_spawn_actor(bp, sp)
    if vehicle is not None:
        print("Spawned ego at elevated fallback spawn point 0 (z+2m)")
        return vehicle

    raise RuntimeError(
        f"Failed to spawn ego on {world.get_map().name} — "
        f"tried {len(spawn_points)} spawn points."
    )


def _update_keyboard_control(control, keys, wheel_active=False):
    """
    Write keyboard state into control WITHOUT calling vehicle.apply_control().

    If wheel_active is True, keyboard steer is suppressed so the wheel
    value set by WheelInput.apply() is not overwritten. Throttle and
    brake from the keyboard still work alongside the wheel so the driver
    can use pedals OR keys interchangeably unless wheel-only mode is set.
    """
    if os.environ.get("TEAMCARFORMERS_WHEEL_ONLY", "").lower() in (
            "1", "true", "yes", "on"):
        return
    throttle_pressed = keys[pygame.K_UP]   or keys[pygame.K_w]
    brake_pressed    = (keys[pygame.K_DOWN] or keys[pygame.K_s]
                        or keys[pygame.K_SPACE])
    left  = keys[pygame.K_LEFT] or keys[pygame.K_a]
    right = keys[pygame.K_RIGHT] or keys[pygame.K_d]
    # Hold Shift for FULL throttle (testing/debug: reach top speed and the
    # engine-audio high-rev band). Plain W/Up keeps the study-tuned
    # THROTTLE_LEVEL so the participant driving feel is unchanged.
    boost = keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]

    # Throttle / brake — always from keyboard when a key is pressed.
    if throttle_pressed:
        control.throttle = 1.0 if boost else THROTTLE_LEVEL
        control.brake    = 0.0
    elif brake_pressed:
        control.throttle = 0.0
        control.brake    = BRAKE_LEVEL
    elif not wheel_active:
        # No key pressed and NO wheel connected: coast to zero (the
        # original pre-wheel-merge keyboard feel — releasing W must not
        # latch the throttle). When a wheel IS active, leave both
        # untouched so the pedal values written by WheelInput.apply()
        # just before this pass survive.
        control.throttle = 0.0
        control.brake    = 0.0

    # Steer — only update from keyboard when the wheel is NOT active.
    if not wheel_active:
        if left and not right:
            control.steer = max(control.steer - STEER_RATE, -MAX_STEER)
        elif right and not left:
            control.steer = min(control.steer + STEER_RATE,  MAX_STEER)
        else:
            if control.steer > 0:
                control.steer = max(0.0, control.steer - STEER_RETURN)
            elif control.steer < 0:
                control.steer = min(0.0, control.steer + STEER_RETURN)


def apply_keyboard_control(vehicle, control, keys):
    """Update control from keyboard state and apply to vehicle. Once per frame.

    Preserved for any call sites outside the main frame loop. For the
    frame loop use apply_keyboard_control_no_send() instead so that
    wheel input applied afterwards is not discarded.
    """
    _update_keyboard_control(control, keys, wheel_active=False)
    vehicle.apply_control(control)


def apply_keyboard_control_no_send(control, keys, wheel_active=False):
    """Write keyboard state into control WITHOUT sending to CARLA.

    Call this inside per_frame(); the runner's frame loop sends the
    final merged control (keyboard + wheel) via vehicle.apply_control()
    after both inputs have written their values.
    """
    _update_keyboard_control(control, keys, wheel_active=wheel_active)


def destroy(vehicle):
    """Clean shutdown. Safe to call even if the vehicle is already gone."""
    try:
        vehicle.destroy()
    except Exception as e:
        print(f"  (ego destroy error: {e})")
