"""
run_segment.py — Generic quadrant runner for the CARLA emotion-induction study.

Reads <quadrant>/config.yaml (relative to this file), iterates through that
quadrant's events list, and runs each event using the EventHandler class
named by the event YAML's `handler:` field.

Lives at Scenarios/ level — quadrant-agnostic. The runner only orchestrates:
  - CLI parsing
  - config + route loading
  - CARLA connect, map load, ego spawn, camera attach
  - pygame setup
  - per-event handler instantiation, frame loop, teardown
  - per-session summary JSON
  - cleanup

Per-event behaviour lives in common/events/*.py. Adding a new event is a
YAML change (set `handler:` to a registered name); adding a new MECHANIC
is a new handler class in common/events/ (or common/events/<quadrant>/).

Quadrants with no route.json (e.g. NVLA free-roam) set `route_file: null`
in config.yaml. The runner skips lane-edge precompute, parking projection,
and route-based ego spawn for those quadrants automatically.

Prewarm protocol
----------------
Before each handler's loop starts, the runner injects three attributes:
    handler._next_handler_cls   — class of the following event handler
    handler._next_event_yaml    — the next event's YAML dict
    handler._next_base_kwargs   — shared kwargs (world, vehicle, stream, …)
A handler that wants a freeze-free handoff calls:
    self.prewarm_next(self._next_handler_cls, next_full_kwargs)
from inside per_frame() at the right moment. The runner reads
handler._prewarmed_next after teardown() and uses it directly.

Usage:
    python3 run_segment.py PRACTICE
    python3 run_segment.py CUSTOM_BLOCKED
    python3 run_segment.py CUSTOM_NEAR_MISS
    python3 run_segment.py CUSTOM_DETOUR
    (add --monitor N to pick a display; see `xrandr --listmonitors`)
"""

import argparse
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

import carla
import pygame
import yaml

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))

from common import audio
from common import world as world_mod
from common import ego as ego_mod
from common import camera as camera_mod
from common.engine_audio import EngineAudio
from common.overlays import lane_edges
from common.events import get_handler  # noqa: F401  (import populates registry)
from common.events import base as events_base
from common.wheel_input import WheelInput
from common import run_log
from common.quadrant_context import QuadrantContext, get_context


def parse_args():
    p = argparse.ArgumentParser(description="Run a quadrant's events end to end.")
    p.add_argument("quadrant", help="Quadrant folder name, e.g. PVHA")
    group = p.add_mutually_exclusive_group()
    group.add_argument("--start-event", default=None,
                       help="Skip events before this id, then run the rest.")
    group.add_argument("--only", default=None,
                       help="Run only this single event and exit.")
    p.add_argument("--width", type=int, default=None)
    p.add_argument("--height", type=int, default=None)
    p.add_argument("--monitor", type=int, default=None,
                   help="0-based physical display index to launch "
                        "fullscreen on (SDL/pygame enumeration order; check "
                        "with `xrandr --listmonitors` — on the workstation, "
                        "0 is the Samsung Odyssey G95SD on DP-2). Overrides "
                        "the quadrant config's `display: {monitor}`, which "
                        "defaults to 0.")
    p.add_argument("--sensor-tick", type=float, default=None)
    p.add_argument("--fov", default=None,
                   help="Camera HORIZONTAL field of view in degrees, or "
                        "'auto' to widen it so the vertical field matches the "
                        "16:9 reference framing (needed on ultrawide "
                        "resolutions — see common/camera.py). Default: 90.")
    p.add_argument("--loop-fps", type=int, default=30,
                   help="Maximum scenario loop rate in FPS (default: 30). "
                        "The driver camera follows this rate unless the "
                        "scenario config or --sensor-tick sets its own.")
    p.add_argument("--session-dir", type=Path, default=None,
                   help="Directory for this run's generated data. Defaults "
                        "to data/test_runs/<scenario>/<UTC timestamp>.")
    p.add_argument("--no-log-file", action="store_true",
                   help="Do not write runner.log (record_scenario.py writes it).")
    p.add_argument("--no-adaptive-resolution", action="store_true",
                   help="Use the quadrant camera resolution instead of the selected monitor's native resolution")
    return p.parse_args()


def load_quadrant(quadrant):
    """Load config.yaml, optional route.json, and each events/*.yaml."""
    quadrant_dir = THIS_DIR / quadrant
    if not quadrant_dir.is_dir():
        raise SystemExit(f"Quadrant folder not found: {quadrant_dir}")

    config_path = quadrant_dir / "config.yaml"
    with open(config_path) as f:
        config = yaml.safe_load(f)

    route_file = config.get("route_file")
    if route_file:
        with open(quadrant_dir / route_file) as f:
            route = json.load(f)
    else:
        route = {}

    events = []
    for rel_path in config["events"]:
        with open(quadrant_dir / rel_path) as f:
            events.append(yaml.safe_load(f))

    return config, route, events


def filter_events(events, start_event, only):
    if only is not None:
        matching = [e for e in events if e["id"] == only]
        if not matching:
            raise SystemExit(f"--only {only!r} not found in quadrant events")
        return matching
    if start_event is not None:
        for i, e in enumerate(events):
            if e["id"] == start_event:
                return events[i:]
        raise SystemExit(
            f"--start-event {start_event!r} not found in quadrant events"
        )
    return events


def connect_and_load_map(expected_map):
    probe = carla.Client(world_mod.DEFAULT_HOST, world_mod.DEFAULT_PORT)
    probe.set_timeout(15.0)
    current_map = probe.get_world().get_map().name
    print(f"[runner] connected map={current_map}")

    if expected_map not in current_map:
        print(f"[runner] map_switch_started {expected_map}")

    client, world = world_mod.connect(expect_map=expected_map, auto_switch=True)
    final_map = world.get_map().name
    print(f"[runner] map_loaded {final_map}")
    return client, world


def force_green_traffic_lights(world):
    """Freeze every traffic light to green. Config-driven opt-in via
    `traffic_lights: {force_green: true}` (PVHA and BASELINE today)."""
    lights = world.get_actors().filter('traffic.traffic_light*')
    n = 0
    for tl in lights:
        try:
            tl.set_state(carla.TrafficLightState.Green)
            tl.set_green_time(9999.0)
            tl.freeze(True)
            n += 1
        except Exception as e:
            print(f"[runner] traffic light {tl.id} set-green failed: {e}")
    print(f"[runner] froze {n} traffic lights to green for the session")


def project_parking_to_road(world, parking):
    wp = world.get_map().get_waypoint(
        carla.Location(parking["x"], parking["y"], parking["z"]),
        project_to_road=True,
    )
    if wp is not None:
        old_z = parking["z"]
        parking["z"] = wp.transform.location.z
        print(f"Parking z projected to road: {old_z:.2f} -> {parking['z']:.2f}")


def resolve_handler_class(event):
    handler_name = event.get("handler")
    if not handler_name:
        raise SystemExit(
            f"event {event.get('id', '<unknown>')!r} is missing required "
            f"`handler:` field in its YAML."
        )
    try:
        return get_handler(handler_name)
    except KeyError as e:
        raise SystemExit(str(e))


def _draw_autopilot_suspended_banner(display, font):
    """Small top-center HUD line while an operator has suspended an event's
    automated driving (TAB / dashboard). Drawn by the runner so every
    quadrant gets it without per-handler render code."""
    text = "AUTOPILOT SUSPENDED — operator control (TAB resumes)"
    surf = font.render(text, True, (255, 200, 60))
    shadow = font.render(text, True, (0, 0, 0))
    x = (display.get_width() - surf.get_width()) // 2
    y = 8
    display.blit(shadow, (x + 1, y + 1))
    display.blit(surf, (x, y))


def _with_lookahead(seq):
    """Yield (item, next_item_or_None) for each item in seq."""
    it = iter(seq)
    try:
        cur = next(it)
    except StopIteration:
        return
    for nxt in it:
        yield cur, nxt
        cur = nxt
    yield cur, None


def _check_already_running():
    """Abort if another run_segment.py is already alive.

    Two concurrent runners double-attach to the CARLA server — a known crash
    amplifier (H2) — and both write the same runner log.
    """
    # /proc is Linux-only; skip the check elsewhere rather than crash.
    if not os.path.isdir("/proc"):
        return

    me = os.getpid()
    others = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        try:
            cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
        except OSError:
            continue
        parts = cmdline.split(b"\x00")
        if len(parts) < 2:
            continue
        exe = os.path.basename(parts[0].decode("utf-8", errors="replace"))
        if not exe.startswith("python"):
            continue
        if any(b"run_segment.py" in p for p in parts[1:]):
            others.append(pid)
    if others:
        raise SystemExit(
            f"Another run_segment.py is already running (pids {others}). "
            f"Stop it first — two runners must not share one CARLA server."
        )


def main():
    _check_already_running()

    args = parse_args()
    config, route, events = load_quadrant(args.quadrant)
    events = filter_events(events, args.start_event, args.only)
    if not events:
        raise SystemExit(f"No events to run for quadrant {args.quadrant}")

    handler_classes = [(e, resolve_handler_class(e)) for e in events]

    # Optional quadrant context (config `context:` names a registered
    # factory). Resolved upfront so an unknown name fails before CARLA.
    ctx_name = config.get("context")
    if ctx_name:
        try:
            ctx_factory = get_context(ctx_name)
        except KeyError as e:
            raise SystemExit(str(e))
    else:
        ctx_factory = QuadrantContext
    print(f"[runner] quadrant context: {ctx_name or 'default (no-op)'}")

    session_ts = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    session_dir = (args.session_dir.expanduser().resolve()
                   if args.session_dir is not None
                   else THIS_DIR.parent / "data" / "test_runs"
                   / args.quadrant.lower() / session_ts)
    session_dir.mkdir(parents=True, exist_ok=True)
    # The recorder captures this process's whole output into runner.log itself,
    # so only a run started by hand writes its own copy.
    if not args.no_log_file:
        run_log.install_tee(session_dir / "runner.log")
    try:
        session_label = session_dir.relative_to(THIS_DIR)
    except ValueError:
        session_label = session_dir
    print(f"[runner] session_dir={session_label}")

    expected_map = config["map"]
    client, world = connect_and_load_map(expected_map)

    # Config-driven (was a quadrant=="PVHA" special case): quadrants opt in
    # via `traffic_lights: {force_green: true}`. NVHA does NOT set it — its
    # context owns the quadrant's lights.
    if (config.get("traffic_lights") or {}).get("force_green"):
        force_green_traffic_lights(world)

    # Config-driven minimap tuning (`minimap:` block, quadrant config.yaml):
    # rescales the map module's module-level constants once, before any
    # draw. size_px scales the panel + strokes + fonts at constant world
    # coverage; zoom trades coverage for magnification. No block = defaults.
    mm_cfg = config.get("minimap")
    if isinstance(mm_cfg, dict) and mm_cfg:
        from common.overlays import minimap as minimap_overlay
        minimap_overlay.configure(mm_cfg)
        print(f"[runner] minimap configured from config.yaml: {mm_cfg}")

    # Config-driven HUD speed cluster (`hud:` block, quadrant config.yaml):
    # moves the speed dial + limit sign to a bottom-centre panel for
    # handlers that support it (BASELINE so far). No block = top-right.
    hud_cfg = config.get("hud")
    if isinstance(hud_cfg, dict) and hud_cfg:
        from common.overlays import hud_cluster
        hud_cluster.configure(hud_cfg)
        print(f"[runner] HUD cluster configured from config.yaml: {hud_cfg}")

    if route.get("parking"):
        project_parking_to_road(world, route["parking"])

    if route.get("route"):
        n_samples = lane_edges.precompute(world, route["route"])
        print(f"[runner] lane edges precomputed: {n_samples} samples "
              f"from {len(route['route'])} recorded anchors")
    else:
        print("[runner] no route waypoints — lane edge precompute skipped")

    # Spawn pose, most specific first. route.json wins, so every quadrant that
    # has one (PVHA/PVLA/NVHA) is unaffected. config.yaml's `ego_spawn` exists
    # for the free-roam quadrants with `route_file: null`, which otherwise get
    # spawn_points[0] — an arbitrary pose that on Town11 lands 624 m from a
    # dense grid patch and inside a junction. BASELINE also has no route_file
    # but does not set the key, so it keeps the old fallback.
    if route.get("ego_spawn"):
        vehicle = ego_mod.spawn_ego(world, route["ego_spawn"])
        print("[runner] ego spawn from route.json")
    elif config.get("ego_spawn"):
        vehicle = ego_mod.spawn_ego(world, config["ego_spawn"])
        print("[runner] ego spawn from config.yaml")
    else:
        vehicle = ego_mod.spawn_ego_first_available(world)
    print("[runner] ego_spawned")

    # Camera stream resolution/rate. Precedence: CLI flags > per-quadrant
    # config `camera: {width, height, sensor_tick}` > defaults. The default
    # camera RATE is the loop rate (--loop-fps): camera_mod's own default is
    # 10 FPS (tuned for an SSH tunnel), and a config without a `camera:`
    # block (PRACTICE) used to get it — a picture that changed 10 times a
    # second however fast this loop ran.
    cam_cfg = config.get("camera") or {}
    width = (args.width if args.width is not None
             else int(cam_cfg.get("width", camera_mod.DEFAULT_WIDTH)))
    height = (args.height if args.height is not None
              else int(cam_cfg.get("height", camera_mod.DEFAULT_HEIGHT)))
    loop_tick = 1.0 / max(1, args.loop_fps)
    sensor_tick = (args.sensor_tick if args.sensor_tick is not None
                   else float(cam_cfg.get("sensor_tick", loop_tick)))
    # Never ask the engine for more camera frames than this loop can show:
    # each one is a full scene render plus a 16 MB transfer at 3840x1080.
    if args.sensor_tick is None and sensor_tick < loop_tick:
        sensor_tick = loop_tick

    # Resolve adaptive camera/window resolution before the CARLA camera is
    # attached. SDL is initialized for display enumeration only; pygame.init()
    # and the audio mixer are completed later as before.
    pygame.display.init()
    num_displays = pygame.display.get_num_displays()

    disp_cfg = config.get("display") or {}
    monitor = (args.monitor if args.monitor is not None
               else int(disp_cfg.get("monitor", 0)))
    if not (0 <= monitor < num_displays):
        print(f"[runner] monitor {monitor} out of range "
              f"(0..{num_displays - 1} available) — falling back to 0")
        monitor = 0

    desktop_sizes = pygame.display.get_desktop_sizes()
    monitor_w, monitor_h = desktop_sizes[monitor]

    if not args.no_adaptive_resolution:
        if args.width is None:
            width = monitor_w
        if args.height is None:
            height = monitor_h

        if args.width is not None and args.height is None:
            height = max(1, round(width * monitor_h / monitor_w))
        elif args.height is not None and args.width is None:
            width = max(1, round(height * monitor_w / monitor_h))

        print(f"[runner] adaptive resolution: {width}x{height} on monitor "
              f"{monitor} ({monitor_w}x{monitor_h})")

    # Avoid loading a monitor that SDL cannot enumerate (explicit values still
    # win, and fullscreen can fall back to the first valid display).
    if monitor >= num_displays:
        print(f"[runner] monitor {monitor} not enumerated by SDL, falling back "
              f"to 0")
        monitor = 0

    # Horizontal FOV. CARLA's `fov` is HORIZONTAL, so a wider aspect ratio at a
    # fixed FOV crops the vertical field and magnifies the image — 3840x1080 at
    # the default 90° shows only 31.4° vertically instead of 58.7°, which reads
    # as "the camera zoomed in" and cuts overhead traffic lights out of frame.
    # `fov: auto` widens the FOV to hold the 16:9 reference vertical field
    # (32:9 -> 126.87°). An explicit number wins over auto — use one when the
    # FOV should match the physical panel and seating distance instead
    # (camera_mod.hfov_for_geometry). Default stays 90 so existing quadrants
    # render exactly as before.
    fov_raw = args.fov if args.fov is not None else cam_cfg.get("fov", None)
    fov = camera_mod.resolve_fov(fov_raw, width, height)
    print(f"[runner] camera {width}x{height} sensor_tick={sensor_tick}s "
          f"loop_cap={args.loop_fps}fps "
          f"hfov={fov:.2f}deg vfov={camera_mod.vfov_for(width, height, fov):.2f}deg"
          f"{' (auto)' if str(fov_raw).strip().lower() == 'auto' else ''}")
    # Optional per-quadrant camera mount (config `camera_mount: {x,y,z,pitch}`;
    # e.g. NVHA's at-the-wheel driver-side mount). Absent -> shared defaults.
    mount = config.get("camera_mount") or {}
    camera_sensor, stream = camera_mod.attach(
        world, vehicle, width=width, height=height, fov=fov,
        sensor_tick=sensor_tick,
        cam_x=mount.get("x", camera_mod.DEFAULT_CAM_X),
        cam_y=mount.get("y", camera_mod.DEFAULT_CAM_Y),
        cam_z=mount.get("z", camera_mod.DEFAULT_CAM_Z),
        cam_pitch=mount.get("pitch", camera_mod.DEFAULT_CAM_PITCH),
    )
    if mount:
        print(f"[runner] camera mount override "
              f"x={mount.get('x', camera_mod.DEFAULT_CAM_X):.2f} "
              f"y={mount.get('y', camera_mod.DEFAULT_CAM_Y):.2f} "
              f"z={mount.get('z', camera_mod.DEFAULT_CAM_Z):.2f} "
              f"pitch={mount.get('pitch', camera_mod.DEFAULT_CAM_PITCH):.1f}")

    ctx = ctx_factory()
    ctx.setup(world=world, vehicle=vehicle, client=client,
              config=config, session_dir=session_dir)

    # Mixer params must be requested BEFORE pygame.init() opens the device;
    # audio.init() then sets the channel layout + loads the sound registry.
    pygame.mixer.pre_init(audio.AUDIO_SR, -16, 2, 512)
    pygame.init()
    audio.init()
    engine_audio = EngineAudio()
    wheel = WheelInput(enabled=True)
    wheel.start()
    # SDL minimises a fullscreen window the moment it loses focus (e.g. a
    # click on the dashboard). Keep the driving view up; must be set before
    # the display is created.
    os.environ.setdefault("SDL_VIDEO_MINIMIZE_ON_FOCUS_LOSS", "0")
    num_displays = pygame.display.get_num_displays()
    if not (0 <= monitor < num_displays):
        print(f"[runner] --monitor {monitor} out of range "
              f"(0..{num_displays - 1} available) — falling back to 0")
        monitor = 0
    print(f"[runner] launching fullscreen on display {monitor} "
          f"of {num_displays} ({pygame.display.get_desktop_sizes()[monitor]})")
    # VSYNC (SCENARIO_VSYNC=0 disables): without it the loop and the panel's
    # refresh drift against each other — the picture tears and frames are
    # shown for uneven times, which reads as stutter. pygame only honours
    # vsync for an SDL-renderer (SCALED) or OpenGL window, so fullscreen goes
    # through SCALED: `display` is unchanged for handlers and overlays, SDL
    # uploads it as a texture and flip() presents it on the vertical blank.
    # At the panel's own size that is a 1:1 copy, no filtering.
    vsync = os.environ.get("SCENARIO_VSYNC", "1").strip() != "0"
    try:
        if not vsync:
            raise pygame.error("disabled by SCENARIO_VSYNC=0")
        os.environ.setdefault("SDL_RENDER_SCALE_QUALITY", "1")
        display = pygame.display.set_mode(
            (width, height), pygame.FULLSCREEN | pygame.SCALED,
            display=monitor, vsync=1)
    except pygame.error as e:
        print(f"[runner] vsync window not used ({e}) — the picture may tear")
        vsync = False
        display = pygame.display.set_mode((width, height), pygame.FULLSCREEN,
                                           display=monitor)
    print(f"[runner] vsync {'on' if vsync else 'off'}")
    pygame.display.set_caption(f"{args.quadrant} — quadrant runner")

    clock = pygame.time.Clock()
    font = pygame.font.SysFont("monospace", 14)

    print("Controls: WASD/arrows = drive, Space = brake, R = reverse, Esc/Q = quit")
    print("          Wheel input backend is reported by the [wheel_input] log above")
    control = carla.VehicleControl()

    telemetry_dir = session_dir
    session_summary = {}

    # Shared kwargs passed to every handler constructor.
    # Built once here; event_yaml is swapped per-event inside the loop.
    base_kwargs = dict(
        route        = route,
        world        = world,
        client       = client,
        vehicle      = vehicle,
        stream       = stream,
        display      = display,
        width        = width,
        height       = height,
        font         = font,
        control      = control,
        clock        = clock,
        telemetry_dir= telemetry_dir,
        context      = ctx,
    )

    try:
        prewarmed = None   # holds a pre-constructed handler from the previous event

        for (event, handler_cls), next_pair in _with_lookahead(handler_classes):
            next_event, next_handler_cls = (next_pair if next_pair
                                            else (None, None))

            ctx.on_event_start(event["id"])

            # Use prewarmed handler if available, otherwise construct cold.
            if prewarmed is not None:
                handler = prewarmed
                prewarmed = None
                print(f"[runner] using prewarmed handler for {event['id']}")
            else:
                handler = handler_cls(event_yaml=event, **base_kwargs)

            # Inject next-event info so the handler can prewarm if it wants to.
            # Existing handlers that don't use prewarm simply ignore these attrs.
            handler._next_handler_cls = next_handler_cls
            handler._next_event_yaml  = next_event
            handler._next_base_kwargs = base_kwargs  # shared ref, safe (read-only)

            # Re-sync the session HUD toggle at the TRUE event start: a
            # prewarmed handler snapshotted it at construction, mid-previous-
            # event, and would miss an F press made after that point.
            handler._hud_visible = events_base._hud_visible_session

            # Quadrant widgets drawn by ctx.draw (e.g. NVHA's HUD panel) read
            # per-handler state — reverse gear, automation — through this.
            ctx.active_handler = handler

            print(f"[runner] event_started {event['id']}")
            # Event-start sound at the true start (NOT in handler __init__ —
            # prewarm constructs the next handler mid-event and would fire
            # its intro early). Null slot = silent, as before.
            audio.play_slot(event, "on_event_start")
            # Per-event ambience bed (YAML `audio.ambience`): crossfades from
            # the previous event's bed; same name = no-op. Handlers may still
            # switch beds mid-event (e.g. NVLA rain onset).
            amb = ((event.get("audio") or {}).get("ambience"))
            if amb:
                audio.ambience(amb)
            try:
                while not handler.is_complete():
                    dt_ms = clock.tick(args.loop_fps)
                    dt_s  = dt_ms / 1000.0

                    for ev in pygame.event.get():
                        if ev.type == pygame.QUIT:
                            handler.request_quit()
                        elif (ev.type == pygame.KEYDOWN
                                and ev.key in (pygame.K_ESCAPE, pygame.K_q)):
                            handler.request_quit()
                        elif (ev.type == pygame.KEYDOWN
                                and ev.key == pygame.K_TAB
                                and not ev.mod & (pygame.KMOD_ALT
                                                  | pygame.KMOD_CTRL)):
                            # Global operator override (intercepted here, like
                            # Esc/Q, so it works in every quadrant regardless
                            # of the handler's own key handling): suspend or
                            # resume the event's automated driving. Alt/Ctrl
                            # combos (window switching) are ignored.
                            handler.toggle_autopilot_suspend(source="keyboard TAB")
                        else:
                            handler.handle_event(ev)

                    if handler.should_quit():
                        break

                    sim_time_s = world.get_snapshot().timestamp.elapsed_seconds
                    ctx.pre_frame(sim_time_s, dt_s)
                    keys = pygame.key.get_pressed()

                    # While a machine steers (ghost drive moves the physical
                    # wheel), wheel/pedal input must not feed back into the
                    # vehicle control.
                    if getattr(handler, "control_source", "manual") == "manual":
                        wheel.apply(control)
                    handler.per_frame(sim_time_s, dt_s, keys,
                                      wheel_active=wheel.is_active())
                    ctx.draw(display)
                    if getattr(handler, "autopilot_suspended", False):
                        _draw_autopilot_suspended_banner(display, font)
                    # "autopilot" == CARLA Traffic Manager drives the vehicle
                    # server-side; re-applying the (stale) shared control here
                    # races TM for authority every frame — visible as jerky
                    # braking/steering whenever the server tick rate drops
                    # (e.g. under a 1080p60 camera). "scripted" automation
                    # writes `control` each frame and still needs this send.
                    if getattr(handler, "control_source", "manual") != "autopilot":
                        vehicle.apply_control(control)
                    # Vehicle sound layer + ambience-duck housekeeping.
                    # real_speed_kmh is stashed on self by every handler's
                    # per_frame, so this costs no extra CARLA RPC. Under TM
                    # autopilot the shared control is stale (throttle ~0) —
                    # the rev formula is speed-dominated, so that's fine.
                    engine_audio.update(dt_s,
                                        getattr(handler, "real_speed_kmh", 0.0),
                                        control.throttle, control.brake,
                                        control.steer)
                    audio.update()
                    pygame.display.flip()

            finally:
                try:
                    summary = handler.teardown() or {}
                except Exception as e:
                    print(f"  (handler teardown error for {event['id']}: {e})")
                    summary = {}

                ctx.on_event_end(event["id"], summary)
                audio.play_slot(event, "on_event_end")

                # Harvest prewarmed next handler before reference is lost.
                prewarmed = handler._prewarmed_next  # None if handler didn't prewarm

                session_summary[event["id"]] = summary
                try:
                    summary_path = session_dir / "session_summary.json"
                    with open(summary_path, "w", encoding="utf-8") as f:
                        json.dump(session_summary, f, indent=2)
                except Exception as e:
                    print(f"  (incremental session summary write error: {e})")
                print(f"[runner] event_ended {event['id']}")

            if handler.should_quit():
                break
            if args.only is not None:
                break

    finally:
        # os._exit(0) below terminates the process immediately and
        # unconditionally — if an exception is propagating through this
        # finally (e.g. a bug in a handler's per_frame), it would otherwise
        # never reach Python's default handler: no traceback, exit code 0,
        # indistinguishable from a clean shutdown. Surface it here first.
        if sys.exc_info()[0] is not None:
            import traceback
            print("[runner] UNHANDLED EXCEPTION during the run (would "
                  "otherwise be silently swallowed by os._exit(0) below):")
            traceback.print_exc()
        try:
            summary_path = session_dir / "session_summary.json"
            with open(summary_path, "w", encoding="utf-8") as f:
                json.dump(session_summary, f, indent=2)
            print(f"[runner] saved session summary to "
                  f"{session_label / summary_path.name}")
        except Exception as e:
            print(f"  (session summary write error: {e})")

        print("[runner] shutdown")
        try:
            engine_audio.stop()
            audio.stop_all()
        except Exception as e:
            print(f"  (audio teardown error: {e})")
        try:
            ctx.teardown()
        except Exception as e:
            print(f"  (quadrant context teardown error: {e})")
        try:
            wheel.close()
        except Exception as e:
            print(f"  (wheel input close error: {e})")
        camera_mod.destroy(camera_sensor)
        ego_mod.destroy(vehicle)
        pygame.quit()
        # Force immediate process termination to prevent background rclpy/thread hangs.
        # (No local `import os` here: it would make `os` local to all of main()
        # and break every earlier os.* call with UnboundLocalError.)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
