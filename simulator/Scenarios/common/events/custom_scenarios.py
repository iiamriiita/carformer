from __future__ import annotations

import math
import random
import time
import traceback
from typing import Any, List, Optional

import carla

from .base import register, ParkingFlow
from .nvla.nvla_drive import NvlaManualDriveHandler
from .. import camera as camera_mod
from .. import parking_nav
from ..overlays import lane_edges
from ..overlays import minimap
from ..overlays import text_banner
from ..scenario_events import ScenarioEventLog


def _cached_map(handler):
    """world.get_map(), fetched once per handler.

    get_map() asks the server for the whole OpenDRIVE map and parses it again
    on EVERY call (~5 ms on Town03). Called from per_frame it cost more than
    the rest of the frame put together; the map cannot change while a handler
    is alive, so one copy is kept.
    """
    amap = getattr(handler, "_custom_map_cache", None)
    if amap is None:
        amap = handler.world.get_map()
        handler._custom_map_cache = amap
    return amap


@register("custom/blocked_van_drive")
class CustomBlockedVanHandler(NvlaManualDriveHandler):
    """Scenario 1: Furgoneta de reparto con seguimiento estricto de carril y paradas."""

    def __init__(self, event_yaml: dict[str, Any], **kwargs: Any) -> None:
        super().__init__(event_yaml=event_yaml, **kwargs)
        overlays = event_yaml.get("overlays") or []
        self._show_lane_edges = False
        cfg = event_yaml.get("blocked_van", {}) or {}
        route = kwargs.get("route") or {}
        self._registered_parking = dict(route.get("parking") or {})
        self.van_speed_kmh = float(cfg.get("van_speed_kmh", 14.0))
        self.drive_interval_s = float(cfg.get("drive_interval_s", 14.0))
        self.stop_duration_s = float(cfg.get("stop_duration_s", 6.0))
        self.keep_distance_m = float(cfg.get("keep_distance_m", 9.0))
        # Before a stop the van lets the driver catch up; it brakes once the
        # driver follows closely enough that the stop needs a quick reaction.
        self.approach_s = float(cfg.get("approach_s", 12.0))
        self.approach_min_kmh = float(cfg.get("approach_min_kmh", 30.0))
        self.stop_gap_min_s = float(cfg.get("stop_gap_min_s", 1.4))
        self.stop_gap_max_s = float(cfg.get("stop_gap_max_s", 2.0))
        self.stop_wait_max_s = float(cfg.get("stop_wait_max_s", 8.0))
        self.stop_count_limit = max(0, int(cfg.get("stop_count", 3)))
        configured_stop_times = cfg.get("stop_times_s")
        if isinstance(configured_stop_times, list):
            self.stop_times_s = [float(value) for value in configured_stop_times[:self.stop_count_limit]]
        else:
            duration_s = float(event_yaml.get("duration_s", 240.0))
            if self.stop_count_limit <= 0:
                self.stop_times_s = []
            else:
                self.stop_times_s = [
                    duration_s * (1.0 - 0.75 * (1.0 - index / self.stop_count_limit))
                    for index in range(1, self.stop_count_limit + 1)
                ]

        self._van: Optional[carla.Vehicle] = None
        self._pedestrians: List[carla.Walker] = []
        self._oncoming_cars: List[carla.Vehicle] = []
        self._van_spawned = False
        self._van_started = False
        self._phase_timer = 0.0
        self._van_stopped = False
        self._scheduled_stop_count = 0
        self._banner_msg = ""
        self._banner_until = 0.0
        self._event_log = ScenarioEventLog(self.telemetry_dir)

        self._spawn_delivery_van()

    def _find_blueprint(self, patterns: List[str]) -> Optional[carla.ActorBlueprint]:
        bp_lib = self.world.get_blueprint_library()
        for pat in patterns:
            matches = bp_lib.filter(pat)
            if matches:
                return random.choice(list(matches))
        return None

    def _next_straight_waypoint(self, wp: carla.Waypoint, step_m: float = 4.0) -> Optional[carla.Waypoint]:
        """Devuelve el siguiente waypoint del mismo carril evitando giros bruscos o cambios de carril."""
        next_wps = wp.next(step_m)
        if not next_wps:
            return None
        cur_yaw = wp.transform.rotation.yaw
        return min(
            next_wps,
            key=lambda w: abs((w.transform.rotation.yaw - cur_yaw + 180.0) % 360.0 - 180.0),
        )

    def _gap_to_van_m(self) -> float:
        """Free road between the car's front and the van's rear."""
        return (self.vehicle.get_location().distance(self._van.get_location())
                - self.vehicle.bounding_box.extent.x
                - self._van.bounding_box.extent.x)

    def _stop_due(self) -> bool:
        """True when the next stop should happen now: its time has come and
        the driver is right behind the van (or has not been for too long)."""
        late_s = self._moving_time_s - self.stop_times_s[self._scheduled_stop_count]
        if late_s < 0.0:
            return False
        if late_s >= self.stop_wait_max_s:
            return True
        ego_tf = self.vehicle.get_transform()
        van_tf = self._van.get_transform()
        to_van = van_tf.location - ego_tf.location
        in_view = max(
            abs((yaw - ego_tf.rotation.yaw + 180.0) % 360.0 - 180.0)
            for yaw in (math.degrees(math.atan2(to_van.y, to_van.x)),
                        van_tf.rotation.yaw)) < 15.0
        return (in_view and self.speed_mps >= 5.5
                and self.stop_gap_min_s <= self._gap_to_van_m() / self.speed_mps
                <= self.stop_gap_max_s)

    def _van_target_kmh(self) -> float:
        """Normal speed; shortly before a stop, the speed that brings the
        driver to the wanted gap."""
        if (self._scheduled_stop_count >= len(self.stop_times_s)
                or self._moving_time_s
                < self.stop_times_s[self._scheduled_stop_count] - self.approach_s):
            return self.van_speed_kmh
        gap_s = 0.5 * (self.stop_gap_min_s + self.stop_gap_max_s)
        error_m = self._gap_to_van_m() - gap_s * max(self.speed_mps, 5.5)
        return min(max(3.6 * self.speed_mps - 1.2 * error_m, self.approach_min_kmh),
                   self.van_speed_kmh)

    def _drive_van_along_lane(self) -> None:
        """Controla directamente dirección y velocidad de la furgoneta para que jamás se salga de su carril."""
        if self._van is None or not self._van.is_alive:
            return

        amap = _cached_map(self)
        van_tf = self._van.get_transform()
        van_loc = van_tf.location
        wp = amap.get_waypoint(van_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None:
            return

        target_wp = wp
        for _ in range(2):
            nxt = self._next_straight_waypoint(target_wp, step_m=3.5)
            if nxt is None:
                break
            target_wp = nxt

        t_loc = target_wp.transform.location
        dx = t_loc.x - van_loc.x
        dy = t_loc.y - van_loc.y
        target_yaw = math.degrees(math.atan2(dy, dx))
        yaw_err = (target_yaw - van_tf.rotation.yaw + 180.0) % 360.0 - 180.0
        steer = max(-1.0, min(1.0, yaw_err / 32.0))

        target_kmh = self._van_target_kmh()
        desired_kmh = target_kmh * (0.65 if abs(yaw_err) > 12.0 else 1.0)
        vel = self._van.get_velocity()
        cur_kmh = 3.6 * math.hypot(vel.x, vel.y)

        if cur_kmh < desired_kmh - 1.0:
            throttle = min(0.75, 0.35 + (desired_kmh - cur_kmh) * 0.05)
            brake = 0.0
        elif cur_kmh > desired_kmh + 1.5:
            throttle = 0.0
            brake = min(0.6, (cur_kmh - desired_kmh) * 0.08)
            if target_kmh < self.van_speed_kmh:
                brake = min(brake, 0.15)   # slow down gently, it is not the stop
        else:
            throttle = 0.30
            brake = 0.0

        self._van.apply_control(carla.VehicleControl(
            throttle=throttle,
            steer=steer,
            brake=brake,
            hand_brake=False,
            reverse=False,
            manual_gear_shift=False,
        ))

    def _spawn_delivery_van(self) -> None:
        amap = _cached_map(self)
        ego_tf = self.vehicle.get_transform()
        wp = amap.get_waypoint(ego_tf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None:
            return

        bp = self._find_blueprint([
            "vehicle.volkswagen.t2*",
            "vehicle.ford.ambulance",
            "vehicle.carlamotors.europe",
            "vehicle.*",
        ])
        if bp is None:
            return
        if bp.has_attribute("color"):
            bp.set_attribute("color", "255,200,0")

        van = None
        for dist in (self.keep_distance_m, self.keep_distance_m + 4.0, self.keep_distance_m + 8.0):
            next_wps = wp.next(dist)
            if not next_wps:
                continue
            spawn_tf = next_wps[0].transform
            spawn_tf.location.z += 0.5
            van = self.world.try_spawn_actor(bp, spawn_tf)
            if van is not None:
                break

        if van is None:
            print("[custom_blocked] WARN: no se pudo hacer spawn de la furgoneta delante")
            return

        self._van = van
        self._van_spawned = True
        self._phase_timer = 0.0
        self._van_stopped = False
        van.set_autopilot(False)
        van.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=False))

    def _red_traffic_light_ahead(self, max_dist_m: float = 16.0) -> bool:
        """Devuelve True si la furgoneta se acerca a un semáforo en rojo o ámbar de su carril."""
        if self._van is None or not self._van.is_alive:
            return False

        # 1. Comprobación nativa de CARLA (funciona justo antes de entrar en la línea de detención)
        if self._van.is_at_traffic_light():
            tl = self._van.get_traffic_light()
            if tl is not None and tl.get_state() in (
                carla.TrafficLightState.Red,
                carla.TrafficLightState.Yellow,
            ):
                return True

        # 2. Comprobación anticipada por proximidad y orientación (para frenar suavemente desde 16 m)
        van_tf = self._van.get_transform()
        van_loc = van_tf.location
        fwd = van_tf.get_forward_vector()

        # Stop lines never move: the light list and each light's stop-line
        # waypoints are fetched from the server once, not every frame. Only
        # the light's state (a local read) is checked per frame, and only for
        # a stop line that is actually ahead of the van.
        stop_lines = getattr(self, "_tl_stop_lines", None)
        if stop_lines is None:
            stop_lines = []
            for tl in self.world.get_actors().filter("traffic.traffic_light"):
                # En CARLA, los waypoints afectados por el semáforo marcan exactamente la línea de parada
                for stop_wp in tl.get_affected_lane_waypoints():
                    stop_lines.append((tl, stop_wp.transform.location,
                                       stop_wp.transform.get_forward_vector()))
            self._tl_stop_lines = stop_lines

        for tl, s_loc, tl_fwd in stop_lines:
            dx = s_loc.x - van_loc.x
            dy = s_loc.y - van_loc.y
            if abs(dx) > max_dist_m or abs(dy) > max_dist_m:
                continue
            if van_loc.distance(s_loc) > max_dist_m:
                continue

            forward_proj = dx * fwd.x + dy * fwd.y
            lateral_proj = abs(-dx * fwd.y + dy * fwd.x)

            # Comprobar que la línea de parada está delante (entre 1 m y max_dist_m) y en el mismo sentido
            same_direction = (fwd.x * tl_fwd.x + fwd.y * tl_fwd.y) > 0.65

            if (1.0 <= forward_proj <= max_dist_m and lateral_proj < 2.5 and same_direction
                    and tl.get_state() in (carla.TrafficLightState.Red,
                                           carla.TrafficLightState.Yellow)):
                return True

        return False

    def _walkers(self) -> list:
        """Every pedestrian in the world. The actor list is asked from the
        server at most every 0.5 s; pedestrians this handler spawned itself
        are always included at once."""
        now = time.monotonic()
        if now - getattr(self, "_walker_cache_t", -1e9) >= 0.5:
            self._walker_cache = list(self.world.get_actors().filter("walker.pedestrian.*"))
            self._walker_cache_t = now
        known = {w.id for w in self._walker_cache}
        return self._walker_cache + [w for w in self._pedestrians
                                     if w is not None and w.id not in known]

    def _pedestrian_in_front(self, max_dist_m: float = 12.0) -> bool:
        """Detecta peatones que estén invadiendo el carril delante del morro de la furgoneta."""
        if self._van is None or not self._van.is_alive:
            return False
        van_tf = self._van.get_transform()
        van_loc = van_tf.location
        fwd = van_tf.get_forward_vector()

        for walker in self._walkers():
            if not walker.is_alive:
                continue
            w_loc = walker.get_location()
            if van_loc.distance(w_loc) > max_dist_m:
                continue
            dx = w_loc.x - van_loc.x
            dy = w_loc.y - van_loc.y
            forward_proj = dx * fwd.x + dy * fwd.y
            lateral_proj = abs(-dx * fwd.y + dy * fwd.x)
            # Solo detecta peatones dentro del carril real (< 2.2 m), ignorando los que esperan en aceras
            if 0.5 <= forward_proj <= max_dist_m and lateral_proj < 2.2:
                return True
        return False

    def _spawn_crossing_pedestrian(self) -> None:
        if self._van is None or not self._van.is_alive:
            return
        amap = _cached_map(self)
        van_loc = self._van.get_location()
        ego_loc = self.vehicle.get_location()
        van_wp = amap.get_waypoint(van_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        if van_wp is None:
            return

        # Avanzamos 10 m en pasos de 2.5 m siguiendo la recta real de la furgoneta
        target_wp = van_wp
        for _ in range(4):
            nxt = self._next_straight_waypoint(target_wp, step_m=2.5)
            if nxt is None:
                break
            target_wp = nxt

        t_tf = target_wp.transform
        # Garantizar que el punto de cruce está MÁS LEJOS de tu coche que la propia furgoneta
        if t_tf.location.distance(ego_loc) <= van_loc.distance(ego_loc) + 3.0:
            return

        right = t_tf.get_right_vector()
        start_loc = carla.Location(
            x=t_tf.location.x + right.x * 3.6,
            y=t_tf.location.y + right.y * 3.6,
            z=t_tf.location.z + 0.5,
        )
        cross_dir = carla.Vector3D(x=-right.x, y=-right.y, z=0.0)
        yaw = math.degrees(math.atan2(cross_dir.y, cross_dir.x))
        spawn_tf = carla.Transform(start_loc, carla.Rotation(yaw=yaw))

        bp = self._find_blueprint(["walker.pedestrian.*"])
        if bp is None:
            return
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")

        walker = self.world.try_spawn_actor(bp, spawn_tf)
        if walker is not None:
            ctrl = carla.WalkerControl()
            ctrl.direction = cross_dir
            ctrl.speed = 1.6
            walker.apply_control(ctrl)
            self._pedestrians.append(walker)

    def _spawn_oncoming_blocker(self) -> None:
        if self._van is None or not self._van.is_alive:
            return
        amap = _cached_map(self)
        van_wp = amap.get_waypoint(self._van.get_location(), project_to_road=True)
        if van_wp is None:
            return
        left_wp = van_wp.get_left_lane()
        if left_wp is None or left_wp.lane_type != carla.LaneType.Driving:
            return

        ahead_list = left_wp.next(35.0) if left_wp.lane_id * van_wp.lane_id > 0 else left_wp.previous(35.0)
        if not ahead_list:
            return
        tf = ahead_list[0].transform
        tf.location.z += 0.5

        bp = self._find_blueprint(["vehicle.audi.tt", "vehicle.toyota.prius", "vehicle.*"])
        if bp is None:
            return
        car = self.world.try_spawn_actor(bp, tf)
        if car is not None:
            try:
                tm = self.client.get_trafficmanager(8000) if getattr(self, "client", None) else None
                if tm is not None:
                    car.set_autopilot(True, tm.get_port())
                    tm.auto_lane_change(car, False)
            except Exception:
                pass
            self._oncoming_cars.append(car)

    def _activate_registered_parking(self) -> bool:
        parking = self._registered_parking
        if not parking:
            return False

        loc = carla.Location(
            float(parking["x"]),
            float(parking["y"]),
            float(parking.get("z", 0.0)),
        )
        wp = _cached_map(self).get_waypoint(
            loc,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if wp is None:
            print("[custom_blocked] WARN: registered parking is not on a safe driving lane")
            return False

        road_z = float(wp.transform.location.z)
        self._parking_pose = {
            "x": float(wp.transform.location.x),
            "y": float(wp.transform.location.y),
            "z": road_z,
            "radius": float(parking.get("radius", 5.0)),
            "yaw": float(parking.get("yaw", wp.transform.rotation.yaw)),
        }
        self._show_arrow = True
        self._parking_flow = ParkingFlow(
            parking=self._parking_pose,
            end_trigger={"type": "parking_zone"},
            event_id=self.event_id,
        )
        self._state = self.STATE_PARK_CUE
        print(
            f"[custom_blocked] parking set to registered road spot "
            f"({self._parking_pose['x']:.2f}, {self._parking_pose['y']:.2f}, "
            f"road_z={road_z:.2f})"
        )
        return True

    def _maybe_activate_parking_cue(self) -> None:
        if not self._timer_started:
            return
        time_left = self.duration_s - self._moving_time_s
        if time_left > self.park_cue_s:
            return
        if self._activate_registered_parking():
            return
        super()._maybe_activate_parking_cue()

    def _force_parking_cue(self) -> None:
        if not self._activate_registered_parking():
            super()._force_parking_cue()

    def per_frame(self, sim_time_s: float, dt_s: float, keys: Any, wheel_active: bool = False) -> None:
        super().per_frame(sim_time_s, dt_s, keys, wheel_active=wheel_active)

        if self._show_lane_edges:
            lane_edges.draw(
                self.display,
                self.stream,
                self.vehicle,
                self.width,
                self.height,
                camera_mod.ACTIVE_FOV,
            )

        try:
            if not self._van_spawned:
                self._spawn_delivery_van()
                return

            if self._van is None or not self._van.is_alive:
                return

            # Limpiar peatones propios que ya cruzaron (tras 5.0 s)
            if not hasattr(self, "_ped_timers"):
                self._ped_timers: dict[int, float] = {}
            alive_peds: List[carla.Walker] = []
            for w in self._pedestrians:
                if w is None or not w.is_alive:
                    continue
                self._ped_timers[w.id] = self._ped_timers.get(w.id, 0.0) + dt_s
                if self._ped_timers[w.id] >= 5.0:
                    try:
                        w.destroy()
                    except Exception:
                        pass
                else:
                    alive_peds.append(w)
            self._pedestrians = alive_peds

            # 1. Quieta y frenada hasta que terminen TODOS los mensajes introductorios
            if not self._intro.all_shown(sim_time_s):
                self._van.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=False))
                return

            if not self._van_started:
                self._van_started = True
                self._phase_timer = 0.0

            # 2b. Detenerse ante semáforo en rojo o ámbar en su carril
            if not self._van_stopped and self._red_traffic_light_ahead(max_dist_m=16.0):
                self._van.apply_control(carla.VehicleControl(throttle=0.0, brake=0.85, hand_brake=False))
                return

            self._phase_timer += dt_s

            # 3. Parada programada de reparto
            stop_due = (
                self._scheduled_stop_count < len(self.stop_times_s)
                and self._stop_due()
            )
            if (not self._van_stopped
                    and self._scheduled_stop_count < self.stop_count_limit
                    and stop_due):
                self._van_stopped = True
                self._phase_timer = 0.0
                self._scheduled_stop_count += 1
                self._van.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=False))
                # A stop that coincides with the parking cue is logged but is
                # not an event: a reaction could be to either of them.
                parking_cue = self._state != self.STATE_DRIVING
                self._event_log.mark(
                    "van_stop", f"Van stop {self._scheduled_stop_count}",
                    sim_time_s, ego=self.vehicle, actor=self._van,
                    is_event=not parking_cue,
                    note="same moment as the parking cue" if parking_cue else "",
                )
                try:
                    self._van.set_light_state(carla.VehicleLightState(
                        carla.VehicleLightState.RightBlinker
                        | carla.VehicleLightState.LeftBlinker
                        | carla.VehicleLightState.Brake
                    ))
                except Exception:
                    pass
                self._spawn_oncoming_blocker()
                self._banner_msg = "Delivery van stopping ahead"
                self._banner_until = sim_time_s + 4.0

            elif self._van_stopped:
                self._van.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=False))
                if self._phase_timer >= self.stop_duration_s:
                    self._van_stopped = False
                    self._phase_timer = 0.0
                    try:
                        self._van.set_light_state(carla.VehicleLightState.NONE)
                    except Exception:
                        pass
            else:
                # 4. Conducción controlada por waypoints del propio carril
                self._drive_van_along_lane()

            amap = _cached_map(self)
            ego_wp = amap.get_waypoint(self.vehicle.get_location(), project_to_road=True)
            van_wp = amap.get_waypoint(self._van.get_location(), project_to_road=True)
            if ego_wp and van_wp and ego_wp.road_id == van_wp.road_id and ego_wp.lane_id != van_wp.lane_id:
                if sim_time_s >= self._banner_until:
                    self._banner_msg = "Do not overtake — stay behind the delivery van"
                    self._banner_until = sim_time_s + 2.5

        except Exception:
            print("[custom_blocked] ERROR en per_frame:")
            traceback.print_exc()

    def teardown(self) -> dict[str, Any]:
        for actor in [self._van, *self._pedestrians, *self._oncoming_cars]:
            if actor is None:
                continue
            try:
                if actor.is_alive:
                    actor.destroy()
            except (Exception, RuntimeError):
                pass
        return super().teardown()

@register("custom/near_miss_drive")
class CustomNearMissHandler(NvlaManualDriveHandler):
    """Scenario 2 (Determinista): Peatones fijos cruzan repentinamente en puntos exactos de la ruta."""

    FIXED_PEDESTRIAN_MODELS = [
        "walker.pedestrian.0001",
        "walker.pedestrian.0002",
        "walker.pedestrian.0003",
        "walker.pedestrian.0004",
    ]

    def __init__(self, event_yaml: dict[str, Any], **kwargs: Any) -> None:
        super().__init__(event_yaml=event_yaml, **kwargs)
        route = kwargs.get("route") or {}
        self._registered_parking = dict(route.get("parking") or {})
        self._registered_route = route.get("route") or []
        cfg = event_yaml.get("near_miss", {}) or {}
        self.spawn_ahead_m = float(cfg.get("spawn_ahead_m", 19.0))
        self.pedestrian_speed_mps = float(cfg.get("pedestrian_speed_mps", 2.8))
        self.appear_ahead_m = float(cfg.get("appear_ahead_m", self.spawn_ahead_m))
        self.crossing_trigger_s = float(cfg.get("crossing_trigger_s", 2.0))
        self.crossing_min_m = float(cfg.get("crossing_min_m", 6.0))
        self.crossing_max_m = float(cfg.get("crossing_max_m", 28.0))
        self.trigger_distances_m = [
            float(d) for d in cfg.get("trigger_distances_m", [
                110.0, 420.0, 760.0, 1100.0, 1500.0,
                1900.0, 2200.0, 2600.0, 3000.0, 3400.0,
                3800.0, 4200.0, 4600.0, 5000.0,
            ])
        ]

        overlays = event_yaml.get("overlays", {}) or {}
        self._show_lane_edges = False

        self._fixed_route: List[carla.Transform] = []
        self._fixed_route_arc: List[float] = []
        self._distance_traveled_m: float = 0.0
        self._last_ego_loc: Optional[carla.Location] = None
        self._next_trigger_idx: int = 0

        self._walkers: List[carla.Walker] = []
        self._active_walker: Optional[carla.Walker] = None
        self._banner_msg = ""
        self._banner_until = 0.0
        self._hard_brake_logged = False
        self._event_log = ScenarioEventLog(self.telemetry_dir)

        self._load_fixed_route()

        route_points = list(route.get("route") or [])
        route_points = route_points + route_points
        route_xy = [
            (float(p["x"]), float(p["y"]))
            for p in route_points
            if isinstance(p, dict) and "x" in p and "y" in p
        ]
        if len(route_xy) >= 2:
            minimap.set_route(route_xy, route_xy[0], route_xy[-1])
            print(f"[custom_near_miss] minimap route set ({len(route_xy)} points)")
        if self._registered_parking:
            minimap.set_parking_marker(
                float(self._registered_parking["x"]),
                float(self._registered_parking["y"]),
            )

    def _activate_registered_parking(self) -> bool:
        parking = self._registered_parking
        if not parking:
            return False

        loc = carla.Location(
            float(parking["x"]),
            float(parking["y"]),
            float(parking.get("z", 0.0)),
        )
        wp = _cached_map(self).get_waypoint(
            loc,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if wp is None or wp.is_junction:
            print("[custom_near_miss] WARN: registered parking is not on a safe driving lane")
            return False

        road_z = float(wp.transform.location.z)
        self._parking_pose = {
            "x": float(wp.transform.location.x),
            "y": float(wp.transform.location.y),
            "z": road_z,
            "radius": float(parking.get("radius", 5.0)),
            "yaw": float(parking.get("yaw", wp.transform.rotation.yaw)),
        }
        self._show_arrow = True
        self._parking_flow = ParkingFlow(
            parking=self._parking_pose,
            end_trigger={"type": "parking_zone"},
            event_id=self.event_id,
        )
        self._state = self.STATE_PARK_CUE
        print(
            f"[custom_near_miss] parking set to registered road spot "
            f"({self._parking_pose['x']:.2f}, {self._parking_pose['y']:.2f}, "
            f"road_z={road_z:.2f})"
        )
        return True

    def _maybe_activate_parking_cue(self) -> None:
        if not self._timer_started:
            return
        time_left = self.duration_s - self._moving_time_s
        if time_left > self.park_cue_s:
            return
        if self._activate_registered_parking():
            return
        super()._maybe_activate_parking_cue()

    def _force_parking_cue(self) -> None:
        if not self._activate_registered_parking():
            super()._force_parking_cue()

    def _load_fixed_route(self) -> None:
        amap = _cached_map(self)
        raw_route = getattr(self, "_route_waypoints", None) or getattr(self, "route_waypoints", None)
        if not raw_route:
            raw_route = getattr(self, "_registered_route", None)
        if raw_route and len(raw_route) > 5:
            lap_route = list(raw_route)
            doubled_route = lap_route + lap_route
            for item in doubled_route:
                if hasattr(item, "transform"):
                    self._fixed_route.append(item.transform)
                elif isinstance(item, dict):
                    loc = carla.Location(x=float(item["x"]), y=float(item["y"]), z=float(item.get("z", 0.3)))
                    wp = amap.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                    if wp is not None:
                        self._fixed_route.append(wp.transform)

        self._fixed_route_arc = []
        arc = 0.0
        for i, tf in enumerate(self._fixed_route):
            if i == 0:
                self._fixed_route_arc.append(0.0)
                continue
            prev = self._fixed_route[i - 1].location
            cur = tf.location
            arc += math.hypot(cur.x - prev.x, cur.y - prev.y)
            self._fixed_route_arc.append(arc)

    def _find_exact_walker_bp(self, index: int) -> Optional[carla.ActorBlueprint]:
        bp_lib = self.world.get_blueprint_library()
        model_id = self.FIXED_PEDESTRIAN_MODELS[index % len(self.FIXED_PEDESTRIAN_MODELS)]
        for pat in (model_id, "walker.pedestrian.*"):
            matches = bp_lib.filter(pat)
            if matches:
                bp = list(matches)[0]
                if bp.has_attribute("is_invincible"):
                    bp.set_attribute("is_invincible", "false")
                return bp
        return None

    def _crossing_distance_m(self) -> float:
        """Distance (car centre to pedestrian) at which the pedestrian starts:
        the front of the car is crossing_trigger_s away at the current speed."""
        gap = self.speed_mps * self.crossing_trigger_s
        gap = min(max(gap, self.crossing_min_m), self.crossing_max_m)
        return gap + self.vehicle.bounding_box.extent.x

    def _trigger_fixed_pedestrian(self, trigger_index: int) -> bool:
        """Coloca el peatón en el punto exacto de la ruta situado spawn_ahead_m por delante del trigger."""
        target_tf: Optional[carla.Transform] = None

        if self._fixed_route and self._fixed_route_arc:
            dist_at_cross = self.trigger_distances_m[trigger_index] + self.spawn_ahead_m
            total_arc = self._fixed_route_arc[-1]
            dist_at_cross = min(dist_at_cross, total_arc)
            idx = min(
                range(len(self._fixed_route_arc)),
                key=lambda i: abs(self._fixed_route_arc[i] - dist_at_cross),
            )

            amap = _cached_map(self)
            target_tf = None
            candidate_indices = [idx]
            for offset in range(1, 201):
                if idx - offset >= 0:
                    candidate_indices.append(idx - offset)
                if idx + offset < len(self._fixed_route):
                    candidate_indices.append(idx + offset)
            for candidate_idx in candidate_indices:
                candidate_wp = amap.get_waypoint(
                    self._fixed_route[candidate_idx].location,
                    project_to_road=True,
                    lane_type=carla.LaneType.Driving,
                )
                if candidate_wp is not None and not candidate_wp.is_junction:
                    # Revalidate the exact projected point rather than accepting
                    # a waypoint whose local transform is still on a junction.
                    projected = amap.get_waypoint(
                        candidate_wp.transform.location,
                        project_to_road=True,
                        lane_type=carla.LaneType.Driving,
                    )
                    if projected is not None and not projected.is_junction:
                        target_tf = projected.transform
                        break
            if target_tf is None:
                target_tf = self._fixed_route[idx]
        else:
            amap = _cached_map(self)
            wp = amap.get_waypoint(self.vehicle.get_location(), project_to_road=True, lane_type=carla.LaneType.Driving)
            if wp is not None:
                nxt = wp.next(self.spawn_ahead_m)
                if nxt:
                    target_tf = nxt[0].transform

        if target_tf is None:
            return False

        right = target_tf.get_right_vector()
        start_loc = carla.Location(
            x=target_tf.location.x + right.x * 3.8,
            y=target_tf.location.y + right.y * 3.8,
            z=target_tf.location.z + 0.5,
        )
        cross_dir = carla.Vector3D(x=-right.x, y=-right.y, z=0.0)
        yaw = math.degrees(math.atan2(cross_dir.y, cross_dir.x))
        spawn_tf = carla.Transform(start_loc, carla.Rotation(yaw=yaw))

        bp = self._find_exact_walker_bp(trigger_index)
        if bp is None:
            return False

        walker = self.world.try_spawn_actor(bp, spawn_tf)
        if walker is None:
            for lateral in (2.8, 2.2, 1.75):
                retry_loc = carla.Location(
                    x=target_tf.location.x + right.x * lateral,
                    y=target_tf.location.y + right.y * lateral,
                    z=target_tf.location.z + 0.5,
                )
                retry_tf = carla.Transform(retry_loc, spawn_tf.rotation)
                walker = self.world.try_spawn_actor(bp, retry_tf)
                if walker is not None:
                    start_loc = retry_loc
                    break
        if walker is None:
            print(
                f"[custom_near_miss] Peatón fijo #{trigger_index + 1} "
                f"could not spawn on route at ({target_tf.location.x:.1f}, "
                f"{target_tf.location.y:.1f})"
            )
            return False

        # Spawn visible, but hold until the ego is close enough. This gives
        # the participant a clear near-miss cue without letting it cross early.
        ctrl = carla.WalkerControl()
        ctrl.direction = cross_dir
        ctrl.speed = 0.0
        walker.apply_control(ctrl)

        setattr(walker, "_near_miss_cross_dir", cross_dir)
        setattr(walker, "_near_miss_crossing", False)
        setattr(walker, "_near_miss_number", trigger_index + 1)
        self._walkers.append(walker)
        self._active_walker = walker
        self._hard_brake_logged = False
        print(
            f"[custom_near_miss] Peatón fijo #{trigger_index + 1} spawneado en "
            f"({start_loc.x:.1f}, {start_loc.y:.1f})"
        )
        return True

    def per_frame(self, sim_time_s: float, dt_s: float, keys: Any, wheel_active: bool = False) -> None:
        super().per_frame(sim_time_s, dt_s, keys, wheel_active=wheel_active)

        ego_loc = self.vehicle.get_location()
        minimap.update_route_progress(ego_loc.x, ego_loc.y)

        if self._show_lane_edges:
            lane_edges.draw(
                self.display,
                self.stream,
                self.vehicle,
                self.width,
                self.height,
                camera_mod.ACTIVE_FOV,
            )

        try:
            if not self._intro.all_shown(sim_time_s):
                self._last_ego_loc = self.vehicle.get_location()
                return

            cur_loc = self.vehicle.get_location()
            if self._last_ego_loc is not None:
                self._distance_traveled_m += cur_loc.distance(self._last_ego_loc)
            self._last_ego_loc = cur_loc

            # Disparar cada peatón siempre en la misma distancia exacta de ruta
            if self._next_trigger_idx < len(self.trigger_distances_m):
                # Same fixed spot, but standing there before it can be seen.
                target_d = (self.trigger_distances_m[self._next_trigger_idx]
                            + self.spawn_ahead_m - self.appear_ahead_m)
                if self._distance_traveled_m >= target_d:
                    self._trigger_fixed_pedestrian(self._next_trigger_idx)
                    self._next_trigger_idx += 1

            # Start each pedestrian independently. `_active_walker` alone
            # used to leave earlier pedestrians holding forever after a later
            # one spawned.
            for walker in self._walkers:
                if walker is None or not walker.is_alive:
                    continue
                ego_distance = cur_loc.distance(walker.get_location())
                already_crossing = bool(getattr(walker, "_near_miss_crossing", False))
                if ego_distance <= self._crossing_distance_m() and not already_crossing:
                    cross_dir = getattr(walker, "_near_miss_cross_dir", None)
                    if cross_dir is not None:
                        ctrl = carla.WalkerControl()
                        ctrl.direction = cross_dir
                        ctrl.speed = self.pedestrian_speed_mps
                        walker.apply_control(ctrl)
                        setattr(walker, "_near_miss_crossing", True)
                        self._event_log.mark(
                            "pedestrian_crossing",
                            f"Pedestrian {getattr(walker, '_near_miss_number', '?')}",
                            sim_time_s, ego=self.vehicle, actor=walker,
                            note=("after the parking cue"
                                  if self._state != self.STATE_DRIVING else ""),
                        )
                        print(
                            f"[custom_near_miss] Peatón cruzando a "
                            f"{ego_distance:.1f}m del vehículo"
                        )

            # Detectar frenada brusca ante el peatón activo
            if self._active_walker is not None and self._active_walker.is_alive:
                dist = cur_loc.distance(self._active_walker.get_location())
                if dist < 24.0 and self.control.brake >= 0.65 and not self._hard_brake_logged:
                    self._hard_brake_logged = True
                    self._banner_msg = "NEAR MISS! Pedestrian crossing — hard braking detected"
                    self._banner_until = sim_time_s + 3.5
                    print(f"[custom_near_miss] Frenada brusca detectada a {dist:.1f}m del peatón")

        except Exception:
            print("[custom_near_miss] ERROR en per_frame:")
            traceback.print_exc()

    def teardown(self) -> dict[str, Any]:
        minimap.clear_route()
        minimap.clear_parking_marker()
        for w in self._walkers:
            if w is not None and w.is_alive:
                try:
                    w.destroy()
                except Exception:
                    pass
        return super().teardown()

@register("custom/detour_pressure_drive")
class CustomDetourPressureHandler(NvlaManualDriveHandler):
    """Scenario 3: drive to one fixed destination under time pressure.

    The map shows the way to the destination from the start. The roadblocks (a
    truck and a bus side by side) stand at fixed places before the drive
    begins. When the driver comes close to one that is on the way, the message
    appears and the line goes off the map: the driver has to find another way
    alone. Once they have turned off, the map shows the way again. The
    destination is also the parking spot.
    """

    def __init__(self, event_yaml: dict[str, Any], **kwargs: Any) -> None:
        super().__init__(event_yaml=event_yaml, **kwargs)
        cfg = event_yaml.get("detour_event", {}) or {}
        self.announce_m = float(cfg.get("announce_m", 55.0))
        self.arrival_m = float(cfg.get("arrival_m", 50.0))
        self._destination = self._load_destination(event_yaml["destination"])
        self._parking_nav = parking_nav.ParkingNav(self._road_graph, self._destination)

        self.search_max_s = float(cfg.get("search_max_s", 30.0))
        self._search_started: Optional[float] = None   # looking for a way alone

        self._closed_xy: List[tuple] = []      # roadblocks the driver knows of
        self._banner_msg = ""
        self._banner_until = 0.0

        self._event_log = ScenarioEventLog(self.telemetry_dir)
        self._trucks = self._load_blockers([
            "vehicle.carlamotors.carlacola",
            "vehicle.tesla.cybertruck",
            "vehicle.ford.ambulance",
        ], len(cfg["roadblocks"]), row=0)
        self._buses = self._load_blockers([
            "vehicle.mitsubishi.fusorosa",
            "vehicle.volkswagen.t2_2021",
            "vehicle.carlamotors.europe",
        ], len(cfg["roadblocks"]), row=1)
        self._blockers: List[carla.Actor] = self._trucks + self._buses
        # Everything is in place before the drive starts, so the driver never
        # sees a vehicle appear.
        self._roadblocks = [self._place_roadblock(i, spot)
                            for i, spot in enumerate(cfg["roadblocks"])]
        self._announced: set = set()

    def _load_blockers(self, patterns: List[str], count: int,
                       row: int) -> List[carla.Actor]:
        bp = self._find_exact_bp(patterns)
        actors: List[carla.Actor] = []
        if bp is None:
            return actors
        for i in range(count):
            actor = self.world.try_spawn_actor(bp, carla.Transform(
                carla.Location(-400.0 - 20.0 * i, 400.0 + 20.0 * row, -20.0)))
            if actor is not None:
                actor.set_simulate_physics(False)
                actors.append(actor)
        print(f"[custom_detour] {len(actors)} x {bp.id} ready")
        return actors

    def _load_destination(self, cfg: dict[str, Any]) -> dict[str, float]:
        wp = self._road_map.get_waypoint(
            carla.Location(float(cfg["x"]), float(cfg["y"]), 0.0))
        tf = wp.transform
        return {
            "x": tf.location.x, "y": tf.location.y, "z": tf.location.z,
            "yaw": tf.rotation.yaw, "radius": float(cfg.get("radius", 5.0)),
        }

    def _activate_destination_parking(self, why: str) -> None:
        self._parking_pose = dict(self._destination)
        self._show_arrow = True
        self._parking_flow = ParkingFlow(
            parking=self._parking_pose,
            end_trigger={"type": "parking_zone"},
            event_id=self.event_id,
        )
        self._state = self.STATE_PARK_CUE
        self._search_started = None
        self._banner_msg = ""
        # No more surprises: the way to the spot goes around every roadblock.
        self._closed_xy = [xy for block in self._roadblocks for xy in block["xy"]]
        print(f"[custom_detour] parking cue at the destination ({why})")

    def _maybe_activate_parking_cue(self) -> None:
        if not self._timer_started:
            return
        dist = self._parking_nav.distance_m
        if self.duration_s - self._moving_time_s <= self.park_cue_s:
            self._activate_destination_parking("time is up")
        elif dist is not None and dist <= self.arrival_m:
            self._activate_destination_parking("arrived")

    def _force_parking_cue(self) -> None:
        self._activate_destination_parking("K pressed")

    def _parking_avoid_xy(self) -> list:
        return self._closed_xy

    def _find_exact_bp(self, patterns: List[str]) -> Optional[carla.ActorBlueprint]:
        bp_lib = self.world.get_blueprint_library()
        for pat in patterns:
            matches = bp_lib.filter(pat)
            if matches:
                return list(matches)[0]
        return None

    def _place_roadblock(self, index: int, spot: dict[str, float]) -> dict[str, Any]:
        """Truck on the lane at spot, bus beside it on the neighbour lane."""
        wp = self._road_map.get_waypoint(
            carla.Location(float(spot["x"]), float(spot["y"]), 0.0))
        sides = [w for w in (wp.get_left_lane(), wp.get_right_lane())
                 if w is not None and w.lane_type == carla.LaneType.Driving]
        # A lane in the same direction first, then the oncoming one.
        sides.sort(key=lambda w: w.lane_id * wp.lane_id < 0)
        locations = [w.transform.location for w in [wp] + sides[:1]]
        actors = []
        for vehicles, loc in zip((self._trucks, self._buses), locations):
            if index >= len(vehicles):
                continue
            actor = vehicles[index]
            actor.set_transform(carla.Transform(
                carla.Location(loc.x, loc.y, loc.z + 0.3), wp.transform.rotation))
            actor.set_simulate_physics(True)
            actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
            actor.set_light_state(carla.VehicleLightState(
                carla.VehicleLightState.Position
                | carla.VehicleLightState.RightBlinker
                | carla.VehicleLightState.LeftBlinker))
            actors.append(actor)
        print(f"[custom_detour] roadblock {index + 1}: {len(actors)} vehicles "
              f"at ({locations[0].x:.0f}, {locations[0].y:.0f})")
        return {"actors": actors, "xy": [(loc.x, loc.y) for loc in locations]}

    def _announce_roadblocks(self, sim_time_s: float) -> None:
        """Show the message and hide the line when a roadblock comes up."""
        for i, block in enumerate(self._roadblocks):
            if i in self._announced or not self._parking_nav.leads_through(
                    self.loc.x, self.loc.y, self.yaw_deg, block["xy"],
                    self.announce_m):
                continue
            self._announced.add(i)
            self._closed_xy = self._closed_xy + block["xy"]
            self._parking_nav.pause(self.loc.x, self.loc.y, self.yaw_deg)
            self._search_started = sim_time_s
            self._banner_msg = "ROAD BLOCKED AHEAD — Find another way!"
            self._banner_until = math.inf
            actors = block["actors"]
            print(f"[custom_detour] roadblock {i + 1} announced")
            self._event_log.mark(
                "roadblock", f"Roadblock {i + 1}", sim_time_s, ego=self.vehicle,
                actor=actors[0] if actors else None, is_event=bool(actors),
                note="" if actors else "no vehicle could be spawned",
            )

    def _check_search(self, sim_time_s: float) -> None:
        """Bring the navigation back once the driver has found another way."""
        searched_s = sim_time_s - self._search_started
        found = self._parking_nav.took_other_way(
            self.loc.x, self.loc.y, self.yaw_deg)
        if not found and searched_s < self.search_max_s:
            return
        self._search_started = None
        self._banner_msg = "Detour active — Route recalculated (+3 min ETA delay)"
        self._banner_until = sim_time_s + 4.0
        self._event_log.mark(
            "navigation_back",
            "Driver found another way" if found else "Navigation back without a new way",
            sim_time_s, ego=self.vehicle, is_event=False,
            note=f"{searched_s:.1f} s after the roadblock message",
        )

    def per_frame(self, sim_time_s: float, dt_s: float, keys: Any, wheel_active: bool = False) -> None:
        super().per_frame(sim_time_s, dt_s, keys, wheel_active=wheel_active)

        minimap.update_route_progress(self.loc.x, self.loc.y)

        try:
            if (self._state == self.STATE_DRIVING
                    and self._search_started is not None):
                self._check_search(sim_time_s)

            if (self._state == self.STATE_DRIVING
                    and self._search_started is None):
                self._parking_nav.update(self.loc.x, self.loc.y, self.yaw_deg,
                                         self._parking_avoid_xy())

            if not self._intro.all_shown(sim_time_s):
                return

            if (self._state == self.STATE_DRIVING
                    and self._search_started is None):
                self._announce_roadblocks(sim_time_s)

            if sim_time_s < self._banner_until and self._banner_msg:
                text_banner.draw(self.display, self._banner_msg, y_fraction=0.14)

        except Exception:
            print("[custom_detour] ERROR en per_frame:")
            traceback.print_exc()

    def teardown(self) -> dict[str, Any]:
        for actor in self._blockers:
            if actor is not None and actor.is_alive:
                try:
                    actor.destroy()
                except Exception:
                    pass
        return super().teardown()