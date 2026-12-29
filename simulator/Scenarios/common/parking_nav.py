"""
parking_nav.py — navigation to the parking spot (once the time is up; in
CUSTOM_DETOUR during the whole drive).

Draws the way from the car to the parking spot as the blue line on the minimap
(with its TURN LEFT / TURN RIGHT hints and the green P marker) and gives the
distance left. Plans again when the driver leaves the line.

Plans on the CARLA map directly: the CARLA `agents` package is not installed
on the study computer. RoadGraph is built once at start-up; plan_to() searches
backwards from the spot, so re-planning from any position is instant.
"""

import heapq
import math
import time

import numpy as np

from .overlays import minimap

STEP_M = 4.0               # spacing of the graph nodes
LANE_CHANGE_NODES = 3      # a lane change moves this many nodes forward
LANE_CHANGE_PENALTY_M = 10.0
AVOID_RADIUS_M = 8.0       # nodes this close to a roadblock are not used
OFF_ROUTE_M = 12.0         # this far from the line = took another road
REPLAN_COOLDOWN_S = 2.0
UPDATE_PERIOD_S = 0.2
OLD_WAY_M = 200.0          # this much of the old way counts as "still on it"
NEAR_SPOT_M = 12.0         # closer than this: straight line to the spot


class RoadGraph:
    """Driving lanes as nodes every STEP_M, linked in the travel direction."""

    def __init__(self, carla_map):
        lanes = {}
        for wp in carla_map.generate_waypoints(STEP_M):
            lanes.setdefault((wp.road_id, wp.section_id, wp.lane_id), []).append(wp)
        xy, yaw, self._lane_nodes = [], [], {}
        for key, wps in lanes.items():
            # Lanes with a positive id run against the road's s axis.
            wps.sort(key=lambda w: w.s, reverse=key[2] > 0)
            self._lane_nodes[key] = range(len(xy), len(xy) + len(wps))
            for wp in wps:
                tf = wp.transform
                xy.append((tf.location.x, tf.location.y))
                yaw.append(math.radians(tf.rotation.yaw))
        self.xy = np.array(xy)
        self.heading = np.column_stack((np.cos(yaw), np.sin(yaw)))

        self._into = [[] for _ in xy]    # node -> [(previous node, metres)]
        for key, nodes in self._lane_nodes.items():
            for a, b in zip(nodes, nodes[1:]):
                self._link(a, b)
            for nxt in lanes[key][-1].next(STEP_M + 1.0):
                nkey = (nxt.road_id, nxt.section_id, nxt.lane_id)
                if nkey != key and nkey in self._lane_nodes:
                    self._link(nodes[-1], self._lane_nodes[nkey][0])
            if lanes[key][0].is_junction:
                continue
            for side in (key[2] - 1, key[2] + 1):
                other = self._lane_nodes.get((key[0], key[1], side))
                if other is None or side * key[2] <= 0:
                    continue
                for i, a in enumerate(nodes):
                    if i + LANE_CHANGE_NODES < len(other):
                        self._link(a, other[i + LANE_CHANGE_NODES],
                                   LANE_CHANGE_PENALTY_M)

    def _link(self, a, b, extra=0.0):
        d = math.dist(self.xy[a], self.xy[b])
        self._into[b].append((a, d + extra))

    def nearest(self, x, y, yaw_deg):
        """Closest node whose lane runs the way yaw_deg points."""
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        r = math.radians(yaw_deg)
        along = self.heading @ (math.cos(r), math.sin(r))
        return int(np.argmin(d + 15.0 * (1.0 - along)))

    def plan_to(self, goal, avoid_xy=()):
        """{node: next node towards goal} for every node that can reach it."""
        blocked = np.zeros(len(self.xy), bool)
        for x, y in avoid_xy:
            blocked |= np.hypot(self.xy[:, 0] - x,
                                self.xy[:, 1] - y) < AVOID_RADIUS_M
        cost, towards, heap = {goal: 0.0}, {goal: None}, [(0.0, goal)]
        while heap:
            c, node = heapq.heappop(heap)
            if c > cost[node]:
                continue
            for prev, d in self._into[node]:
                if blocked[prev]:
                    continue
                if c + d < cost.get(prev, math.inf):
                    cost[prev] = c + d
                    towards[prev] = node
                    heapq.heappush(heap, (c + d, prev))
        return towards


class ParkingNav:
    """Shows the way to one parking pose. Call update() every frame."""

    def __init__(self, graph, pose):
        self.graph = graph
        self.spot = (float(pose["x"]), float(pose["y"]))
        self.goal = graph.nearest(*self.spot, pose["yaw"])
        self.distance_m = None        # driving distance left, None = unknown
        self._avoid = None
        self._planned = False
        self._last_update = self._last_plan = -math.inf
        minimap.set_parking_marker(*self.spot)

    def update(self, x, y, yaw_deg, avoid_xy=()):
        now = time.monotonic()
        if now - self._last_update < UPDATE_PERIOD_S:
            return
        self._last_update = now

        if self._avoid is None or len(avoid_xy) != len(self._avoid):
            self._avoid = list(avoid_xy)
            self._towards = self.graph.plan_to(self.goal, self._avoid)
            self._planned = False

        straight = math.dist((x, y), self.spot)
        if straight <= NEAR_SPOT_M:
            minimap.set_route([(x, y), self.spot])
            self._planned = False     # plan again if the driver leaves
            self._last_plan = -math.inf
            self.distance_m = straight
            return

        minimap.update_route_progress(x, y)
        progress = minimap.route_progress(x, y) if self._planned else None
        if ((progress is None or progress[0] > OFF_ROUTE_M)
                and now - self._last_plan >= REPLAN_COOLDOWN_S):
            self._last_plan = now
            self._plan(x, y, yaw_deg)
            progress = minimap.route_progress(x, y)
        if progress is not None:
            self.distance_m = max(straight, progress[1])

    def _plan(self, x, y, yaw_deg):
        node = self.graph.nearest(x, y, yaw_deg)
        towards = self._towards
        if node not in towards:
            # The road ahead is closed: turn round if the other side is open.
            back = self.graph.nearest(x, y, yaw_deg + 180.0)
            if (back in towards
                    and math.dist((x, y), self.graph.xy[back]) <= OFF_ROUTE_M):
                node = back
        if node not in towards and self._avoid:
            # Every way is behind a roadblock: show the way ignoring them.
            towards = self.graph.plan_to(self.goal)
        if node not in towards:
            print("[parking_nav] no way to the parking spot from here")
            minimap.clear_route()
            self._planned, self.distance_m = False, None
            return
        pts = [(x, y)]
        node = towards[node]          # the nearest node may be behind the car
        while node is not None:
            pts.append(tuple(self.graph.xy[node]))
            node = towards[node]
        pts.append(self.spot)
        minimap.set_route(pts)
        self._planned = True
        print(f"[parking_nav] route to the parking spot: "
              f"{minimap.remaining_route_m(x, y):.0f} m")

    def pause(self, x, y, yaw_deg):
        """Take the line off the map: the driver has to find a way alone.
        update() shows it again."""
        node = self.graph.nearest(x, y, yaw_deg)
        self._old_way, gone = [], 0.0
        while node is not None and gone < OLD_WAY_M:
            self._old_way.append(node)
            nxt = self._towards.get(node)
            if nxt is not None:
                gone += math.dist(self.graph.xy[node], self.graph.xy[nxt])
            node = nxt
        minimap.clear_route()
        self._planned, self.distance_m = False, None
        self._last_update = self._last_plan = -math.inf

    def took_other_way(self, x, y, yaw_deg):
        """After pause(): True once the driver has turned off the old way, or
        has turned round on it."""
        old = self.graph.xy[self._old_way]
        d = np.hypot(old[:, 0] - x, old[:, 1] - y)
        i = int(np.argmin(d))
        if d[i] > OFF_ROUTE_M:
            return True
        r = math.radians(yaw_deg)
        along = self.graph.heading[self._old_way[i]] @ (math.cos(r), math.sin(r))
        return bool(along < -0.8)

    def leads_through(self, x, y, yaw_deg, points_xy, within_m):
        """True if the way passes points_xy in the next within_m metres."""
        if not self._planned:
            return False
        node = self.graph.nearest(x, y, yaw_deg)
        if node not in self._towards:
            return False
        gone = 0.0
        while gone <= within_m:
            here = self.graph.xy[node]
            if any(math.dist(here, p) < AVOID_RADIUS_M / 2 for p in points_xy):
                return True
            nxt = self._towards[node]
            if nxt is None:
                return False
            gone += math.dist(here, self.graph.xy[nxt])
            node = nxt
        return False

    def close(self):
        minimap.clear_route()
        minimap.clear_parking_marker()
