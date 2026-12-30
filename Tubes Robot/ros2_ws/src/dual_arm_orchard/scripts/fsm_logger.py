#!/usr/bin/env python3
"""
Node Master FSM, Global Capacitated Route Executor, 20 Hz Solenoid Flow Integrator,
& Telemetry/Matplotlib Logger for Dual-Arm Orchard Robot.
"""

import csv
import json
import math
import os
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from orchard_core import (
    OrchardGrid,
    build_stops_from_cfg,
    compute_tree_water_requirement,
    optimize_capacitated_route,
)


def quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class FSMLogger(Node):
    def __init__(self):
        super().__init__("fsm_logger")

        pkg_share = get_package_share_directory("dual_arm_orchard")
        default_map = os.path.join(pkg_share, "config", "orchard_map.yaml")
        default_results = os.path.join(pkg_share, "results")

        self.declare_parameter("map_file", default_map)
        self.declare_parameter("results_dir", default_results)
        self.declare_parameter("auto_exit", False)
        self.declare_parameter("continuous", False)
        self.declare_parameter("evaporation_rate_pct_per_s", 0.0)

        map_file = self.get_parameter("map_file").get_parameter_value().string_value
        self.results_dir = self.get_parameter("results_dir").get_parameter_value().string_value
        self.auto_exit = self.get_parameter("auto_exit").get_parameter_value().bool_value
        self.continuous_mode = self.get_parameter("continuous").get_parameter_value().bool_value
        self.evaporation_rate = max(
            0.0, self.get_parameter("evaporation_rate_pct_per_s").get_parameter_value().double_value
        )
        os.makedirs(self.results_dir, exist_ok=True)

        with open(map_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        robot_cfg = self.cfg["robot"]
        self.tank_capacity_l = float(robot_cfg["tank_capacity_l"])
        self.tank_l = float(robot_cfg["initial_tank_l"])
        self.q_nom_lps = float(robot_cfg["flow_rate_per_arm_lps"])
        self.valve_ramp_s = float(robot_cfg["valve_ramp_s"])
        self.valve_lag_s = float(robot_cfg["valve_shutoff_lag_s"])
        self.scale_100m = float(self.cfg["arena"]["orchard_100m_scale_factor"])

        self.start_xy = (
            float(robot_cfg["start_pose"]["x"]),
            float(robot_cfg["start_pose"]["y"]),
        )
        self.refill_xy = (
            float(self.cfg["refill_station"]["x"]),
            float(self.cfg["refill_station"]["y"]),
        )

        self.scenario_name = str(self.cfg["arena"].get("scenario_name", "3row"))
        self.corridors_y = [float(y) for y in self.cfg["arena"]["corridors_y"]]
        self.headlands_x = [float(x) for x in self.cfg["arena"]["headlands_x"]]
        self.east_x = max(self.headlands_x)
        self.west_x = min(self.headlands_x)

        # Build stops with physical VRI dose calculations & run Global Capacitated Optimizer
        self.grid = OrchardGrid(self.cfg)
        self.stops = build_stops_from_cfg(self.cfg)
        self.active_trees_total = sum(len(s["trees"]) for s in self.stops)
        self.skipped_trees = [
            t for t in self.cfg["trees"]
            if compute_tree_water_requirement(t)["dose_l"] <= 0.05
        ]
        self.skipped_ids = {t["id"] for t in self.skipped_trees}

        self.route_plan = optimize_capacitated_route(
            self.grid,
            self.start_xy,
            self.refill_xy,
            self.stops,
            self.tank_capacity_l,
            self.tank_l,
            east_x=self.east_x,
        )
        self.schedule = self.route_plan["schedule"]
        self.sched_idx = 0

        # Capture initial planned explored cells & paths for visualization on fig_1
        self.initial_explored_cells = set()
        self.initial_planned_paths = []
        _p_prev = self.start_xy
        for _it in self.schedule:
            _leg = self.grid.plan_astar(_p_prev, (_it["x"], _it["y"]), smooth=True)
            for _ex, _ey in _leg.get("explored_cells", []):
                self.initial_explored_cells.add((round(_ex, 2), round(_ey, 2)))
            self.initial_planned_paths.append([_p_prev] + list(_leg.get("waypoints", [])))
            _p_prev = (_it["x"], _it["y"])

        # Runtime state
        self.state = "WAIT_READY"
        self.odom_ready = False
        self.odom_trail = []
        self.last_trail_xy = None
        self.current_xy = self.start_xy
        self.start_sim_t = None
        self.settle_start_t = None
        self.stop_start_t = None
        self.leg_start_t = None
        self.leg_counter = 0
        self.pending_nav_leg = None
        self.current_arm_results = []
        self.active_valves = []
        self.last_flow_t = None
        self.refill_end_t = None
        self.mission_done = False
        self.exit_requested = False
        self._exit_at_wall_t = None

        # Logs
        self.tree_logs = []
        self.nav_logs = []
        self.tank_timeline = []
        self.replan_events = []
        self.replan_nodes_total = 0
        self.replan_dijkstra_nodes_total = 0
        self.failed_stops = []
        self.permanently_failed_stops = []
        self.deferred_stops_history = []
        self.retry_counts = {}
        self.max_stop_retries = 3
        self.retry_wait_until = None
        self.low_tank_refill_ratio = 0.25
        self.active_dyn_obstacles = []
        self.watered_trees_viz = []
        self._last_viz_sig = None

        # Live soil moisture state (supports /set_tree_moisture & optional gradual evaporation)
        self.live_trees = {}
        self.stop_idx_by_coord = {}
        for idx, s in enumerate(self.stops):
            key = (round(float(s["x"]), 3), round(float(s["y"]), 3))
            self.stop_idx_by_coord[key] = idx
        for idx, raw_t in enumerate(self.cfg["trees"]):
            t_copy = dict(raw_t)
            t_copy.update(compute_tree_water_requirement(t_copy))
            t_copy["needs_water"] = (t_copy["dose_l"] > 0.05)
            t_copy["evap_factor"] = 0.85 + 0.30 * ((idx * 37) % 10) / 9.0
            self.live_trees[t_copy["id"]] = t_copy
        self._last_evap_t = None
        self._cancel_pending_stop_id = None

        # Publishers & Subscribers
        self.goal_pub = self.create_publisher(PoseStamped, "/nav_goal", 10)
        self.cancel_pub = self.create_publisher(String, "/nav_cancel", 10)
        self.arm_cmd_pub = self.create_publisher(String, "/arm_command", 10)
        marker_qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world_marker_pub = self.create_publisher(MarkerArray, "/orchard_markers", marker_qos)
        self.hud_marker_pub = self.create_publisher(MarkerArray, "/hud_markers", 10)
        self.viz_state_pub = self.create_publisher(String, "/mission_viz_state", marker_qos)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        self.create_subscription(String, "/arm_status", self._arm_status_cb, 10)
        self.create_subscription(String, "/dynamic_obstacles", self._dyn_obs_cb, marker_qos)
        self.create_subscription(String, "/set_tree_moisture", self._set_moisture_cb, 10)

        self._publish_orchard_markers()
        self.fsm_timer = self.create_timer(0.05, self._fsm_tick)  # 20 Hz for closed-loop VRI flow integration
        self.hud_timer = self.create_timer(0.25, self._publish_hud)

        self.get_logger().info(
            f"[{self.scenario_name}] Global Capacitated A* Plan: {self.route_plan['global_optimal_astar_m']:.2f} m "
            f"(vs Local={self.route_plan['local_fixed_astar_m']:.2f} m, "
            f"Naive={self.route_plan['naive_fixed_sweep_m']:.2f} m | "
            f"active={self.active_trees_total}, skipped={len(self.skipped_trees)}) | "
            f"Seq={[s['goal_id'] for s in self.schedule]}"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _queue_auto_refill(self, reason: str):
        pct = (self.tank_l / max(self.tank_capacity_l, 1e-6)) * 100.0
        self.schedule.append({
            "type": "REFILL",
            "goal_id": "REFILL_STATION",
            "x": self.refill_xy[0],
            "y": self.refill_xy[1],
            "yaw": math.pi / 2.0,
        })
        self.get_logger().warn(
            f"[AUTO REFILL - {reason}] Tank low ({self.tank_l:.1f}/{self.tank_capacity_l:.0f} L, {pct:.0f}% <= "
            f"{self.low_tank_refill_ratio * 100:.0f}%); heading to REFILL_STATION proactively."
        )

    def _dyn_obs_cb(self, msg: String):
        try:
            self.active_dyn_obstacles = json.loads(msg.data)
        except Exception:
            pass

    def _stop_coord_key(self, t: dict):
        return (round(float(t["stop_x"]), 3), round(float(t["stop_y"]), 3))

    def _ensure_stop_for_coord(self, key):
        if key in self.stop_idx_by_coord:
            return self.stop_idx_by_coord[key]
        sample = next(t for t in self.live_trees.values() if self._stop_coord_key(t) == key)
        idx = len(self.stops)
        stop_entry = {
            "stop_id": f"STOP_{idx + 1}",
            "x": key[0],
            "y": key[1],
            "yaw": 0.0,
            "corridor": int(sample["corridor"]),
            "trees": [],
            "required_l": 0.0,
        }
        self.stops.append(stop_entry)
        self.stop_idx_by_coord[key] = idx
        return idx

    def _refresh_stop_trees(self, stop_idx: int):
        stop = self.stops[stop_idx]
        key = (round(float(stop["x"]), 3), round(float(stop["y"]), 3))
        dry_trees = []
        total_l = 0.0
        for t in self.live_trees.values():
            if self._stop_coord_key(t) == key and float(t.get("dose_l", 0.0)) > 0.05:
                dry_trees.append(dict(t))
                total_l += float(t["dose_l"])
        stop["trees"] = dry_trees
        stop["required_l"] = round(total_l, 3)
        return stop

    def _apply_tree_moisture(self, tid: str, new_moisture_pct: float, source: str = "MANUAL"):
        if tid not in self.live_trees:
            self.get_logger().warn(f"[MOISTURE] Unknown tree ID '{tid}'.")
            return
        t = self.live_trees[tid]
        clamped = max(20.0, min(50.0, float(new_moisture_pct))) if source == "MANUAL" else max(28.5, min(45.0, float(new_moisture_pct)))
        t["soil_moisture_pct"] = round(clamped, 2)
        t.update(compute_tree_water_requirement(t))
        needs_water = (t["dose_l"] > 0.05)
        t["needs_water"] = needs_water

        key = self._stop_coord_key(t)
        stop_idx = self._ensure_stop_for_coord(key)
        stop = self._refresh_stop_trees(stop_idx)
        stop_id = stop["stop_id"]

        if needs_water:
            if t["dose_l"] > self.tank_capacity_l:
                self.get_logger().warn(
                    f"[MOISTURE] {tid} dose {t['dose_l']:.1f} L exceeds tank capacity {self.tank_capacity_l:.1f} L; ignoring."
                )
                return
            # Remove green watered marker so tree visually reverts to needing water
            self.watered_trees_viz = [w for w in self.watered_trees_viz if w["id"] != tid]
            self.skipped_ids.discard(tid)
            self.permanently_failed_stops = [s for s in self.permanently_failed_stops if s != stop_id]
            self.retry_counts.pop(stop_id, None)

            # Queue stop if not already pending in remaining schedule
            already_queued = any(
                it.get("type") == "STOP" and it.get("stop_idx") == stop_idx
                for it in self.schedule[self.sched_idx:]
            )
            if not already_queued:
                self.schedule.append({
                    "type": "STOP",
                    "stop_idx": stop_idx,
                    "goal_id": stop_id,
                    "x": stop["x"],
                    "y": stop["y"],
                    "yaw": stop["yaw"],
                })
            self.active_trees_total = sum(
                1 for x in self.live_trees.values() if x["needs_water"]
            ) + len(self.watered_trees_viz)
            self.get_logger().info(
                f"[{source} MOISTURE] {tid} -> {t['soil_moisture_pct']:.1f}% "
                f"(needs {t['dose_l']:.2f} L at {stop_id})."
            )
            if self.state == "STANDBY" and not self.mission_done:
                self.stop_start_t = None
                self.state = "DISPATCH_NEXT"
        else:
            self.skipped_ids.add(tid)
            # If actively spraying this exact tree, shut its valve immediately
            if self.state == "SPRAY_VIRTUAL":
                for v in self.active_valves:
                    if v["tree"]["id"] == tid and v["valve_open"]:
                        v["valve_open"] = False
                        v["tail_rem_s"] = 0.0
                        self.get_logger().warn(f"[{source} MOISTURE] {tid} now moist; closing valve early.")

            # If stop has no remaining dry trees, cancel mid-way or drop from future queue
            if not stop["trees"]:
                cur_item = self.schedule[self.sched_idx] if self.sched_idx < len(self.schedule) else None
                if (
                    self.state == "NAV_TO_TREE"
                    and cur_item is not None
                    and cur_item.get("type") == "STOP"
                    and cur_item.get("stop_idx") == stop_idx
                ):
                    self._cancel_pending_stop_id = stop_id
                    self.cancel_pub.publish(String(data=f"{tid} moisture={t['soil_moisture_pct']:.1f}%"))
                    if self.pending_nav_leg is not None:
                        self.pending_nav_leg["travel_time_s"] = round(self._now_s() - self.leg_start_t, 3)
                        self.pending_nav_leg["status"] = "CANCELLED"
                        self.nav_logs.append(self.pending_nav_leg)
                        self.pending_nav_leg = None
                    self.stop_start_t = None
                    self.sched_idx += 1
                    self.state = "DISPATCH_NEXT"
                    self.get_logger().warn(
                        f"[{source} MOISTURE] {tid} -> {t['soil_moisture_pct']:.1f}% (no water needed); "
                        f"cancelling {stop_id} mid-way."
                    )
                else:
                    # Drop future occurrences of this stop cleanly
                    before = self.schedule[:self.sched_idx + 1]
                    after = [
                        it for it in self.schedule[self.sched_idx + 1:]
                        if not (it.get("type") == "STOP" and it.get("stop_idx") == stop_idx)
                    ]
                    if len(after) < len(self.schedule[self.sched_idx + 1:]):
                        self.schedule = before + after
                        self.get_logger().info(
                            f"[{source} MOISTURE] {tid} -> {t['soil_moisture_pct']:.1f}%; removed future {stop_id}."
                        )
            else:
                self.get_logger().info(
                    f"[{source} MOISTURE] {tid} -> {t['soil_moisture_pct']:.1f}% (skipped; {stop_id} still has {len(stop['trees'])} dry tree(s))."
                )
        self._publish_viz_state(force=True)

    def _set_moisture_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"[MOISTURE] Invalid JSON: {exc}")
            return

        if data.get("action") == "STOP_MISSION":
            self.continuous_mode = False
            self.evaporation_rate = 0.0
            if not self.mission_done:
                self._finalize_mission()
            return

        if "evaporation_rate" in data:
            self.evaporation_rate = max(0.0, float(data["evaporation_rate"]))
            self._last_evap_t = self._now_s()
            self.get_logger().info(f"[EVAP] Evaporation rate set to {self.evaporation_rate:.3f} %/s.")

        if "trees" in data and isinstance(data["trees"], list):
            for entry in data["trees"]:
                if "id" in entry and "moisture_pct" in entry:
                    self._apply_tree_moisture(str(entry["id"]), float(entry["moisture_pct"]), source="MANUAL")
        elif "id" in data and "moisture_pct" in data:
            self._apply_tree_moisture(str(data["id"]), float(data["moisture_pct"]), source="MANUAL")

    def _tick_evaporation(self, now: float):
        if self.evaporation_rate <= 0.0 or self.start_sim_t is None or self.mission_done:
            return
        if self._last_evap_t is None:
            self._last_evap_t = now
            return
        dt = now - self._last_evap_t
        if dt < 1.0:
            return
        self._last_evap_t = now

        # Do not evaporate trees actively being sprayed right now
        active_spraying_ids = set()
        if self.state in ("ARM_DEPLOY", "SPRAY_VIRTUAL") and self.sched_idx < len(self.schedule):
            cur = self.schedule[self.sched_idx]
            if cur.get("type") == "STOP":
                active_spraying_ids = {t["id"] for t in self.stops[cur["stop_idx"]]["trees"]}

        for tid, t in list(self.live_trees.items()):
            if tid in active_spraying_ids:
                continue
            old_m = float(t["soil_moisture_pct"])
            new_m = max(28.5, old_m - self.evaporation_rate * float(t.get("evap_factor", 1.0)) * dt)
            t["soil_moisture_pct"] = round(new_m, 3)
            if not t.get("needs_water", False):
                # Trigger re-watering only once moisture drops >= 0.5% below target to avoid micro-trips
                if new_m <= float(t["target_moisture_pct"]) - 0.5:
                    self._apply_tree_moisture(tid, new_m, source="EVAP")
            else:
                t.update(compute_tree_water_requirement(t))
                stop_idx = self.stop_idx_by_coord.get(self._stop_coord_key(t))
                if stop_idx is not None:
                    self._refresh_stop_trees(stop_idx)

    def _odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.current_xy = (x, y)
        self.odom_ready = True
        if self.last_trail_xy is None or math.hypot(x - self.last_trail_xy[0], y - self.last_trail_xy[1]) > 0.08:
            self.odom_trail.append((x, y))
            self.last_trail_xy = (x, y)

    def _send_nav_goal(self, goal_id: str, x: float, y: float, yaw: float, leg_type: str):
        self.leg_counter += 1
        self.leg_start_t = self._now_s()
        sx, sy = self.current_xy
        self.pending_nav_leg = {
            "leg_id": self.leg_counter,
            "leg_type": leg_type,
            "goal_id": goal_id,
            "start_x": round(sx, 3),
            "start_y": round(sy, 3),
            "goal_x": round(x, 3),
            "goal_y": round(y, 3),
            "astar_dist_m": 0.0,
            "actual_leg_dist_m": 0.0,
            "raw_astar_dist_m": 0.0,
            "compute_time_ms": 0.0,
            "nodes_expanded": 0,
            "replanned": False,
            "replan_compute_ms": 0.0,
            "status": "MOVING",
        }
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = goal_id
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        self.goal_pub.publish(ps)

    def _nav_status_cb(self, msg: String):
        data = json.loads(msg.data)
        st = data.get("status", "")
        if st == "MOVING" and self.pending_nav_leg is not None:
            self.pending_nav_leg["astar_dist_m"] = data.get("path_length_m", 0.0)
            self.pending_nav_leg["raw_astar_dist_m"] = data.get("raw_path_length_m", 0.0)
            self.pending_nav_leg["compute_time_ms"] = data.get("compute_time_ms", 0.0)
            self.pending_nav_leg["nodes_expanded"] = data.get("nodes_expanded", 0)
            self.pending_nav_leg["replanned"] = False
        elif st == "REPLANNED":
            replan_nodes = int(data.get("nodes_expanded", 0))
            replan_dij_nodes = int(data.get("dijkstra_nodes_expanded", 0))
            self.replan_nodes_total += replan_nodes
            self.replan_dijkstra_nodes_total += replan_dij_nodes
            self.replan_events.append({
                "goal_id": data.get("goal_id", ""),
                "compute_time_ms": data.get("compute_time_ms", 0.0),
                "new_length_m": data.get("path_length_m", 0.0),
                "nodes_expanded": replan_nodes,
                "dijkstra_nodes_expanded": replan_dij_nodes,
                "trigger_xy": data.get("trigger_xy", [self.current_xy[0], self.current_xy[1]]),
                "old_path": data.get("old_path", []),
                "new_path": data.get("new_path", []),
            })
            if self.pending_nav_leg is not None:
                self.pending_nav_leg["replanned"] = True
                self.pending_nav_leg["replan_compute_ms"] = (
                    self.pending_nav_leg.get("replan_compute_ms", 0.0) + data.get("compute_time_ms", 0.0)
                )
            self.get_logger().warn(
                f"Recorded live A* replan #{len(self.replan_events)} toward {data.get('goal_id')} "
                f"(compute={data.get('compute_time_ms', 0.0):.2f} ms, detour={data.get('path_length_m', 0.0):.2f} m)"
            )
        elif st == "ARRIVED":
            if self.pending_nav_leg is not None:
                travel_s = self._now_s() - self.leg_start_t
                self.pending_nav_leg["travel_time_s"] = round(travel_s, 3)
                self.pending_nav_leg["actual_leg_dist_m"] = round(
                    float(data.get("actual_leg_dist_m", self.pending_nav_leg.get("astar_dist_m", 0.0))), 3
                )
                self.pending_nav_leg["status"] = "ARRIVED"
                self.nav_logs.append(self.pending_nav_leg)
                self.pending_nav_leg = None

            if self.state == "NAV_TO_REFILL":
                self.state = "REFILLING"
                self.refill_end_t = self._now_s() + 1.5
                self.get_logger().info("Arrived at Refill Silo. Refilling 60 L tank...")
            elif self.state == "NAV_TO_TREE":
                self.state = "ARM_DEPLOY"
                item = self.schedule[self.sched_idx]
                stop = self.stops[item["stop_idx"]]
                tree_ids = [t["id"] for t in stop["trees"]]
                self.get_logger().info(
                    f"Arrived at {stop['stop_id']} ({tree_ids}, req={stop['required_l']:.2f} L). "
                    f"Deploying Dual-Arm IK..."
                )
                cmd = String()
                cmd.data = json.dumps({"cmd": "DEPLOY_SPRAY", "tree_ids": tree_ids})
                self.arm_cmd_pub.publish(cmd)
        elif st == "CANCELLED":
            gid = data.get("goal_id", "")
            if self._cancel_pending_stop_id == gid:
                self._cancel_pending_stop_id = None
            return
        elif st == "FAILED":
            gid = data.get("goal_id", "unknown")
            if self.state in ("NAV_TO_TREE", "NAV_TO_REFILL") and self.sched_idx < len(self.schedule):
                item = dict(self.schedule[self.sched_idx])
                gid = item.get("goal_id", gid)
                cnt = self.retry_counts.get(gid, 0) + 1
                self.retry_counts[gid] = cnt
                if cnt <= self.max_stop_retries:
                    item["retry_attempt"] = cnt
                    self.schedule.append(item)
                    self.deferred_stops_history.append({"goal_id": gid, "attempt": cnt})
                    remaining_ahead = (len(self.schedule) - 1) - (self.sched_idx + 1)
                    if remaining_ahead == 0:
                        self.retry_wait_until = self._now_s() + 2.0
                    self.get_logger().warn(
                        f"[DEFER & RETRY] {gid} blocked (attempt {cnt}/{self.max_stop_retries}); "
                        f"deferred to end of queue ({remaining_ahead} stop(s) ahead)."
                    )
                    if self.pending_nav_leg is not None:
                        self.pending_nav_leg["travel_time_s"] = round(self._now_s() - self.leg_start_t, 3)
                        self.pending_nav_leg["status"] = "DEFERRED"
                        self.nav_logs.append(self.pending_nav_leg)
                        self.pending_nav_leg = None
                else:
                    self.get_logger().error(
                        f"[BLOCKED PERMANENTLY] {gid} still unreachable after {self.max_stop_retries} retries; "
                        f"skipping permanently."
                    )
                    self.failed_stops.append(gid)
                    self.permanently_failed_stops.append(gid)
                    if self.pending_nav_leg is not None:
                        self.pending_nav_leg["travel_time_s"] = round(self._now_s() - self.leg_start_t, 3)
                        self.pending_nav_leg["status"] = "FAILED"
                        self.nav_logs.append(self.pending_nav_leg)
                        self.pending_nav_leg = None
                self.stop_start_t = None
                self.sched_idx += 1
                self.state = "DISPATCH_NEXT"
            else:
                self.get_logger().error(f"Navigation failed for {gid}; skipping stop and continuing mission.")
                self.failed_stops.append(gid)
                self.permanently_failed_stops.append(gid)
                if self.pending_nav_leg is not None:
                    self.pending_nav_leg["travel_time_s"] = round(self._now_s() - self.leg_start_t, 3)
                    self.pending_nav_leg["status"] = "FAILED"
                    self.nav_logs.append(self.pending_nav_leg)
                    self.pending_nav_leg = None

    def _arm_status_cb(self, msg: String):
        data = json.loads(msg.data)
        st = data.get("status", "")
        if st == "SPRAYING" and self.state == "ARM_DEPLOY":
            self.current_arm_results = data.get("results", [])
            item = self.schedule[self.sched_idx]
            stop = self.stops[item["stop_idx"]]

            # Initialize independent closed-loop solenoid flow integrators per tree/arm
            self.active_valves = []
            for t in stop["trees"]:
                self.active_valves.append({
                    "tree": t,
                    "target_l": float(t["dose_l"]),
                    "accum_l": 0.0,
                    "elapsed_s": 0.0,
                    "valve_open": True,
                    "tail_rem_s": 0.0,
                })
            self.last_flow_t = self._now_s()
            self.state = "SPRAY_VIRTUAL"
            self.get_logger().info(
                f"Closed-loop VRI spraying {stop['stop_id']} ({stop['required_l']:.2f} L total)..."
            )
        elif st == "STOWED" and self.state == "STOW_ARMS":
            self.sched_idx += 1
            self.state = "DISPATCH_NEXT"

    def _fsm_tick(self):
        if self.mission_done:
            if self.auto_exit and self._exit_at_wall_t is not None and time.monotonic() >= self._exit_at_wall_t:
                self.exit_requested = True
            return

        now = self._now_s()
        if self.state == "WAIT_READY":
            ready = (
                self.odom_ready
                and now > 0.0
                and self.goal_pub.get_subscription_count() > 0
                and self.arm_cmd_pub.get_subscription_count() > 0
            )
            if ready:
                if self.settle_start_t is None:
                    self.settle_start_t = now
                elif now - self.settle_start_t >= 1.5:
                    self.start_sim_t = now
                    self._last_evap_t = now
                    self.tank_timeline.append((0.0, self.tank_l, "START"))
                    self.state = "DISPATCH_NEXT"
            return

        # Optional gradual soil evaporation (off by default: evaporation_rate_pct_per_s == 0.0)
        self._tick_evaporation(now)

        if self.state == "STANDBY":
            if self.sched_idx < len(self.schedule):
                self.state = "DISPATCH_NEXT"
            elif (
                self.continuous_mode
                and self.tank_l <= self.low_tank_refill_ratio * self.tank_capacity_l
                and "REFILL_STATION" not in self.permanently_failed_stops
            ):
                self._queue_auto_refill("STANDBY")
                self.state = "DISPATCH_NEXT"
            return

        if self.state == "DISPATCH_NEXT":
            if self.retry_wait_until is not None:
                if now < self.retry_wait_until:
                    return
                self.retry_wait_until = None

            if self.sched_idx >= len(self.schedule):
                if self.continuous_mode:
                    if (
                        self.tank_l <= self.low_tank_refill_ratio * self.tank_capacity_l
                        and "REFILL_STATION" not in self.permanently_failed_stops
                    ):
                        self._queue_auto_refill("LOW_TANK")
                    else:
                        self.state = "STANDBY"
                        self.get_logger().info(
                            "[CONTINUOUS] All dry trees watered; standing by for moisture drops (/set_tree_moisture or evaporation)."
                        )
                        return
                else:
                    self._finalize_mission()
                    return

            item = self.schedule[self.sched_idx]
            if item["type"] == "REFILL" and "REFILL_STATION" in self.permanently_failed_stops:
                self.sched_idx += 1
                return
            if item["type"] == "STOP":
                stop = self.stops[item["stop_idx"]]
                if (
                    self.tank_l < stop["required_l"] + 0.35
                    and "REFILL_STATION" not in self.permanently_failed_stops
                ):
                    self.get_logger().warn(
                        f"Tank safety check: {self.tank_l:.2f} L < {stop['required_l'] + 0.35:.2f} L needed for "
                        f"{stop['stop_id']}; inserting runtime REFILL trip."
                    )
                    self.schedule.insert(self.sched_idx, {
                        "type": "REFILL",
                        "goal_id": "REFILL_STATION",
                        "x": self.refill_xy[0],
                        "y": self.refill_xy[1],
                        "yaw": math.pi / 2.0,
                    })
                    item = self.schedule[self.sched_idx]

            if self.stop_start_t is None:
                self.stop_start_t = now

            if item["type"] == "REFILL":
                self.state = "NAV_TO_REFILL"
                self._send_nav_goal(
                    "REFILL_STATION",
                    item["x"],
                    item["y"],
                    item["yaw"],
                    "REFILL",
                )
            else:
                self.state = "NAV_TO_TREE"
                self._send_nav_goal(
                    item["goal_id"],
                    item["x"],
                    item["y"],
                    item["yaw"],
                    "TREE_VISIT",
                )
            return

        if self.state == "REFILLING":
            if now >= self.refill_end_t:
                self.tank_l = self.tank_capacity_l
                elapsed = now - self.start_sim_t
                self.tank_timeline.append((round(elapsed, 2), self.tank_l, "REFILL"))
                self._publish_viz_state(force=True)
                self.get_logger().info(f"Tank refilled to {self.tank_l:.1f} L.")
                self.stop_start_t = None
                self.sched_idx += 1
                self.state = "DISPATCH_NEXT"
            return

        if self.state == "SPRAY_VIRTUAL":
            dt = max(0.0, min(0.15, now - self.last_flow_t))
            if dt <= 0.0:
                return
            self.last_flow_t = now

            any_active = False
            for v in self.active_valves:
                if v["valve_open"]:
                    any_active = True
                    v["elapsed_s"] += dt
                    ramp = min(1.0, v["elapsed_s"] / max(self.valve_ramp_s, 1e-3))
                    q = self.q_nom_lps * ramp
                    v["accum_l"] += q * dt
                    # Predict shutoff tail volume so valve closes just before overshooting
                    tail_est = 0.5 * q * self.valve_lag_s
                    if v["accum_l"] + tail_est >= v["target_l"]:
                        v["valve_open"] = False
                        v["tail_rem_s"] = self.valve_lag_s
                elif v["tail_rem_s"] > 0.0:
                    any_active = True
                    tail_dt = min(dt, v["tail_rem_s"])
                    frac = v["tail_rem_s"] / max(self.valve_lag_s, 1e-3)
                    q_tail = self.q_nom_lps * 0.5 * frac
                    v["accum_l"] += q_tail * tail_dt
                    v["tail_rem_s"] = max(0.0, v["tail_rem_s"] - dt)

            if not any_active:
                item = self.schedule[self.sched_idx]
                stop = self.stops[item["stop_idx"]]
                stop_elapsed = now - self.stop_start_t
                per_tree_op_s = stop_elapsed / float(len(stop["trees"]))
                res_by_id = {r["tree_id"]: r for r in self.current_arm_results}

                for v in self.active_valves:
                    t = v["tree"]
                    tid = t["id"]
                    target_dose = float(v["target_l"])
                    actual_dose = round(v["accum_l"], 3)
                    dose_err_pct = round(abs(actual_dose - target_dose) / target_dose * 100.0, 2)
                    self.tank_l = max(0.0, round(self.tank_l - actual_dose, 3))

                    arm_r = res_by_id.get(tid, {})
                    self.tree_logs.append({
                        "tree_id": tid,
                        "corridor": t["corridor"],
                        "height_m": t["height_m"],
                        "root_radius_m": t["root_radius_m"],
                        "root_area_m2": t["root_area_m2"],
                        "soil_moisture_pct": t["soil_moisture_pct"],
                        "deficit_mm": t["deficit_mm"],
                        "side": arm_r.get("side", "unknown"),
                        "nozzle_z_m": arm_r.get("nozzle_z_m", t["nozzle_z_m"]),
                        "target_dose_l": target_dose,
                        "actual_dose_l": actual_dose,
                        "dose_error_pct": dose_err_pct,
                        "theta1_deg": arm_r.get("theta1_deg", 0.0),
                        "theta2_deg": arm_r.get("theta2_deg", 0.0),
                        "manipulability_w": arm_r.get("manipulability_w", 0.0),
                        "wrist_tilt_deg": arm_r.get("wrist_tilt_deg", 0.0),
                        "nozzle_error_cm": arm_r.get("nozzle_error_cm", 0.0),
                        "spray_footprint_r_cm": arm_r.get("spray_footprint_r_cm", 0.0),
                        "trunk_clearance_m": arm_r.get("trunk_clearance_m", 0.0),
                        "operation_time_s": round(per_tree_op_s, 3),
                    })

                self.tank_timeline.append(
                    (round(now - self.start_sim_t, 2), self.tank_l, stop["stop_id"])
                )
                for v in self.active_valves:
                    t = v["tree"]
                    live_t = self.live_trees.get(t["id"])
                    if live_t is not None:
                        live_t["soil_moisture_pct"] = float(live_t["target_moisture_pct"])
                        live_t["dose_l"] = 0.0
                        live_t["needs_water"] = False
                    self.watered_trees_viz = [w for w in self.watered_trees_viz if w["id"] != t["id"]]
                    self.watered_trees_viz.append({
                        "id": t["id"],
                        "x": round(float(t["x"]), 3),
                        "y": round(float(t["y"]), 3),
                        "height_m": round(float(t["height_m"]), 3),
                        "dose_l": round(float(v["accum_l"]), 2),
                    })
                self._publish_viz_state(force=True)
                self.stop_start_t = None
                self.state = "STOW_ARMS"
                cmd = String()
                cmd.data = json.dumps({"cmd": "STOW"})
                self.arm_cmd_pub.publish(cmd)
            return

    def _finalize_mission(self):
        self.mission_done = True
        total_time_s = round(self._now_s() - (self.start_sim_t if self.start_sim_t is not None else self._now_s()), 2)

        tree_csv = os.path.join(self.results_dir, "telemetry_trees.csv")
        if self.tree_logs:
            with open(tree_csv, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(self.tree_logs[0].keys()))
                writer.writeheader()
                writer.writerows(self.tree_logs)

        nav_csv = os.path.join(self.results_dir, "telemetry_navigation.csv")
        if self.nav_logs:
            with open(nav_csv, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(self.nav_logs[0].keys()))
                writer.writeheader()
                writer.writerows(self.nav_logs)

        total_astar_m = sum(l["astar_dist_m"] for l in self.nav_logs)
        total_raw_astar_m = sum(l["raw_astar_dist_m"] for l in self.nav_logs)
        total_actual_trail_m = sum(
            math.hypot(self.odom_trail[i + 1][0] - self.odom_trail[i][0], self.odom_trail[i + 1][1] - self.odom_trail[i][1])
            for i in range(max(0, len(self.odom_trail) - 1))
        )
        avg_compute_ms = float(np.mean([l["compute_time_ms"] for l in self.nav_logs])) if self.nav_logs else 0.0
        max_compute_ms = float(np.max([l["compute_time_ms"] for l in self.nav_logs])) if self.nav_logs else 0.0
        avg_nozzle_err_cm = float(np.mean([r["nozzle_error_cm"] for r in self.tree_logs])) if self.tree_logs else 0.0
        max_nozzle_err_cm = float(np.max([r["nozzle_error_cm"] for r in self.tree_logs])) if self.tree_logs else 0.0
        max_wrist_tilt_deg = float(np.max([r.get("wrist_tilt_deg", 0.0) for r in self.tree_logs])) if self.tree_logs else 0.0
        min_clearance_m = float(np.min([r["trunk_clearance_m"] for r in self.tree_logs])) if self.tree_logs else 0.0
        avg_op_time_s = round(total_time_s / float(len(self.tree_logs)), 3) if self.tree_logs else 0.0
        max_dose_err_pct = float(np.max([r["dose_error_pct"] for r in self.tree_logs])) if self.tree_logs else 0.0
        max_actual_dose_l = float(np.max([r["actual_dose_l"] for r in self.tree_logs])) if self.tree_logs else 0.0
        total_water_l = sum(r["actual_dose_l"] for r in self.tree_logs)
        refill_trips = sum(1 for l in self.nav_logs if l["leg_type"] == "REFILL" and l.get("status") != "FAILED")
        replan_count = len(self.replan_events)
        avg_replan_ms = float(np.mean([e["compute_time_ms"] for e in self.replan_events])) if self.replan_events else 0.0
        astar_nodes = self.route_plan.get("total_astar_nodes_expanded", 0)
        dij_nodes = self.route_plan.get("total_dijkstra_nodes_expanded", 0)
        node_red_pct = round((dij_nodes - astar_nodes) / max(dij_nodes, 1) * 100.0, 2) if dij_nodes else 0.0
        static_opt_m = self.route_plan.get("global_optimal_astar_m", 0.0)
        local_fixed_m = self.route_plan.get("local_fixed_astar_m", 0.0)
        naive_sweep_m = self.route_plan.get("naive_fixed_sweep_m", 0.0)
        savings_vs_naive = (
            round((naive_sweep_m - total_actual_trail_m) / naive_sweep_m * 100.0, 2)
            if naive_sweep_m > 1e-6 else 0.0
        )
        savings_vs_local_static = (
            round((local_fixed_m - static_opt_m) / local_fixed_m * 100.0, 2)
            if local_fixed_m > 1e-6 and math.isfinite(static_opt_m) else 0.0
        )

        summary = {
            "scenario_name": self.scenario_name,
            "corridors_count": len(self.corridors_y),
            "headlands_count": len(self.headlands_x),
            "total_trees": len(self.cfg["trees"]),
            "active_trees": len(self.tree_logs),
            "skipped_trees": len(self.skipped_trees),
            "active_stops": len(self.stops),
            "failed_stops_count": len(self.failed_stops),
            "deferred_retries_total": sum(self.retry_counts.values()),
            "total_mission_time_s": total_time_s,
            "avg_operation_time_per_tree_s": round(avg_op_time_s, 3),
            "global_optimal_static_astar_m": round(static_opt_m, 3) if math.isfinite(static_opt_m) else 0.0,
            "global_capacitated_astar_m": round(total_astar_m, 3),
            "total_actual_trail_m": round(total_actual_trail_m, 3),
            "raw_grid_astar_m": round(total_raw_astar_m, 3),
            "local_fixed_astar_m": local_fixed_m,
            "naive_fixed_sweep_m": naive_sweep_m,
            "savings_vs_naive_pct": savings_vs_naive,
            "savings_vs_local_pct": savings_vs_local_static,
            "avg_astar_leg_compute_ms": round(avg_compute_ms, 3),
            "max_astar_leg_compute_ms": round(max_compute_ms, 3),
            "optimizer_dp_compute_ms": self.route_plan["optimizer_compute_ms"],
            "total_astar_nodes_expanded": astar_nodes,
            "total_dijkstra_nodes_expanded": dij_nodes,
            "astar_vs_dijkstra_node_reduction_pct": node_red_pct,
            "replan_count": replan_count,
            "replan_nodes_expanded_total": self.replan_nodes_total,
            "replan_dijkstra_nodes_expanded_total": self.replan_dijkstra_nodes_total,
            "avg_replan_compute_ms": round(avg_replan_ms, 3),
            "projected_100m_orchard_distance_m": round(total_actual_trail_m * self.scale_100m, 2),
            "projected_100m_orchard_time_min": round((total_time_s * self.scale_100m) / 60.0, 2),
            "avg_nozzle_error_cm": round(avg_nozzle_err_cm, 3),
            "max_nozzle_error_cm": round(max_nozzle_err_cm, 3),
            "max_wrist_tilt_deg": round(max_wrist_tilt_deg, 2),
            "min_trunk_dry_clearance_m": round(min_clearance_m, 3),
            "total_water_delivered_l": round(total_water_l, 2),
            "max_actual_dose_l": round(max_actual_dose_l, 3),
            "max_dose_error_pct": round(max_dose_err_pct, 3),
            "refill_trips_completed": refill_trips,
        }

        summary_path = os.path.join(self.results_dir, "summary_metrics.json")
        with open(summary_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)

        self._generate_plots(summary)

        self.get_logger().info(
            f"MISSION COMPLETE in {total_time_s:.1f} s | "
            f"Trail={total_actual_trail_m:.2f} m (Static A*={static_opt_m:.2f} m, Local={local_fixed_m:.2f} m, "
            f"Naive={naive_sweep_m:.2f} m) | "
            f"Avg op={avg_op_time_s:.2f} s/tree | A* max={max_compute_ms:.2f} ms | "
            f"IK max err={max_nozzle_err_cm:.2f} cm | Wrist max tilt={max_wrist_tilt_deg:.2f} deg | "
            f"Dose max err={max_dose_err_pct:.2f}% | Refills={refill_trips} | Replans={replan_count}"
        )

        if self.auto_exit:
            self._exit_at_wall_t = time.monotonic() + 1.0

    def _generate_plots(self, summary):
        arena_w = float(self.cfg["arena"]["width"])
        arena_h = float(self.cfg["arena"]["height"])
        n_corr = len(self.corridors_y)
        fig_h = 6.4 if arena_h <= 15.0 else 9.0
        y_min_road = min(self.corridors_y) - 0.63
        y_max_road = max(self.corridors_y) + 0.63
        y_len_road = y_max_road - y_min_road

        # Figure 1: Top-down Orchard Trajectory with A* Explored Cells, DRY vs SKIP Trees & Live Replanning
        fig, ax = plt.subplots(figsize=(10.2, fig_h), dpi=300)
        cross_txt = " + Cross-Aisle" if len(self.headlands_x) > 2 else ""
        replan_txt = f", {summary['replan_count']}x Replan" if summary.get("replan_count", 0) > 0 else ""
        ax.set_title(
            f"Global Capacitated A* [{self.scenario_name}] ({n_corr} Koridor{cross_txt}, "
            f"{summary['active_trees']}/{summary['total_trees']} Pohon, {summary['refill_trips_completed']}x Refill{replan_txt})",
            fontsize=10.5,
            fontweight="bold",
        )
        ax.set_xlim(0, arena_w)
        ax.set_ylim(0, arena_h)
        ax.set_xlabel("Posisi X (m)")
        ax.set_ylabel("Posisi Y (m)")
        ax.set_aspect("equal")
        ax.grid(True, linestyle="--", alpha=0.30)

        road_color = "#e8dfd1"
        for cy in self.corridors_y:
            ax.add_patch(patches.Rectangle((self.west_x - 0.63, cy - 0.63), (self.east_x - self.west_x) + 1.26, 1.26, facecolor=road_color, edgecolor="#999999", linewidth=0.45, zorder=1))
            ax.plot([self.west_x, self.east_x], [cy, cy], color="#d4a017", linestyle="--", linewidth=1.0, zorder=2)
        for hx in self.headlands_x:
            ax.add_patch(patches.Rectangle((hx - 0.63, y_min_road), 1.26, y_len_road, facecolor=road_color, edgecolor="none", zorder=1))
            ax.plot([hx, hx], [min(self.corridors_y), max(self.corridors_y)], color="#d4a017", linestyle="--", linewidth=1.0, zorder=2)

        for reg in self.cfg["blocked_regions"]:
            w = reg["x_max"] - reg["x_min"]
            h = reg["y_max"] - reg["y_min"]
            is_obs = reg["name"].startswith("obs_")
            color = "#d9534f" if is_obs else "#cde2c4"
            alpha = 0.88 if is_obs else 0.70
            zord = 3 if is_obs else 0
            ax.add_patch(
                patches.Rectangle((reg["x_min"], reg["y_min"]), w, h, facecolor=color, edgecolor="#555555", linewidth=0.55, alpha=alpha, zorder=zord)
            )

        # Subtle A* explored search cells heatmap
        if self.initial_explored_cells:
            ex_x = [p[0] for p in self.initial_explored_cells]
            ex_y = [p[1] for p in self.initial_explored_cells]
            ax.scatter(ex_x, ex_y, c="#00bcd4", s=9, marker="s", alpha=0.22, linewidths=0, zorder=2, label="Sel Dieksplorasi A*")

        # Dynamic obstacles discovered mid-mission
        for i_d, dob in enumerate(self.active_dyn_obstacles):
            dw = float(dob["x_max"]) - float(dob["x_min"])
            dh = float(dob["y_max"]) - float(dob["y_min"])
            lbl = "Rintangan Dinamis (LiDAR)" if i_d == 0 else None
            ax.add_patch(
                patches.Rectangle(
                    (float(dob["x_min"]), float(dob["y_min"])), dw, dh,
                    facecolor="#e91e63", edgecolor="#4a0033", linewidth=1.3, hatch="///", alpha=0.92, zorder=6, label=lbl,
                )
            )
            ax.text(
                0.5 * (float(dob["x_min"]) + float(dob["x_max"])),
                float(dob["y_max"]) + 0.14,
                dob["name"], color="#880e4f", ha="center", va="bottom", fontsize=6.5, fontweight="bold", zorder=7,
            )

        # Trees: DRY target vs SKIP moist
        dry_lbl_used = False
        skip_lbl_used = False
        for t in self.cfg["trees"]:
            can_r = float(t["canopy_diam_m"]) * 0.5
            is_skip = t["id"] in self.skipped_ids
            if is_skip:
                ax.add_patch(patches.Circle((t["x"], t["y"]), 0.20, facecolor="#90a4ae", edgecolor="none", zorder=2))
                ax.add_patch(
                    patches.Circle(
                        (t["x"], t["y"]), can_r * 0.56,
                        facecolor="#cfd8dc", edgecolor="#455a64", linestyle="--", linewidth=0.9, alpha=0.82, zorder=3,
                        label=("Pohon Lembap (SKIP)" if not skip_lbl_used else None),
                    )
                )
                skip_lbl_used = True
                tag = f"{t['id']} [SKIP]"
                tcol = "#37474f"
            else:
                ax.add_patch(patches.Circle((t["x"], t["y"]), 0.24, facecolor="#6d4c41", edgecolor="none", zorder=2))
                ax.add_patch(
                    patches.Circle(
                        (t["x"], t["y"]), can_r * 0.58,
                        facecolor="#388e3c", edgecolor="#1b5e20", alpha=0.88, zorder=3,
                        label=("Pohon Target (DRY)" if not dry_lbl_used else None),
                    )
                )
                dry_lbl_used = True
                tag = t["id"]
                tcol = "#111111"
            ax.text(
                t["x"],
                t["y"] + can_r * 0.62 + 0.05,
                tag,
                ha="center",
                va="bottom",
                fontsize=6.2,
                color=tcol,
                fontweight=("bold" if not is_skip else "normal"),
                zorder=4,
            )

        rx, ry = self.refill_xy
        ax.add_patch(patches.Rectangle((rx - 0.5, ry - 0.38), 1.0, 0.76, facecolor="#1976d2", edgecolor="#0d47a1", alpha=0.90, zorder=4))
        ax.text(rx, ry, "Refill", color="white", ha="center", va="center", fontsize=8, fontweight="bold", zorder=5)

        # Cancelled pre-replan paths (red dashed) + replan trigger stars
        for ir, ev in enumerate(self.replan_events):
            op = ev.get("old_path", [])
            if len(op) >= 2:
                ax.plot(
                    [p[0] for p in op], [p[1] for p in op],
                    color="#d32f2f", linestyle="--", linewidth=1.8, alpha=0.92, zorder=5,
                    label=("Rute Batal (Pre-Replan)" if ir == 0 else None),
                )
            tx, ty = ev.get("trigger_xy", [0.0, 0.0])
            ax.scatter(
                tx, ty, c="#ffeb3b", edgecolors="#b71c1c", marker="*", s=160, linewidths=1.0, zorder=7,
                label=("Titik Replan LiDAR" if ir == 0 else None),
            )

        if self.odom_trail:
            xs = [p[0] for p in self.odom_trail]
            ys = [p[1] for p in self.odom_trail]
            ax.plot(xs, ys, color="#111111", linewidth=2.0, zorder=6, label=f"Lintasan Aktual ({summary['total_actual_trail_m']:.2f} m)")
            ax.scatter(xs[0], ys[0], c="#00e676", edgecolors="black", s=65, zorder=7, label="Start")

        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, fontsize=7.5, framealpha=0.95)
        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_1_orchard_astar_trajectory.png"), bbox_inches="tight")
        plt.close(fig)

        # Figure 2: 3-Way Routing Benchmark & Compute Time (with replan compute stacked)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.6, 4.4), dpi=300)
        methods = ["Naive Fixed\nSweep", "Local Fixed\nOrder A*", f"Aktual A*\n({self.scenario_name})"]
        dists = [
            summary["naive_fixed_sweep_m"],
            summary["local_fixed_astar_m"],
            summary["total_actual_trail_m"],
        ]
        max_d = max(dists) if max(dists) > 0.0 else 1.0
        bars = ax1.bar(methods, dists, color=["#8c96a5", "#4c72b0", "#2ca02c"], edgecolor="black", linewidth=0.7)
        for b, d in zip(bars, dists):
            ax1.text(b.get_x() + b.get_width() * 0.5, d + max_d * 0.015, f"{d:.2f} m", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
        ax1.set_title(f"Perbandingan Total Lintasan ({n_corr} Koridor{cross_txt})")
        ax1.set_ylabel("Total Jarak Tempuh (m)")
        ax1.set_ylim(0, max_d * 1.18)
        ax1.grid(axis="y", linestyle=":", alpha=0.5)

        if self.nav_logs:
            legs = [f"L{l['leg_id']}" for l in self.nav_logs]
            comp_ms = [float(l["compute_time_ms"]) for l in self.nav_logs]
            replan_ms = [float(l.get("replan_compute_ms", 0.0)) for l in self.nav_logs]
            total_ms = [c + r for c, r in zip(comp_ms, replan_ms)]
            ax2.bar(legs, comp_ms, color="#4c72b0", edgecolor="black", linewidth=0.6, label="A* Awal per Segmen")
            if any(r > 0.0 for r in replan_ms):
                ax2.bar(legs, replan_ms, bottom=comp_ms, color="#ff7f0e", edgecolor="black", linewidth=0.6, label="Akumulasi Replan LiDAR")
            ymax2 = max(2.2, max(total_ms) * 1.38)
            ax2.set_ylim(0, ymax2)
            ax2.text(
                0.98, 0.94,
                f"Target Batas: < 50 ms\nMaks Aktual: {max(total_ms):.2f} ms",
                transform=ax2.transAxes, ha="right", va="top", fontsize=7.8, fontweight="bold",
                color="#b71c1c",
                bbox=dict(boxstyle="round,pad=0.35", facecolor="#fff5f5", edgecolor="#d32f2f", linewidth=0.9),
            )
            ax2.legend(loc="upper left", fontsize=7.5)
        else:
            ax2.text(0.5, 0.5, "Tidak ada segmen navigasi\n(0 target aktif)", ha="center", va="center", transform=ax2.transAxes, fontsize=9)
            ax2.set_ylim(0, 5.0)
        ax2.set_title("Waktu Komputasi A* per Segmen (termasuk Replan)")
        ax2.set_ylabel("Waktu Komputasi (ms)")
        ax2.grid(axis="y", linestyle=":", alpha=0.5)

        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_2_routing_benchmark.png"))
        plt.close(fig)

        # Figure 3: IK Nozzle Error & Trunk Dry Clearance (Root-Zone Precision)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.6, 4.4), dpi=300)
        by_id = sorted(self.tree_logs, key=lambda r: r["tree_id"])
        if by_id:
            tids = [r["tree_id"] for r in by_id]
            errs = [r["nozzle_error_cm"] for r in by_id]
            clrs = [r["trunk_clearance_m"] * 100.0 for r in by_id]
            colors_h = ["#4c72b0" if r["height_m"] == 0.8 else ("#55a868" if r["height_m"] == 1.0 else "#c44e52") for r in by_id]

            ax1.bar(tids, errs, color=colors_h, edgecolor="black", linewidth=0.6)
            ax1.axhline(3.0, color="red", linestyle="--", linewidth=1.2, label="Target Galat Maks (3,0 cm)")
            ax1.set_ylim(0, max(3.6, max(errs) * 1.28))
            ax1.tick_params(axis="x", rotation=45)
            ax1.legend(loc="upper right", fontsize=7.5)

            ax2.bar(tids, clrs, color=colors_h, edgecolor="black", linewidth=0.6)
            ax2.axhline(30.0, color="green", linestyle="--", linewidth=1.2, label="Batas Kering Batang Min (30 cm)")
            ax2.set_ylim(0, max(68.0, max(clrs) * 1.28))
            ax2.tick_params(axis="x", rotation=45)
            ax2.legend(loc="upper right", fontsize=7.5)

            # Shared legend for tree heights below title
            h_handles = [
                patches.Patch(facecolor="#4c72b0", edgecolor="black", label="H = 0,8 m"),
                patches.Patch(facecolor="#55a868", edgecolor="black", label="H = 1,0 m"),
                patches.Patch(facecolor="#c44e52", edgecolor="black", label="H = 1,2 m"),
            ]
            fig.legend(handles=h_handles, loc="upper center", bbox_to_anchor=(0.5, 1.02), ncol=3, fontsize=8, frameon=True)
        else:
            ax1.text(0.5, 0.5, "Tidak ada pohon target aktif", ha="center", va="center", transform=ax1.transAxes, fontsize=9)
            ax2.text(0.5, 0.5, "Tidak ada pohon target aktif", ha="center", va="center", transform=ax2.transAxes, fontsize=9)
        ax1.set_title("Galat Posisi Ujung Nozzle ke Zona Akar")
        ax1.set_ylabel("Galat Posisi (cm)")
        ax1.grid(axis="y", linestyle=":", alpha=0.5)
        ax2.set_title("Jarak Kering Footprint Semprot ke Batang")
        ax2.set_ylabel("Jarak Aman Batang (cm)")
        ax2.grid(axis="y", linestyle=":", alpha=0.5)

        fig.tight_layout(rect=[0, 0, 1, 0.94])
        fig.savefig(os.path.join(self.results_dir, "fig_3_ik_rootzone_accuracy.png"), bbox_inches="tight")
        plt.close(fig)

        # Figure 4: Agronomic VRI Target vs Delivered Dose & Tank Profile + Operation Rate
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.6, 4.4), dpi=300)
        if by_id:
            x_idx = np.arange(len(by_id))
            w_bar = 0.38
            tgt_d = [r["target_dose_l"] for r in by_id]
            act_d = [r["actual_dose_l"] for r in by_id]
            ax1.bar(x_idx - w_bar * 0.5, tgt_d, w_bar, label="Kebutuhan Agronomis (L)", color="#7da7d9", edgecolor="black", linewidth=0.5)
            ax1.bar(x_idx + w_bar * 0.5, act_d, w_bar, label="Aktual Katup Solenoid (L)", color="#1f77b4", edgecolor="black", linewidth=0.5)
            ax1.axhline(15.0, color="red", linestyle=":", linewidth=1.0, label="Batas Atas 15 L")
            ax1.set_xticks(x_idx)
            ax1.set_xticklabels(tids, rotation=45)
            ax1.set_ylim(0, max(17.5, max(act_d) * 1.18))
            ax1.legend(fontsize=7.5)
        else:
            ax1.text(0.5, 0.5, "Tidak ada pohon disiram\n(semua lembap)", ha="center", va="center", transform=ax1.transAxes, fontsize=9)
        ax1.set_title("Dosis VRI Zona Akar (Target vs Aktual Katup)")
        ax1.set_ylabel("Volume Air (Liter)")
        ax1.grid(axis="y", linestyle=":", alpha=0.5)

        if self.tank_timeline:
            ts = [p[0] for p in self.tank_timeline]
            vols = [p[1] for p in self.tank_timeline]
            ax2.plot(ts, vols, marker="o", color="#1f77b4", linewidth=2.0, label="Volume Tangki 60 L")
            ax2.legend(fontsize=8)
        avg_op = summary["avg_operation_time_per_tree_s"]
        status_tag = "≤ 24 s" if avg_op <= 24.0 else ("> 24 s (detour)" if summary.get("replan_count", 0) > 0 else "> 24 s")
        ax2.set_title(
            f"Profil Tangki & Refill\n(Rata-rata: {avg_op:.2f} s/pohon, {status_tag})",
            fontsize=10.0,
        )
        ax2.set_xlabel("Waktu Simulasi (detik)")
        ax2.set_ylabel("Sisa Air Tangki (Liter)")
        ax2.set_ylim(0, self.tank_capacity_l + 6)
        ax2.grid(True, linestyle=":", alpha=0.5)

        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_4_vri_water_tank_cycle.png"))
        plt.close(fig)

    def _tank_color(self, ratio: float) -> ColorRGBA:
        if ratio > 0.50:
            return ColorRGBA(r=0.10, g=0.78, b=1.0, a=0.98)
        if ratio > 0.25:
            return ColorRGBA(r=1.0, g=0.82, b=0.15, a=0.98)
        return ColorRGBA(r=1.0, g=0.22, b=0.15, a=0.98)

    def _publish_viz_state(self, force: bool = False):
        sig = (
            len(self.watered_trees_viz),
            round(self.tank_l, 1),
            round(self.current_xy[0], 1),
            round(self.current_xy[1], 1),
            self.state,
        )
        if not force and sig == self._last_viz_sig:
            return
        self._last_viz_sig = sig
        payload = {
            "watered_trees": self.watered_trees_viz,
            "tank_l": round(float(self.tank_l), 2),
            "tank_capacity_l": round(float(self.tank_capacity_l), 2),
            "robot_x": round(float(self.current_xy[0]), 3),
            "robot_y": round(float(self.current_xy[1]), 3),
            "state": self.state,
            "done": len(self.watered_trees_viz),
            "total": self.active_trees_total,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.viz_state_pub.publish(msg)

    def _publish_hud(self):
        self._publish_viz_state(force=False)
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        rx, ry = self.current_xy
        ratio = max(0.0, min(1.0, self.tank_l / max(self.tank_capacity_l, 1e-6)))
        tank_col = self._tank_color(ratio)

        # Floating text HUD above robot with remaining water & watered count
        m = Marker()
        m.header.frame_id = "odom"
        m.header.stamp = now
        m.ns = "hud"
        m.id = 1
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = rx
        m.pose.position.y = ry
        m.pose.position.z = 1.55
        m.scale.z = 0.28
        m.color = tank_col
        m.text = (
            f"FSM: {self.state} | {self.scenario_name}\n"
            f"Air Tangki: {self.tank_l:.1f}/{self.tank_capacity_l:.0f} L ({ratio * 100:.0f}%) | "
            f"Tersiram: {len(self.watered_trees_viz)}/{self.active_trees_total} | Replans: {len(self.replan_events)}"
        )
        ma.markers.append(m)

        # 3D water tank gauge bar above robot in RViz2
        bar_len = 0.86
        bg = Marker()
        bg.header.frame_id = "odom"
        bg.header.stamp = now
        bg.ns = "tank_gauge"
        bg.id = 1
        bg.type = Marker.CUBE
        bg.action = Marker.ADD
        bg.pose.position.x = rx
        bg.pose.position.y = ry
        bg.pose.position.z = 1.15
        bg.scale.x = bar_len + 0.06
        bg.scale.y = 0.14
        bg.scale.z = 0.08
        bg.color = ColorRGBA(r=0.10, g=0.12, b=0.16, a=0.88)
        ma.markers.append(bg)

        fill_len = max(0.02, bar_len * ratio)
        fg = Marker()
        fg.header.frame_id = "odom"
        fg.header.stamp = now
        fg.ns = "tank_gauge"
        fg.id = 2
        fg.type = Marker.CUBE
        fg.action = Marker.ADD
        fg.pose.position.x = rx - 0.5 * (bar_len - fill_len)
        fg.pose.position.y = ry
        fg.pose.position.z = 1.16
        fg.scale.x = fill_len
        fg.scale.y = 0.11
        fg.scale.z = 0.09
        fg.color = tank_col
        ma.markers.append(fg)

        # Watered tree rings + floating DONE labels in RViz2 (DELETEALL clears re-dried trees)
        clr_wt = Marker()
        clr_wt.header.frame_id = "odom"
        clr_wt.header.stamp = now
        clr_wt.ns = "watered_trees"
        clr_wt.action = Marker.DELETEALL
        ma.markers.append(clr_wt)
        for idx, wt in enumerate(self.watered_trees_viz):
            ring = Marker()
            ring.header.frame_id = "odom"
            ring.header.stamp = now
            ring.ns = "watered_trees"
            ring.id = idx * 2 + 1
            ring.type = Marker.CYLINDER
            ring.action = Marker.ADD
            ring.pose.position.x = float(wt["x"])
            ring.pose.position.y = float(wt["y"])
            ring.pose.position.z = 0.018
            ring.scale.x = 1.22
            ring.scale.y = 1.22
            ring.scale.z = 0.02
            ring.color = ColorRGBA(r=0.0, g=0.95, b=0.55, a=0.72)
            ma.markers.append(ring)

            lbl = Marker()
            lbl.header.frame_id = "odom"
            lbl.header.stamp = now
            lbl.ns = "watered_trees"
            lbl.id = idx * 2 + 2
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = float(wt["x"])
            lbl.pose.position.y = float(wt["y"])
            lbl.pose.position.z = float(wt["height_m"]) + 0.55
            lbl.scale.z = 0.24
            lbl.color = ColorRGBA(r=0.15, g=1.0, b=0.45, a=1.0)
            lbl.text = f"OK {wt['id']}\n({wt['dose_l']:.1f} L)"
            ma.markers.append(lbl)

        self.hud_marker_pub.publish(ma)

    def _publish_orchard_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        mid = 0

        for reg in self.cfg["blocked_regions"]:
            mid += 1
            m = Marker()
            m.header.frame_id = "odom"
            m.header.stamp = now
            m.ns = "orchard_env"
            m.id = mid
            m.action = Marker.ADD
            if reg["name"].startswith("obs_"):
                m.type = Marker.MESH_RESOURCE
                m.mesh_resource = "package://dual_arm_orchard/meshes/trench_barrier.stl"
                m.pose.position.x = 0.5 * (reg["x_min"] + reg["x_max"])
                m.pose.position.y = 0.5 * (reg["y_min"] + reg["y_max"])
                m.pose.position.z = 0.0
                m.scale.x = reg["x_max"] - reg["x_min"]
                m.scale.y = reg["y_max"] - reg["y_min"]
                m.scale.z = 0.36
                m.color = ColorRGBA(r=0.82, g=0.28, b=0.12, a=0.95)
            else:
                m.type = Marker.CUBE
                m.pose.position.x = 0.5 * (reg["x_min"] + reg["x_max"])
                m.pose.position.y = 0.5 * (reg["y_min"] + reg["y_max"])
                m.pose.position.z = 0.08
                m.scale.x = reg["x_max"] - reg["x_min"]
                m.scale.y = reg["y_max"] - reg["y_min"]
                m.scale.z = 0.16
                if reg["name"].startswith("wall_"):
                    m.color = ColorRGBA(r=0.35, g=0.35, b=0.35, a=0.65)
                else:
                    m.color = ColorRGBA(r=0.32, g=0.25, b=0.16, a=0.20)
            ma.markers.append(m)

        # Refill Silo mesh + Coordinate label
        mid += 1
        rf = Marker()
        rf.header.frame_id = "odom"
        rf.header.stamp = now
        rf.ns = "orchard_env"
        rf.id = mid
        rf.type = Marker.MESH_RESOURCE
        rf.mesh_resource = "package://dual_arm_orchard/meshes/refill_silo.stl"
        rf.action = Marker.ADD
        rf.pose.position.x = self.refill_xy[0]
        rf.pose.position.y = self.refill_xy[1]
        rf.pose.position.z = 0.0
        rf.scale.x = rf.scale.y = rf.scale.z = 1.0
        rf.color = ColorRGBA(r=0.12, g=0.55, b=0.92, a=0.95)
        ma.markers.append(rf)

        mid += 1
        rf_txt = Marker()
        rf_txt.header.frame_id = "odom"
        rf_txt.header.stamp = now
        rf_txt.ns = "orchard_labels"
        rf_txt.id = mid
        rf_txt.type = Marker.TEXT_VIEW_FACING
        rf_txt.action = Marker.ADD
        rf_txt.pose.position.x = self.refill_xy[0] - 0.85
        rf_txt.pose.position.y = self.refill_xy[1]
        rf_txt.pose.position.z = 2.15
        rf_txt.scale.z = 0.28
        rf_txt.color = ColorRGBA(r=0.2, g=0.75, b=1.0, a=1.0)
        rf_txt.text = f"REFILL\n({self.refill_xy[0]:.2f}, {self.refill_xy[1]:.2f})"
        ma.markers.append(rf_txt)

        # Yellow road centerline strips in RViz2 (config-driven for 3row & 5row + center cross-aisle)
        y_min_c = min(self.corridors_y)
        y_max_c = max(self.corridors_y)
        y_mid_c = 0.5 * (y_min_c + y_max_c)
        y_span_c = (y_max_c - y_min_c) + 0.05
        x_mid_c = 0.5 * (self.west_x + self.east_x)
        x_span_c = (self.east_x - self.west_x) + 0.05
        for cy in self.corridors_y:
            mid += 1
            cl = Marker()
            cl.header.frame_id = "odom"
            cl.header.stamp = now
            cl.ns = "orchard_roads"
            cl.id = mid
            cl.type = Marker.CUBE
            cl.action = Marker.ADD
            cl.pose.position.x = x_mid_c
            cl.pose.position.y = float(cy)
            cl.pose.position.z = 0.012
            cl.scale.x = x_span_c
            cl.scale.y = 0.06
            cl.scale.z = 0.005
            cl.color = ColorRGBA(r=0.96, g=0.86, b=0.16, a=0.95)
            ma.markers.append(cl)
        for hx in self.headlands_x:
            mid += 1
            hl = Marker()
            hl.header.frame_id = "odom"
            hl.header.stamp = now
            hl.ns = "orchard_roads"
            hl.id = mid
            hl.type = Marker.CUBE
            hl.action = Marker.ADD
            hl.pose.position.x = float(hx)
            hl.pose.position.y = y_mid_c
            hl.pose.position.z = 0.012
            hl.scale.x = 0.06
            hl.scale.y = y_span_c
            hl.scale.z = 0.005
            hl.color = ColorRGBA(r=0.96, g=0.86, b=0.16, a=0.95)
            ma.markers.append(hl)

        # Citrus Trees (neat soil base disc + trunk + canopy + fruits; DRY vs SKIP styled distinctly)
        for t in self.cfg["trees"]:
            h = float(t["height_m"])
            d = float(t["canopy_diam_m"])
            tx, ty = float(t["x"]), float(t["y"])
            can_z = h - 0.24 * d
            is_skip = t["id"] in self.skipped_ids

            # Compact soil disc strictly inside planting bed
            mid += 1
            soil = Marker()
            soil.header.frame_id = "odom"
            soil.header.stamp = now
            soil.ns = "orchard_trees"
            soil.id = mid
            soil.type = Marker.CYLINDER
            soil.action = Marker.ADD
            soil.pose.position.x = tx
            soil.pose.position.y = ty
            soil.pose.position.z = 0.005
            soil.scale.x = 0.52
            soil.scale.y = 0.52
            soil.scale.z = 0.01
            soil.color = ColorRGBA(r=0.22, g=0.35, b=0.45, a=0.85) if is_skip else ColorRGBA(r=0.32, g=0.22, b=0.12, a=0.90)
            ma.markers.append(soil)

            # Trunk
            mid += 1
            tr = Marker()
            tr.header.frame_id = "odom"
            tr.header.stamp = now
            tr.ns = "orchard_trees"
            tr.id = mid
            tr.type = Marker.MESH_RESOURCE
            tr.mesh_resource = "package://dual_arm_orchard/meshes/citrus_trunk.stl"
            tr.action = Marker.ADD
            tr.pose.position.x = tx
            tr.pose.position.y = ty
            tr.scale.x = 1.0
            tr.scale.y = 1.0
            tr.scale.z = h * 0.65
            tr.color = ColorRGBA(r=0.45, g=0.28, b=0.12, a=1.0)
            ma.markers.append(tr)

            # Multi-lobed canopy
            mid += 1
            cn = Marker()
            cn.header.frame_id = "odom"
            cn.header.stamp = now
            cn.ns = "orchard_trees"
            cn.id = mid
            cn.type = Marker.MESH_RESOURCE
            cn.mesh_resource = "package://dual_arm_orchard/meshes/citrus_canopy.stl"
            cn.action = Marker.ADD
            cn.pose.position.x = tx
            cn.pose.position.y = ty
            cn.pose.position.z = can_z
            cn.scale.x = d
            cn.scale.y = d
            cn.scale.z = d * 0.68
            cn.color = ColorRGBA(r=0.55, g=0.68, b=0.75, a=0.62) if is_skip else ColorRGBA(r=0.14, g=0.56, b=0.18, a=0.95)
            ma.markers.append(cn)

            # Lime fruits
            mid += 1
            fr = Marker()
            fr.header.frame_id = "odom"
            fr.header.stamp = now
            fr.ns = "orchard_trees"
            fr.id = mid
            fr.type = Marker.MESH_RESOURCE
            fr.mesh_resource = "package://dual_arm_orchard/meshes/citrus_fruits.stl"
            fr.action = Marker.ADD
            fr.pose.position.x = tx
            fr.pose.position.y = ty
            fr.pose.position.z = can_z
            fr.scale.x = d
            fr.scale.y = d
            fr.scale.z = d * 0.68
            fr.color = ColorRGBA(r=0.68, g=0.78, b=0.84, a=0.55) if is_skip else ColorRGBA(r=0.72, g=0.88, b=0.16, a=1.0)
            ma.markers.append(fr)

            # Floating coordinate signboard text in RViz2
            mid += 1
            lbl = Marker()
            lbl.header.frame_id = "odom"
            lbl.header.stamp = now
            lbl.ns = "orchard_labels"
            lbl.id = mid
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = tx
            lbl.pose.position.y = ty
            lbl.pose.position.z = h + 0.38
            lbl.scale.z = 0.24
            lbl.color = ColorRGBA(r=0.72, g=0.88, b=1.0, a=0.95) if is_skip else ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            lbl.text = f"{t['id']} [SKIP]" if is_skip else f"{t['id']} [DRY]\n({tx:.2f}, {ty:.2f})"
            ma.markers.append(lbl)

        self.world_marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = FSMLogger()
    try:
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
