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

        map_file = self.get_parameter("map_file").get_parameter_value().string_value
        self.results_dir = self.get_parameter("results_dir").get_parameter_value().string_value
        self.auto_exit = self.get_parameter("auto_exit").get_parameter_value().bool_value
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

        # Build stops with physical VRI dose calculations & run Global Capacitated Optimizer
        self.grid = OrchardGrid(self.cfg)
        self.stops = build_stops_from_cfg(self.cfg)
        self.route_plan = optimize_capacitated_route(
            self.grid,
            self.start_xy,
            self.refill_xy,
            self.stops,
            self.tank_capacity_l,
            self.tank_l,
        )
        self.schedule = self.route_plan["schedule"]
        self.sched_idx = 0

        # Runtime state
        self.state = "WAIT_READY"
        self.odom_ready = False
        self.odom_trail = []
        self.last_trail_xy = None
        self.current_xy = self.start_xy
        self.start_wall_t = None
        self.stop_start_t = None
        self.leg_start_t = None
        self.leg_counter = 0
        self.pending_nav_leg = None
        self.current_arm_results = []
        self.active_valves = []
        self.last_flow_t = None
        self.refill_end_t = None
        self.mission_done = False

        # Logs
        self.tree_logs = []
        self.nav_logs = []
        self.tank_timeline = []

        # Publishers & Subscribers
        self.goal_pub = self.create_publisher(PoseStamped, "/nav_goal", 10)
        self.arm_cmd_pub = self.create_publisher(String, "/arm_command", 10)
        marker_qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world_marker_pub = self.create_publisher(MarkerArray, "/orchard_markers", marker_qos)
        self.hud_marker_pub = self.create_publisher(MarkerArray, "/hud_markers", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        self.create_subscription(String, "/arm_status", self._arm_status_cb, 10)

        self._publish_orchard_markers()
        self.fsm_timer = self.create_timer(0.05, self._fsm_tick)  # 20 Hz for closed-loop VRI flow integration
        self.hud_timer = self.create_timer(0.25, self._publish_hud)

        self.get_logger().info(
            f"Global Capacitated A* Plan: {self.route_plan['global_optimal_astar_m']:.2f} m "
            f"(vs Local Fixed A*={self.route_plan['local_fixed_astar_m']:.2f} m, "
            f"Naive={self.route_plan['naive_fixed_sweep_m']:.2f} m | "
            f"savings={self.route_plan['savings_vs_naive_pct']:.1f}% vs Naive, "
            f"{self.route_plan['savings_vs_local_pct']:.1f}% vs Local) | "
            f"Seq={[s['goal_id'] for s in self.schedule]}"
        )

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
        self.leg_start_t = time.monotonic()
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
            "raw_astar_dist_m": 0.0,
            "compute_time_ms": 0.0,
            "nodes_expanded": 0,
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
        elif st == "ARRIVED":
            if self.pending_nav_leg is not None:
                travel_s = time.monotonic() - self.leg_start_t
                self.pending_nav_leg["travel_time_s"] = round(travel_s, 3)
                self.nav_logs.append(self.pending_nav_leg)
                self.pending_nav_leg = None

            if self.state == "NAV_TO_REFILL":
                self.state = "REFILLING"
                self.refill_end_t = time.monotonic() + 1.5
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
        elif st == "FAILED":
            self.get_logger().error(f"Navigation failed for {data.get('goal_id')}")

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
            self.last_flow_t = time.monotonic()
            self.state = "SPRAY_VIRTUAL"
            self.get_logger().info(
                f"Closed-loop VRI spraying {stop['stop_id']} ({stop['required_l']:.2f} L total)..."
            )
        elif st == "STOWED" and self.state == "STOW_ARMS":
            self.sched_idx += 1
            self.state = "DISPATCH_NEXT"

    def _fsm_tick(self):
        if self.mission_done:
            return

        now = time.monotonic()
        if self.state == "WAIT_READY":
            if self.odom_ready:
                if self.start_wall_t is None:
                    self.start_wall_t = now
                elif now - self.start_wall_t >= 1.5:
                    self.start_wall_t = now
                    self.tank_timeline.append((0.0, self.tank_l, "START"))
                    self.state = "DISPATCH_NEXT"
            return

        if self.state == "DISPATCH_NEXT":
            if self.sched_idx >= len(self.schedule):
                self._finalize_mission()
                return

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
                elapsed = now - self.start_wall_t
                self.tank_timeline.append((round(elapsed, 2), self.tank_l, "REFILL"))
                self.get_logger().info(f"Tank refilled to {self.tank_l:.1f} L.")
                self.sched_idx += 1
                self.state = "DISPATCH_NEXT"
            return

        if self.state == "SPRAY_VIRTUAL":
            dt = max(0.01, min(0.15, now - self.last_flow_t))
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
                        "nozzle_error_cm": arm_r.get("nozzle_error_cm", 0.0),
                        "spray_footprint_r_cm": arm_r.get("spray_footprint_r_cm", 0.0),
                        "trunk_clearance_m": arm_r.get("trunk_clearance_m", 0.0),
                        "operation_time_s": round(per_tree_op_s, 3),
                    })

                self.tank_timeline.append(
                    (round(now - self.start_wall_t, 2), self.tank_l, stop["stop_id"])
                )
                self.stop_start_t = None
                self.state = "STOW_ARMS"
                cmd = String()
                cmd.data = json.dumps({"cmd": "STOW"})
                self.arm_cmd_pub.publish(cmd)
            return

    def _finalize_mission(self):
        self.mission_done = True
        total_time_s = round(time.monotonic() - self.start_wall_t, 2)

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
        avg_compute_ms = float(np.mean([l["compute_time_ms"] for l in self.nav_logs]))
        max_compute_ms = float(np.max([l["compute_time_ms"] for l in self.nav_logs]))
        avg_nozzle_err_cm = float(np.mean([r["nozzle_error_cm"] for r in self.tree_logs]))
        max_nozzle_err_cm = float(np.max([r["nozzle_error_cm"] for r in self.tree_logs]))
        min_clearance_m = float(np.min([r["trunk_clearance_m"] for r in self.tree_logs]))
        avg_op_time_s = float(np.mean([r["operation_time_s"] for r in self.tree_logs]))
        max_dose_err_pct = float(np.max([r["dose_error_pct"] for r in self.tree_logs]))
        total_water_l = sum(r["actual_dose_l"] for r in self.tree_logs)
        refill_trips = sum(1 for l in self.nav_logs if l["leg_type"] == "REFILL")

        summary = {
            "total_trees": len(self.tree_logs),
            "total_mission_time_s": total_time_s,
            "avg_operation_time_per_tree_s": round(avg_op_time_s, 3),
            "global_capacitated_astar_m": round(total_astar_m, 3),
            "raw_grid_astar_m": round(total_raw_astar_m, 3),
            "local_fixed_astar_m": self.route_plan["local_fixed_astar_m"],
            "naive_fixed_sweep_m": self.route_plan["naive_fixed_sweep_m"],
            "savings_vs_naive_pct": round(
                (self.route_plan["naive_fixed_sweep_m"] - total_astar_m)
                / max(self.route_plan["naive_fixed_sweep_m"], 1e-6) * 100.0,
                2,
            ),
            "savings_vs_local_pct": round(
                (self.route_plan["local_fixed_astar_m"] - total_astar_m)
                / max(self.route_plan["local_fixed_astar_m"], 1e-6) * 100.0,
                2,
            ),
            "avg_astar_leg_compute_ms": round(avg_compute_ms, 3),
            "max_astar_leg_compute_ms": round(max_compute_ms, 3),
            "optimizer_dp_compute_ms": self.route_plan["optimizer_compute_ms"],
            "projected_100m_orchard_distance_m": round(total_astar_m * self.scale_100m, 2),
            "projected_100m_orchard_time_min": round((total_time_s * self.scale_100m) / 60.0, 2),
            "avg_nozzle_error_cm": round(avg_nozzle_err_cm, 3),
            "max_nozzle_error_cm": round(max_nozzle_err_cm, 3),
            "min_trunk_dry_clearance_m": round(min_clearance_m, 3),
            "total_water_delivered_l": round(total_water_l, 2),
            "max_dose_error_pct": round(max_dose_err_pct, 3),
            "refill_trips_completed": refill_trips,
        }

        summary_path = os.path.join(self.results_dir, "summary_metrics.json")
        with open(summary_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)

        self._generate_plots(summary)

        self.get_logger().info(
            f"MISSION COMPLETE in {total_time_s:.1f} s | "
            f"Global A*={total_astar_m:.2f} m (vs Local={summary['local_fixed_astar_m']:.2f} m, "
            f"Naive={summary['naive_fixed_sweep_m']:.2f} m) | "
            f"Avg op={avg_op_time_s:.2f} s/tree | A* max={max_compute_ms:.2f} ms | "
            f"IK max err={max_nozzle_err_cm:.2f} cm | Dose max err={max_dose_err_pct:.2f}% | "
            f"Refills={refill_trips}"
        )

        if self.auto_exit:
            self.create_timer(1.0, lambda: rclpy.shutdown())

    def _generate_plots(self, summary):
        # Figure 1: Top-down Orchard 3 Corridors, Dedicated Roads & Global Optimal A* Trajectory
        fig, ax = plt.subplots(figsize=(10.2, 6.4), dpi=300)
        ax.set_title(
            f"Global Capacitated A* Road-Following (3 Koridor, 12 Pohon, {summary['refill_trips_completed']}x Refill)",
            fontsize=11,
            fontweight="bold",
        )
        ax.set_xlim(0, float(self.cfg["arena"]["width"]))
        ax.set_ylim(0, float(self.cfg["arena"]["height"]))
        ax.set_xlabel("Posisi X (m)")
        ax.set_ylabel("Posisi Y (m)")
        ax.set_aspect("equal")
        ax.grid(True, linestyle="--", alpha=0.32)

        # Draw dedicated compacted-earth corridor roads, headlands & yellow centerlines
        road_color = "#e8dfd1"
        for cy in self.cfg["arena"]["corridors_y"]:
            ax.add_patch(patches.Rectangle((1.12, cy - 0.63), 15.76, 1.26, facecolor=road_color, edgecolor="#999999", linewidth=0.5, zorder=1))
            ax.plot([1.75, 16.25], [cy, cy], color="#d4a017", linestyle="--", linewidth=1.1, zorder=2)
        for hx in self.cfg["arena"]["headlands_x"]:
            ax.add_patch(patches.Rectangle((hx - 0.63, 1.77), 1.26, 10.06, facecolor=road_color, edgecolor="none", zorder=1))
            ax.plot([hx, hx], [2.40, 11.20], color="#d4a017", linestyle="--", linewidth=1.1, zorder=2)

        for reg in self.cfg["blocked_regions"]:
            w = reg["x_max"] - reg["x_min"]
            h = reg["y_max"] - reg["y_min"]
            is_obs = reg["name"].startswith("obs_")
            color = "#d9534f" if is_obs else "#cde2c4"
            alpha = 0.88 if is_obs else 0.70
            zord = 3 if is_obs else 0
            ax.add_patch(
                patches.Rectangle((reg["x_min"], reg["y_min"]), w, h, facecolor=color, edgecolor="#555555", linewidth=0.6, alpha=alpha, zorder=zord)
            )

        for t in self.cfg["trees"]:
            can_r = float(t["canopy_diam_m"]) * 0.5
            ax.add_patch(patches.Circle((t["x"], t["y"]), 0.24, facecolor="#6d4c41", edgecolor="none", zorder=2))
            ax.add_patch(patches.Circle((t["x"], t["y"]), can_r * 0.58, facecolor="#388e3c", edgecolor="#1b5e20", alpha=0.88, zorder=3))
            ax.text(
                t["x"],
                t["y"] + can_r * 0.62 + 0.06,
                f"{t['id']} ({t['x']:.2f},{t['y']:.2f})",
                ha="center",
                va="bottom",
                fontsize=6.5,
                zorder=4,
            )

        rx, ry = self.refill_xy
        ax.add_patch(patches.Rectangle((rx - 0.5, ry - 0.38), 1.0, 0.76, facecolor="#1976d2", edgecolor="#0d47a1", alpha=0.90, zorder=3))
        ax.text(rx, ry, "Refill", color="white", ha="center", va="center", fontsize=8, fontweight="bold", zorder=4)

        if self.odom_trail:
            xs = [p[0] for p in self.odom_trail]
            ys = [p[1] for p in self.odom_trail]
            ax.plot(xs, ys, color="#111111", linewidth=2.0, zorder=4, label=f"Lintasan Optimal A* ({summary['global_capacitated_astar_m']} m)")
            ax.scatter(xs[0], ys[0], c="#00e676", edgecolors="black", s=65, zorder=5, label="Start")

        ax.legend(loc="lower right", fontsize=8.5, framealpha=0.92)
        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_1_orchard_astar_trajectory.png"))
        plt.close(fig)

        # Figure 2: 3-Way Routing Benchmark (Naive vs Local Fixed A* vs Global Capacitated A*)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.4, 4.3), dpi=300)
        methods = ["Naive Fixed\nSweep", "Local Fixed\nOrder A*", "Global Capacitated\nA* + LOS (Ours)"]
        dists = [
            summary["naive_fixed_sweep_m"],
            summary["local_fixed_astar_m"],
            summary["global_capacitated_astar_m"],
        ]
        bars = ax1.bar(methods, dists, color=["#8c96a5", "#4c72b0", "#2ca02c"], edgecolor="black", linewidth=0.7)
        for b, d in zip(bars, dists):
            ax1.text(b.get_x() + b.get_width() * 0.5, d + 1.5, f"{d:.2f} m", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
        ax1.set_title("Perbandingan Total Lintasan (3 Koridor + Refill)")
        ax1.set_ylabel("Total Jarak Tempuh (m)")
        ax1.set_ylim(0, max(dists) * 1.16)
        ax1.grid(axis="y", linestyle=":", alpha=0.5)

        legs = [f"L{l['leg_id']}" for l in self.nav_logs]
        comp_ms = [l["compute_time_ms"] for l in self.nav_logs]
        ax2.bar(legs, comp_ms, color="#4c72b0", edgecolor="black", linewidth=0.6)
        ax2.axhline(50.0, color="red", linestyle="--", linewidth=1.2, label="Target Batas (< 50 ms)")
        ax2.set_title("Waktu Komputasi A* per Segmen")
        ax2.set_ylabel("Waktu Komputasi (ms)")
        ax2.set_ylim(0, max(1.5, max(comp_ms) * 2.0))
        ax2.legend(fontsize=8)
        ax2.grid(axis="y", linestyle=":", alpha=0.5)

        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_2_routing_benchmark.png"))
        plt.close(fig)

        # Figure 3: IK Nozzle Error & Trunk Dry Clearance (Root-Zone Precision)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.4, 4.3), dpi=300)
        by_id = sorted(self.tree_logs, key=lambda r: r["tree_id"])
        tids = [r["tree_id"] for r in by_id]
        errs = [r["nozzle_error_cm"] for r in by_id]
        clrs = [r["trunk_clearance_m"] * 100.0 for r in by_id]
        colors_h = ["#4c72b0" if r["height_m"] == 0.8 else ("#55a868" if r["height_m"] == 1.0 else "#c44e52") for r in by_id]

        ax1.bar(tids, errs, color=colors_h, edgecolor="black", linewidth=0.6)
        ax1.axhline(3.0, color="red", linestyle="--", linewidth=1.2, label="Target Galat Maks (3,0 cm)")
        ax1.set_title("Galat Posisi Ujung Nozzle ke Zona Akar")
        ax1.set_ylabel("Galat Posisi (cm)")
        ax1.set_ylim(0, max(3.4, max(errs) * 1.25))
        ax1.tick_params(axis="x", rotation=45)
        ax1.legend(fontsize=8)
        ax1.grid(axis="y", linestyle=":", alpha=0.5)

        ax2.bar(tids, clrs, color=colors_h, edgecolor="black", linewidth=0.6)
        ax2.axhline(30.0, color="green", linestyle="--", linewidth=1.2, label="Batas Kering Batang Min (30 cm)")
        ax2.set_title("Jarak Kering Footprint Semprot ke Batang")
        ax2.set_ylabel("Jarak Aman Batang (cm)")
        ax2.tick_params(axis="x", rotation=45)
        ax2.legend(fontsize=8)
        ax2.grid(axis="y", linestyle=":", alpha=0.5)

        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_3_ik_rootzone_accuracy.png"))
        plt.close(fig)

        # Figure 4: Agronomic VRI Target vs Delivered Dose & Tank Profile + Operation Rate
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.6, 4.4), dpi=300)
        x_idx = np.arange(len(by_id))
        w_bar = 0.38
        tgt_d = [r["target_dose_l"] for r in by_id]
        act_d = [r["actual_dose_l"] for r in by_id]
        ax1.bar(x_idx - w_bar * 0.5, tgt_d, w_bar, label="Kebutuhan Agronomis (L)", color="#7da7d9", edgecolor="black", linewidth=0.5)
        ax1.bar(x_idx + w_bar * 0.5, act_d, w_bar, label="Aktual Katup Solenoid (L)", color="#1f77b4", edgecolor="black", linewidth=0.5)
        ax1.set_xticks(x_idx)
        ax1.set_xticklabels(tids, rotation=45)
        ax1.set_title("Dosis VRI Zona Akar (Target vs Aktual Katup)")
        ax1.set_ylabel("Volume Air (Liter)")
        ax1.set_ylim(0, 18.0)
        ax1.legend(fontsize=8)
        ax1.grid(axis="y", linestyle=":", alpha=0.5)

        ts = [p[0] for p in self.tank_timeline]
        vols = [p[1] for p in self.tank_timeline]
        ax2.plot(ts, vols, marker="o", color="#1f77b4", linewidth=2.0, label="Volume Tangki 60 L")
        ax2.set_title(
            f"Profil Tangki & Refill\n(Rata-rata: {summary['avg_operation_time_per_tree_s']:.2f} s/pohon ≤ 24 s)",
            fontsize=10.5,
        )
        ax2.set_xlabel("Waktu Simulasi (detik)")
        ax2.set_ylabel("Sisa Air Tangki (Liter)")
        ax2.set_ylim(0, self.tank_capacity_l + 6)
        ax2.legend(fontsize=8)
        ax2.grid(True, linestyle=":", alpha=0.5)

        fig.tight_layout()
        fig.savefig(os.path.join(self.results_dir, "fig_4_vri_water_tank_cycle.png"))
        plt.close(fig)

    def _publish_hud(self):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = "odom"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "hud"
        m.id = 1
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = self.current_xy[0]
        m.pose.position.y = self.current_xy[1]
        m.pose.position.z = 1.35
        m.scale.z = 0.28
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
        m.text = (
            f"FSM: {self.state}\n"
            f"Tank: {self.tank_l:.1f}/{self.tank_capacity_l:.0f} L | Done: {len(self.tree_logs)}/12"
        )
        ma.markers.append(m)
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

        # Yellow road centerline strips in RViz2
        for cy in self.cfg["arena"]["corridors_y"]:
            mid += 1
            cl = Marker()
            cl.header.frame_id = "odom"
            cl.header.stamp = now
            cl.ns = "orchard_roads"
            cl.id = mid
            cl.type = Marker.CUBE
            cl.action = Marker.ADD
            cl.pose.position.x = 9.0
            cl.pose.position.y = float(cy)
            cl.pose.position.z = 0.012
            cl.scale.x = 14.55
            cl.scale.y = 0.06
            cl.scale.z = 0.005
            cl.color = ColorRGBA(r=0.96, g=0.86, b=0.16, a=0.95)
            ma.markers.append(cl)
        for hx in self.cfg["arena"]["headlands_x"]:
            mid += 1
            hl = Marker()
            hl.header.frame_id = "odom"
            hl.header.stamp = now
            hl.ns = "orchard_roads"
            hl.id = mid
            hl.type = Marker.CUBE
            hl.action = Marker.ADD
            hl.pose.position.x = float(hx)
            hl.pose.position.y = 6.80
            hl.pose.position.z = 0.012
            hl.scale.x = 0.06
            hl.scale.y = 8.85
            hl.scale.z = 0.005
            hl.color = ColorRGBA(r=0.96, g=0.86, b=0.16, a=0.95)
            ma.markers.append(hl)

        # 12 High-detail Citrus Trees (neat soil base disc + trunk + canopy + fruits)
        for t in self.cfg["trees"]:
            h = float(t["height_m"])
            d = float(t["canopy_diam_m"])
            tx, ty = float(t["x"]), float(t["y"])
            can_z = h - 0.24 * d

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
            soil.color = ColorRGBA(r=0.32, g=0.22, b=0.12, a=0.90)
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
            cn.color = ColorRGBA(r=0.14, g=0.56, b=0.18, a=0.95)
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
            fr.color = ColorRGBA(r=0.72, g=0.88, b=0.16, a=1.0)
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
            lbl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            lbl.text = f"{t['id']}\n({tx:.2f}, {ty:.2f})"
            ma.markers.append(lbl)

        self.world_marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = FSMLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
