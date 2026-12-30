#!/usr/bin/env python3
"""
Node Navigasi A* (Orthogonal Road-Centered 0.25m C-space)
& Zero-Spin Road-Following State Machine Controller
(ROTATE_TO_WP -> DRIVE_STRAIGHT -> ALIGN_GOAL_YAW + RECOVER_BACK Emergency Brake).
Uses ROS 2 simulation clock and genuine 2D LiDAR (/scan) obstacle detection.
"""

import copy
import json
import math
import os

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from orchard_core import OrchardGrid


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AStarNavigator(Node):
    def __init__(self):
        super().__init__("astar_nav")

        default_map = os.path.join(
            get_package_share_directory("dual_arm_orchard"),
            "config",
            "orchard_map.yaml",
        )
        self.declare_parameter("map_file", default_map)
        map_file = self.get_parameter("map_file").get_parameter_value().string_value

        with open(map_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        self.grid = OrchardGrid(self.cfg)
        self.pose_received = False
        self.x = float(self.cfg["robot"]["start_pose"]["x"])
        self.y = float(self.cfg["robot"]["start_pose"]["y"])
        self.yaw = float(self.cfg["robot"]["start_pose"]["yaw"])

        self.active_goal = None
        self.waypoints = []
        self.wp_idx = 0
        self.nav_state = "IDLE"
        self.drive_phase = "ROTATE_TO_WP"
        self.seg_heading = 0.0
        self.goal_yaw = 0.0

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.path_pub = self.create_publisher(Path, "/astar_path", 10)
        self.old_path_pub = self.create_publisher(Path, "/astar_path_old", 10)
        self.alt_path_pub = self.create_publisher(Path, "/astar_path_alt", 10)
        overlay_qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.overlay_pub = self.create_publisher(String, "/path_overlay", overlay_qos)
        self.explored_pub = self.create_publisher(MarkerArray, "/astar_explored", 10)
        self.dyn_cells_pub = self.create_publisher(MarkerArray, "/dynamic_blocked_cells", 10)
        self.status_pub = self.create_publisher(String, "/nav_status", 10)

        # Genuine 2D LiDAR detection state (NEVER subscribes to /dynamic_obstacles!)
        self.hit_counts = {}
        self.raw_dynamic_hits = set()
        self.clear_counts = {}
        self.clear_thresh = 5
        self.dyn_inflation_r = 0.52
        self.replan_cooldown_until = 0.0
        self.replan_fail_count = 0
        self.recover_start_xy = None
        self.recover_start_t = 0.0
        self.recover_target_dist = 0.40
        self.current_leg_dist_traveled = 0.0
        self.last_odom_xy = None

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(PoseStamped, "/nav_goal", self._goal_cb, 10)
        self.create_subscription(String, "/nav_cancel", self._cancel_cb, 10)
        self.create_subscription(LaserScan, "/scan", self._scan_cb, 10)

        self.ctrl_timer = self.create_timer(0.05, self._control_loop)  # 20 Hz
        self.get_logger().info(
            f"astar_nav ready ({self.grid.cols}x{self.grid.rows} orthogonal road C-space @ {self.grid.res} m/cell, "
            f"LiDAR /scan replanning + emergency brake ON)."
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry):
        nx = msg.pose.pose.position.x
        ny = msg.pose.pose.position.y
        if self.last_odom_xy is not None and self.nav_state == "MOVING":
            self.current_leg_dist_traveled += math.hypot(nx - self.last_odom_xy[0], ny - self.last_odom_xy[1])
        self.last_odom_xy = (nx, ny)
        self.x = nx
        self.y = ny
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose_received = True

    def _scan_cb(self, msg: LaserScan):
        if not self.pose_received or self.nav_state != "MOVING" or self.active_goal is None:
            return

        now = self._now_s()
        if now < self.replan_cooldown_until - 10.0:
            self.replan_cooldown_until = 0.0

        lx = self.x + 0.34 * math.cos(self.yaw)
        ly = self.y + 0.34 * math.sin(self.yaw)
        protect_cell = self.grid.world_to_grid(self.x, self.y)
        new_blocked = False
        front_road_min_r = float("inf")
        front_road_hit_xy = None

        hit_cells_this_scan = set()
        ray_samples = []
        angle = msg.angle_min
        for r in msg.ranges:
            if abs(angle) <= 1.35:
                ray_samples.append((angle, r))
            if math.isfinite(r) and 0.22 <= r <= 3.10 and abs(angle) <= 1.35:
                aw = self.yaw + angle
                hx = lx + r * math.cos(aw)
                hy = ly + r * math.sin(aw)
                dist_from_robot = math.hypot(hx - self.x, hy - self.y)
                # Robot front bumper is ~0.40 m; keep all external road hits >= 0.46 m
                if dist_from_robot >= 0.46 and self.grid.is_on_detectable_road(hx, hy, static_margin=0.14):
                    if abs(angle) <= 0.65 and r < front_road_min_r:
                        front_road_min_r = r
                        front_road_hit_xy = (hx, hy)

                    cell = self.grid.world_to_grid(hx, hy)
                    hit_cells_this_scan.add(cell)
                    self.clear_counts[cell] = 0
                    cnt = self.hit_counts.get(cell, 0) + 1
                    self.hit_counts[cell] = cnt
                    # Immediate single-hit marking for close hazards; 3-hit filter for far noise immunity
                    thresh = 1 if (dist_from_robot < 0.85 or r < 0.70) else 3
                    if cnt >= thresh:
                        self.raw_dynamic_hits.add(cell)
                        if self.grid.add_dynamic_obstacle_world(hx, hy, inflation_r=self.dyn_inflation_r, protect_cell=protect_cell):
                            new_blocked = True
            angle += msg.angle_increment

        # Ray-clearing: remove raw dynamic hits when rays repeatedly pass freely through them
        cleared_any = False
        if self.raw_dynamic_hits:
            seen_free_cells = set()
            step_d = max(0.05, self.grid.res * 0.5)
            for r_angle, r_raw in ray_samples:
                if math.isfinite(r_raw):
                    if r_raw < 0.22:
                        continue
                    max_free = min(r_raw, 3.10) - 0.30
                elif math.isinf(r_raw) and r_raw > 0.0:
                    max_free = 3.10 - 0.30
                else:
                    continue
                if max_free <= 0.22:
                    continue
                aw = self.yaw + r_angle
                ca = math.cos(aw)
                sa = math.sin(aw)
                d = 0.22
                while d <= max_free:
                    fx = lx + d * ca
                    fy = ly + d * sa
                    if math.hypot(fx - self.x, fy - self.y) >= 0.46:
                        fc, fr = self.grid.world_to_grid(fx, fy)
                        if (fc, fr) in self.raw_dynamic_hits:
                            near_hit = any(
                                abs(fc - hc) <= 1 and abs(fr - hr) <= 1
                                for (hc, hr) in hit_cells_this_scan
                            )
                            if not near_hit:
                                seen_free_cells.add((fc, fr))
                    d += step_d

            for cell in list(self.raw_dynamic_hits):
                if cell in hit_cells_this_scan:
                    self.clear_counts[cell] = 0
                elif cell in seen_free_cells:
                    cc = self.clear_counts.get(cell, 0) + 1
                    if cc >= self.clear_thresh:
                        self.raw_dynamic_hits.discard(cell)
                        self.hit_counts.pop(cell, None)
                        self.clear_counts.pop(cell, None)
                        cleared_any = True
                    else:
                        self.clear_counts[cell] = cc

        if cleared_any:
            surviving_xy = [self.grid.grid_to_world(c, r) for (c, r) in self.raw_dynamic_hits]
            self.grid.rebuild_dynamic_obstacles(
                surviving_xy, inflation_r=self.dyn_inflation_r, protect_cell=protect_cell
            )
            self._publish_dynamic_blocked_cells()
            self.get_logger().info(
                f"[LIDAR CLEAR] Removed cleared dynamic obstacle cell(s); "
                f"{len(self.raw_dynamic_hits)} raw hit(s) remain."
            )
        elif new_blocked:
            self._publish_dynamic_blocked_cells()

        # Reactive emergency brake & short backup when an obstacle appears immediately ahead
        if (
            self.drive_phase == "DRIVE_STRAIGHT"
            and front_road_min_r < 0.65
            and front_road_hit_xy is not None
        ):
            self._stop_robot()
            brake_cell = self.grid.world_to_grid(front_road_hit_xy[0], front_road_hit_xy[1])
            self.raw_dynamic_hits.add(brake_cell)
            self.clear_counts[brake_cell] = 0
            if self.grid.add_dynamic_obstacle_world(
                front_road_hit_xy[0], front_road_hit_xy[1], inflation_r=self.dyn_inflation_r, protect_cell=protect_cell
            ):
                self._publish_dynamic_blocked_cells()
            self.drive_phase = "RECOVER_BACK"
            self.recover_start_xy = (self.x, self.y)
            self.recover_start_t = now
            self.recover_target_dist = 0.40
            self.get_logger().warn(
                f"[EMERGENCY BRAKE] Road obstacle {front_road_min_r:.2f} m ahead! "
                f"Backing up {self.recover_target_dist:.2f} m before A* replan."
            )
            return

        if self.drive_phase in ("RECOVER_BACK", "WAIT_REPLAN"):
            return

        if not self.grid.dynamic_cells or now < self.replan_cooldown_until:
            return

        # Check if remaining active path is blocked by any newly discovered cell
        path_blocked = False
        prev = (self.x, self.y)
        for wp in self.waypoints[self.wp_idx:]:
            if self.grid.is_segment_blocked(prev, wp):
                path_blocked = True
                break
            prev = wp

        if path_blocked:
            self._replan_active_goal()

    def _replan_active_goal(self):
        if self.active_goal is None:
            return
        now = self._now_s()
        self._stop_robot()
        gid = self.active_goal["id"]
        gx = self.active_goal["x"]
        gy = self.active_goal["y"]
        old_pts = [(self.x, self.y)] + list(self.waypoints[self.wp_idx:])
        self._publish_path_on(self.old_path_pub, old_pts)

        plan = self.grid.plan_astar((self.x, self.y), (gx, gy), smooth=True, use_heuristic=True)
        if not plan["waypoints"]:
            self.replan_fail_count += 1
            self.get_logger().error(
                f"[REPLAN FAILED #{self.replan_fail_count}/3] No detour found to {gid} ({gx:.2f}, {gy:.2f})!"
            )
            if self.replan_fail_count >= 3:
                self.active_goal = None
                self.waypoints = []
                self.wp_idx = 0
                self.nav_state = "IDLE"
                self.drive_phase = "ROTATE_TO_WP"
                self.replan_fail_count = 0
                self._stop_robot()
                self._publish_status("FAILED", gid, plan["compute_time_ms"], 0.0, plan["nodes_expanded"])
            else:
                self.drive_phase = "WAIT_REPLAN"
                self.replan_cooldown_until = now + 0.5
            return

        self.replan_fail_count = 0
        leg_dij = self.grid.plan_astar((self.x, self.y), (gx, gy), smooth=True, use_heuristic=False)

        self.waypoints = plan["waypoints"]
        self.wp_idx = 0
        self.drive_phase = "ROTATE_TO_WP"
        wx, wy = self.waypoints[0]
        self.seg_heading = math.atan2(wy - self.y, wx - self.x)
        self.replan_cooldown_until = now + 0.5

        self._publish_path(self.waypoints)
        self._publish_explored(plan.get("explored_cells", []))
        self._publish_dynamic_blocked_cells()

        active_pts = [(self.x, self.y)] + list(self.waypoints)
        old_len_m = sum(math.hypot(old_pts[i + 1][0] - old_pts[i][0], old_pts[i + 1][1] - old_pts[i][1]) for i in range(len(old_pts) - 1))
        alt_pts, alt_len_m = self._compute_alternate_path((self.x, self.y), (gx, gy), active_pts, plan["length_m"])
        self._publish_path_on(self.alt_path_pub, alt_pts)
        self._publish_overlay("REPLAN", gid, (gx, gy), active_pts, plan["length_m"], alt_pts, alt_len_m, old_pts, old_len_m)

        msg = String()
        msg.data = json.dumps({
            "status": "REPLANNED",
            "goal_id": gid,
            "compute_time_ms": round(plan["compute_time_ms"], 3),
            "path_length_m": round(plan["length_m"], 3),
            "raw_path_length_m": round(plan["raw_length_m"], 3),
            "nodes_expanded": plan["nodes_expanded"],
            "dijkstra_nodes_expanded": leg_dij["nodes_expanded"],
            "trigger_xy": [round(self.x, 3), round(self.y, 3)],
            "old_path": [[round(p[0], 3), round(p[1], 3)] for p in old_pts],
            "new_path": [[round(self.x, 3), round(self.y, 3)]] + [[round(p[0], 3), round(p[1], 3)] for p in self.waypoints],
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw": round(self.yaw, 4),
        })
        self.status_pub.publish(msg)
        self.get_logger().warn(
            f"[LIVE REPLAN A*] Obstacle on road to {gid}! Detour={plan['length_m']:.2f} m, "
            f"compute={plan['compute_time_ms']:.2f} ms, expanded={plan['nodes_expanded']} nodes "
            f"(Dijkstra={leg_dij['nodes_expanded']})."
        )

    def _cancel_cb(self, msg: String):
        if self.nav_state == "IDLE" and self.active_goal is None:
            return
        gid = self.active_goal["id"] if self.active_goal else "unknown"
        reason = msg.data.strip() if msg.data else "cancelled"
        self._stop_robot()
        self.active_goal = None
        self.waypoints = []
        self.wp_idx = 0
        self.nav_state = "IDLE"
        self.drive_phase = "ROTATE_TO_WP"
        self.replan_fail_count = 0
        self._publish_path_on(self.path_pub, [])
        self._publish_path_on(self.alt_path_pub, [])
        self._publish_path_on(self.old_path_pub, [])
        self._publish_overlay("CLEAR", gid, None, [], 0.0, [], None, [], None)
        self._publish_status("CANCELLED", gid)
        self.get_logger().warn(f"[NAV CANCEL] Stopped mid-way and cancelled {gid} ({reason}).")

    def _goal_cb(self, msg: PoseStamped):
        if not self.pose_received:
            self.get_logger().warn("Waiting for /odom before planning A* path.")
            return

        goal_id = msg.header.frame_id or "goal"
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        gyaw = yaw_from_quaternion(msg.pose.orientation)

        plan = self.grid.plan_astar((self.x, self.y), (gx, gy), smooth=True)
        waypoints = plan["waypoints"]
        # If blocked solely by unverified dynamic obstacle memory (e.g., robot was far away when crate was moved),
        # flush stale dynamic hits so the robot can drive over and physically re-check with live LiDAR.
        if not waypoints and self.grid.dynamic_cells:
            saved_raw = set(self.raw_dynamic_hits)
            saved_hits = dict(self.hit_counts)
            saved_dyn_grid = [row[:] for row in self.grid.dynamic_grid]
            saved_dyn_cells = set(self.grid.dynamic_cells)
            saved_grid = [row[:] for row in self.grid.grid]
            self.raw_dynamic_hits.clear()
            self.hit_counts.clear()
            self.clear_counts.clear()
            self.grid.rebuild_dynamic_obstacles([], inflation_r=self.dyn_inflation_r)
            retry_plan = self.grid.plan_astar((self.x, self.y), (gx, gy), smooth=True)
            if retry_plan["waypoints"]:
                plan = retry_plan
                waypoints = plan["waypoints"]
                self._publish_dynamic_blocked_cells()
                self.get_logger().warn(
                    f"[MEMORY CHECK] Clearing stale dynamic obstacle memory ({len(saved_raw)} raw hit(s)) "
                    f"to re-verify {goal_id} with live LiDAR."
                )
            else:
                # Static map itself is unreachable; restore state cleanly
                self.raw_dynamic_hits = saved_raw
                self.hit_counts = saved_hits
                self.grid.dynamic_grid = saved_dyn_grid
                self.grid.dynamic_cells = saved_dyn_cells
                self.grid.grid = saved_grid
        if not waypoints:
            self.get_logger().error(f"A* failed to find path to {goal_id} ({gx:.2f}, {gy:.2f})")
            self.active_goal = None
            self.waypoints = []
            self.wp_idx = 0
            self.nav_state = "IDLE"
            self.drive_phase = "ROTATE_TO_WP"
            self.replan_fail_count = 0
            self._stop_robot()
            self._publish_status("FAILED", goal_id, plan["compute_time_ms"], 0.0, plan["nodes_expanded"])
            return

        self.waypoints = waypoints
        self.wp_idx = 0
        self.active_goal = {"id": goal_id, "x": gx, "y": gy}
        self.goal_yaw = gyaw
        self.nav_state = "MOVING"
        self.drive_phase = "ROTATE_TO_WP"
        self.replan_fail_count = 0
        self.current_leg_dist_traveled = 0.0
        wx, wy = self.waypoints[0]
        self.seg_heading = math.atan2(wy - self.y, wx - self.x)

        self._publish_path(waypoints)
        self._publish_explored(plan.get("explored_cells", []))
        # Clear cancelled red route from previous leg and publish live alternate comparison route
        self._publish_path_on(self.old_path_pub, [])
        active_pts = [(self.x, self.y)] + list(waypoints)
        alt_pts, alt_len_m = self._compute_alternate_path((self.x, self.y), (gx, gy), active_pts, plan["length_m"])
        self._publish_path_on(self.alt_path_pub, alt_pts)
        self._publish_overlay("NEW_GOAL", goal_id, (gx, gy), active_pts, plan["length_m"], alt_pts, alt_len_m, [], None)
        if alt_len_m is not None:
            self.get_logger().info(f"[PATH COMPARE] {goal_id}: A*={plan['length_m']:.2f} m vs Alt={alt_len_m:.2f} m (+{alt_len_m - plan['length_m']:.2f} m)")
        self._publish_status(
            "MOVING",
            goal_id,
            plan["compute_time_ms"],
            plan["length_m"],
            plan["nodes_expanded"],
            plan["raw_length_m"],
        )
        self.get_logger().info(
            f"A* -> {goal_id}: {len(waypoints)} wps, dist={plan['length_m']:.2f} m, "
            f"compute={plan['compute_time_ms']:.2f} ms, expanded={plan['nodes_expanded']}"
        )

    def _publish_path_on(self, pub, pts):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "odom"
        for wx, wy in pts:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            path_msg.poses.append(ps)
        pub.publish(path_msg)

    def _publish_path(self, waypoints):
        self._publish_path_on(self.path_pub, [(self.x, self.y)] + list(waypoints))

    def _compute_alternate_path(self, start_xy, goal_xy, primary_pts, primary_len_m):
        """Read-only penalty-grid search for a genuinely distinct alternate route (for visual comparison only)."""
        if len(primary_pts) < 2:
            return [], None

        alt_grid = copy.copy(self.grid)
        alt_grid.soft_cost = [row[:] for row in self.grid.soft_cost]

        # Penalize the interior of the active path (away from start & goal) so A* must pick another corridor
        penalized_any = False
        for i in range(len(primary_pts) - 1):
            x0, y0 = primary_pts[i]
            x1, y1 = primary_pts[i + 1]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            steps = max(2, int(math.ceil(seg_len / (self.grid.res * 0.5))))
            for s in range(steps + 1):
                t = s / float(steps)
                px = x0 + t * (x1 - x0)
                py = y0 + t * (y1 - y0)
                if math.hypot(px - start_xy[0], py - start_xy[1]) < 1.25:
                    continue
                if math.hypot(px - goal_xy[0], py - goal_xy[1]) < 1.25:
                    continue
                c0, r0 = self.grid.world_to_grid(px, py)
                for dr in range(-2, 3):
                    nr = r0 + dr
                    if not (0 <= nr < self.grid.rows):
                        continue
                    for dc in range(-2, 3):
                        nc = c0 + dc
                        if not (0 <= nc < self.grid.cols):
                            continue
                        if math.hypot(dc * self.grid.res, dr * self.grid.res) <= 0.50:
                            alt_grid.soft_cost[nr][nc] += 12.0
                            penalized_any = True

        if not penalized_any:
            return [], None

        alt = alt_grid.plan_astar(start_xy, goal_xy, smooth=True, use_heuristic=True)
        if not alt["waypoints"]:
            return [], None

        alt_pts = [start_xy] + list(alt["waypoints"])
        # Ensure the alternate route genuinely deviates onto a different corridor (>= 1.2 m apart somewhere)
        def _pt_to_poly_dist(p, poly):
            best = float("inf")
            for j in range(len(poly) - 1):
                ax, ay = poly[j]
                bx, by = poly[j + 1]
                vx, vy = bx - ax, by - ay
                denom = vx * vx + vy * vy
                if denom < 1e-9:
                    d = math.hypot(p[0] - ax, p[1] - ay)
                else:
                    u = max(0.0, min(1.0, ((p[0] - ax) * vx + (p[1] - ay) * vy) / denom))
                    d = math.hypot(p[0] - (ax + u * vx), p[1] - (ay + u * vy))
                if d < best:
                    best = d
            return best

        max_dev = 0.0
        for i in range(len(alt_pts) - 1):
            x0, y0 = alt_pts[i]
            x1, y1 = alt_pts[i + 1]
            steps = max(2, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.5)))
            for s in range(steps + 1):
                t = s / float(steps)
                d = _pt_to_poly_dist((x0 + t * (x1 - x0), y0 + t * (y1 - y0)), primary_pts)
                if d > max_dev:
                    max_dev = d

        if max_dev < 1.20 or alt["length_m"] > max(primary_len_m * 3.0, 55.0):
            return [], None
        return alt_pts, float(alt["length_m"])

    def _publish_overlay(self, event, goal_id, goal_xy, active_pts, active_len_m, alt_pts, alt_len_m, old_pts, old_len_m):
        payload = {
            "event": event,
            "goal_id": goal_id,
            "goal_xy": ([round(float(goal_xy[0]), 3), round(float(goal_xy[1]), 3)] if goal_xy else None),
            "active_path": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in active_pts],
            "active_len_m": round(float(active_len_m), 3),
            "alt_path": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in alt_pts],
            "alt_len_m": (round(float(alt_len_m), 3) if alt_len_m is not None else None),
            "old_path": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in old_pts],
            "old_len_m": (round(float(old_len_m), 3) if old_len_m is not None else None),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.overlay_pub.publish(msg)

    def _publish_explored(self, explored_cells):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        clr = Marker()
        clr.header.frame_id = "odom"
        clr.header.stamp = now
        clr.ns = "astar_explored"
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)

        if explored_cells:
            m = Marker()
            m.header.frame_id = "odom"
            m.header.stamp = now
            m.ns = "astar_explored"
            m.id = 1
            m.type = Marker.CUBE_LIST
            m.action = Marker.ADD
            m.scale.x = self.grid.res * 0.85
            m.scale.y = self.grid.res * 0.85
            m.scale.z = 0.015
            m.color = ColorRGBA(r=0.0, g=0.82, b=0.95, a=0.32)
            for ex, ey in explored_cells:
                m.points.append(Point(x=float(ex), y=float(ey), z=0.018))
            ma.markers.append(m)
        self.explored_pub.publish(ma)

    def _publish_dynamic_blocked_cells(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        clr = Marker()
        clr.header.frame_id = "odom"
        clr.header.stamp = now
        clr.ns = "dyn_blocked"
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)

        if self.grid.dynamic_cells:
            m = Marker()
            m.header.frame_id = "odom"
            m.header.stamp = now
            m.ns = "dyn_blocked"
            m.id = 1
            m.type = Marker.CUBE_LIST
            m.action = Marker.ADD
            m.scale.x = self.grid.res * 0.90
            m.scale.y = self.grid.res * 0.90
            m.scale.z = 0.06
            m.color = ColorRGBA(r=0.95, g=0.10, b=0.65, a=0.65)
            for c, r in self.grid.dynamic_cells:
                wx, wy = self.grid.grid_to_world(c, r)
                m.points.append(Point(x=float(wx), y=float(wy), z=0.03))
            ma.markers.append(m)
        self.dyn_cells_pub.publish(ma)

    def _publish_status(self, status, goal_id, compute_ms=0.0, dist_m=0.0, expanded=0, raw_dist_m=0.0, actual_leg_dist_m=None):
        payload = {
            "status": status,
            "goal_id": goal_id,
            "compute_time_ms": round(compute_ms, 3),
            "path_length_m": round(dist_m, 3),
            "raw_path_length_m": round(raw_dist_m, 3),
            "nodes_expanded": expanded,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw": round(self.yaw, 4),
        }
        if actual_leg_dist_m is not None:
            payload["actual_leg_dist_m"] = round(actual_leg_dist_m, 3)
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def _stop_robot(self):
        self.cmd_pub.publish(Twist())

    def _advance_waypoint(self):
        self.wp_idx += 1
        if self.wp_idx >= len(self.waypoints):
            self.drive_phase = "ALIGN_GOAL_YAW"
            self._stop_robot()
        else:
            wx, wy = self.waypoints[self.wp_idx]
            self.seg_heading = math.atan2(wy - self.y, wx - self.x)
            self.drive_phase = "ROTATE_TO_WP"

    def _control_loop(self):
        if not self.pose_received or self.nav_state != "MOVING":
            return

        now = self._now_s()
        twist = Twist()

        if self.drive_phase == "RECOVER_BACK":
            moved = math.hypot(self.x - self.recover_start_xy[0], self.y - self.recover_start_xy[1]) if self.recover_start_xy else 0.0
            elapsed = now - self.recover_start_t
            if moved >= self.recover_target_dist or elapsed >= 1.8:
                self._stop_robot()
                self._replan_active_goal()
                return
            twist.linear.x = -0.25
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            return

        if self.drive_phase == "WAIT_REPLAN":
            self._stop_robot()
            if now >= self.replan_cooldown_until:
                self._replan_active_goal()
            return

        if self.drive_phase == "ALIGN_GOAL_YAW" or self.wp_idx >= len(self.waypoints):
            yaw_err = normalize_angle(self.goal_yaw - self.yaw)
            gid = self.active_goal["id"] if self.active_goal else "goal"
            # Dual-arm robot is axially symmetric at tree stops; avoid pointless 180-deg spins
            if gid.startswith("STOP_"):
                alt_err = normalize_angle(self.goal_yaw + math.pi - self.yaw)
                if abs(alt_err) < abs(yaw_err):
                    yaw_err = alt_err
            if abs(yaw_err) < 0.012:
                self._stop_robot()
                self.nav_state = "IDLE"
                self.active_goal = None
                self._publish_status("ARRIVED", gid, actual_leg_dist_m=self.current_leg_dist_traveled)
                self._publish_path_on(self.path_pub, [])
                self._publish_path_on(self.alt_path_pub, [])
                self._publish_path_on(self.old_path_pub, [])
                self._publish_overlay("CLEAR", gid, None, [], 0.0, [], None, [], None)
                return
            omega = max(-1.1, min(1.1, 2.0 * yaw_err))
            if abs(omega) < 0.10:
                omega = math.copysign(0.10, yaw_err)
            twist.angular.z = omega
            self.cmd_pub.publish(twist)
            return

        tx, ty = self.waypoints[self.wp_idx]
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)
        is_last = (self.wp_idx == len(self.waypoints) - 1)

        # Along-track projection onto locked segment heading prevents overshoot spin
        along_err = math.cos(self.seg_heading) * dx + math.sin(self.seg_heading) * dy

        if is_last:
            if dist < 0.015 or (dist < 0.035 and along_err <= 0.008):
                self._advance_waypoint()
                return
        else:
            if dist < 0.12 or (dist < 0.25 and along_err <= 0.04):
                self._advance_waypoint()
                return

        alpha = normalize_angle(math.atan2(dy, dx) - self.yaw)

        if self.drive_phase == "ROTATE_TO_WP":
            if abs(alpha) < 0.07:
                self.seg_heading = math.atan2(dy, dx)
                self.drive_phase = "DRIVE_STRAIGHT"
            else:
                twist.linear.x = 0.0
                omega = max(-1.35, min(1.35, 2.2 * alpha))
                if abs(omega) < 0.14:
                    omega = math.copysign(0.14, alpha)
                twist.angular.z = omega
                self.cmd_pub.publish(twist)
                return

        # DRIVE_STRAIGHT with hysteresis against small noise
        if abs(alpha) > 0.65 and dist > 0.25:
            self.drive_phase = "ROTATE_TO_WP"
            self._stop_robot()
            return

        if dist < 0.55:
            v = max(0.06, min(0.85, 1.4 * dist))
        else:
            v = 0.85
        twist.linear.x = v * max(0.3, math.cos(alpha))
        twist.angular.z = max(-0.85, min(0.85, 1.8 * alpha))
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = AStarNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
