#!/usr/bin/env python3
"""
Node Navigasi A* (Orthogonal Road-Centered 0.25m C-space)
& Zero-Spin Road-Following State Machine Controller (ROTATE_TO_WP -> DRIVE_STRAIGHT -> ALIGN_GOAL_YAW).
"""

import json
import math
import os

import yaml
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String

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
        self.status_pub = self.create_publisher(String, "/nav_status", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(PoseStamped, "/nav_goal", self._goal_cb, 10)

        self.ctrl_timer = self.create_timer(0.05, self._control_loop)  # 20 Hz
        self.get_logger().info(
            f"astar_nav ready ({self.grid.cols}x{self.grid.rows} orthogonal road C-space @ {self.grid.res} m/cell)."
        )

    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose_received = True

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
        if not waypoints:
            self.get_logger().error(f"A* failed to find path to {goal_id} ({gx:.2f}, {gy:.2f})")
            self._publish_status("FAILED", goal_id, plan["compute_time_ms"], 0.0, plan["nodes_expanded"])
            return

        self.waypoints = waypoints
        self.wp_idx = 0
        self.active_goal = {"id": goal_id, "x": gx, "y": gy}
        self.goal_yaw = gyaw
        self.nav_state = "MOVING"
        self.drive_phase = "ROTATE_TO_WP"
        wx, wy = self.waypoints[0]
        self.seg_heading = math.atan2(wy - self.y, wx - self.x)

        self._publish_path(waypoints)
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

    def _publish_path(self, waypoints):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "odom"

        p0 = PoseStamped()
        p0.header = path_msg.header
        p0.pose.position.x = self.x
        p0.pose.position.y = self.y
        path_msg.poses.append(p0)

        for wx, wy in waypoints:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)

    def _publish_status(self, status, goal_id, compute_ms=0.0, dist_m=0.0, expanded=0, raw_dist_m=0.0):
        msg = String()
        msg.data = json.dumps({
            "status": status,
            "goal_id": goal_id,
            "compute_time_ms": round(compute_ms, 3),
            "path_length_m": round(dist_m, 3),
            "raw_path_length_m": round(raw_dist_m, 3),
            "nodes_expanded": expanded,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw": round(self.yaw, 4),
        })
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

        twist = Twist()

        if self.drive_phase == "ALIGN_GOAL_YAW" or self.wp_idx >= len(self.waypoints):
            yaw_err = normalize_angle(self.goal_yaw - self.yaw)
            gid = self.active_goal["id"] if self.active_goal else "goal"
            # Dual-arm robot is axially symmetric at tree stops; avoid pointless 180-deg spins
            if gid.startswith("STOP_"):
                alt_err = normalize_angle(self.goal_yaw + math.pi - self.yaw)
                if abs(alt_err) < abs(yaw_err):
                    yaw_err = alt_err
            if abs(yaw_err) < 0.025:
                self._stop_robot()
                self.nav_state = "IDLE"
                self.active_goal = None
                self._publish_status("ARRIVED", gid)
                return
            omega = max(-1.1, min(1.1, 2.0 * yaw_err))
            if abs(omega) < 0.14:
                omega = math.copysign(0.14, yaw_err)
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
            if dist < 0.025 or (dist < 0.08 and along_err <= 0.015):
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
                omega = max(-1.2, min(1.2, 2.1 * alpha))
                if abs(omega) < 0.16:
                    omega = math.copysign(0.16, alpha)
                twist.angular.z = omega
                self.cmd_pub.publish(twist)
                return

        # DRIVE_STRAIGHT with hysteresis against small noise
        if abs(alpha) > 0.65 and dist > 0.25:
            self.drive_phase = "ROTATE_TO_WP"
            self._stop_robot()
            return

        if dist < 0.45:
            v = max(0.10, min(0.72, 1.4 * dist))
        else:
            v = 0.72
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
        node._stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
