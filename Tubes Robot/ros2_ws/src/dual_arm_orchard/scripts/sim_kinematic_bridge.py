#!/usr/bin/env python3
"""
Lightweight Kinematic Robot Simulator Bridge (for RViz-only / headless mode).
Integrates /cmd_vel -> /odom + TF (odom -> base_footprint) and mirrors
/joint_states_cmd -> /joint_states so RViz2 & all ROS nodes run identically
without needing Gazebo physics.
"""

import json
import math
import os

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def ray_aabb_dist(ox, oy, dx, dy, xmin, ymin, xmax, ymax, max_r):
    """Exact 2D slab ray-AABB intersection returning nearest positive distance <= max_r."""
    tmin = 0.0
    tmax = max_r
    if abs(dx) < 1e-9:
        if ox < xmin or ox > xmax:
            return None
    else:
        inv_d = 1.0 / dx
        t1 = (xmin - ox) * inv_d
        t2 = (xmax - ox) * inv_d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin = max(tmin, t1)
        tmax = min(tmax, t2)
        if tmin > tmax:
            return None
    if abs(dy) < 1e-9:
        if oy < ymin or oy > ymax:
            return None
    else:
        inv_d = 1.0 / dy
        t1 = (ymin - oy) * inv_d
        t2 = (ymax - oy) * inv_d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin = max(tmin, t1)
        tmax = min(tmax, t2)
        if tmin > tmax:
            return None
    return tmin if tmin >= 0.0 else None


class SimKinematicBridge(Node):
    def __init__(self):
        super().__init__("sim_kinematic_bridge")

        default_map = os.path.join(
            get_package_share_directory("dual_arm_orchard"),
            "config",
            "orchard_map.yaml",
        )
        self.declare_parameter("map_file", default_map)
        map_file = self.get_parameter("map_file").get_parameter_value().string_value
        with open(map_file, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        start = cfg["robot"]["start_pose"]
        self.x = float(start["x"])
        self.y = float(start["y"])
        self.yaw = float(start["yaw"])
        self.v = 0.0
        self.omega = 0.0
        self.left_wheel_pos = 0.0
        self.right_wheel_pos = 0.0

        stow_wrist = math.atan2(math.sin(-(1.50 + 2.78)), math.cos(-(1.50 + 2.78)))
        self.arm_names = [
            "left_shoulder_joint",
            "left_elbow_joint",
            "left_nozzle_joint",
            "right_shoulder_joint",
            "right_elbow_joint",
            "right_nozzle_joint",
        ]
        self.arm_pos = [1.50, 2.78, stow_wrist, 1.50, 2.78, stow_wrist]
        self.target_arm_pos = list(self.arm_pos)

        self.odom_pub = self.create_publisher(Odometry, "/odom", 20)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Static obstacle/wall AABBs for synthetic 2D LiDAR raycast (only tall walls & obs_, matching Gazebo ray hit height z=0.28m)
        self.static_boxes = []
        for reg in cfg.get("blocked_regions", []):
            name = str(reg.get("name", ""))
            if name.startswith("obs_") or name.startswith("wall_"):
                self.static_boxes.append((
                    float(reg["x_min"]), float(reg["y_min"]),
                    float(reg["x_max"]), float(reg["y_max"]),
                ))
        self.dynamic_boxes = []

        dyn_qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/dynamic_obstacles", self._dyn_obs_cb, dyn_qos)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self.create_subscription(JointState, "/joint_states_cmd", self._joint_cmd_cb, 10)

        self.dt = 0.02  # 50 Hz
        self.create_timer(self.dt, self._step)
        self.create_timer(0.10, self._publish_scan)  # 10 Hz LiDAR
        self.get_logger().info("sim_kinematic_bridge running at 50 Hz (synthetic /scan at 10 Hz).")

    def _dyn_obs_cb(self, msg: String):
        try:
            items = json.loads(msg.data)
            self.dynamic_boxes = [
                (float(o["x_min"]), float(o["y_min"]), float(o["x_max"]), float(o["y_max"]))
                for o in items
            ]
        except Exception as exc:
            self.get_logger().warn(f"Invalid /dynamic_obstacles JSON: {exc}")

    def _publish_scan(self):
        n_rays = 121
        ang_min = -2.0944
        ang_max = 2.0944
        r_min = 0.22
        r_max = 4.50
        ang_inc = (ang_max - ang_min) / float(n_rays - 1)

        lx = self.x + 0.34 * math.cos(self.yaw)
        ly = self.y + 0.34 * math.sin(self.yaw)
        boxes = self.static_boxes + self.dynamic_boxes

        ranges = []
        for i in range(n_rays):
            a_local = ang_min + i * ang_inc
            a_world = self.yaw + a_local
            dx = math.cos(a_world)
            dy = math.sin(a_world)
            best = r_max + 1.0
            for xmin, ymin, xmax, ymax in boxes:
                d = ray_aabb_dist(lx, ly, dx, dy, xmin, ymin, xmax, ymax, r_max)
                if d is not None and d < best:
                    best = d
            if r_min <= best <= r_max:
                ranges.append(float(best))
            else:
                ranges.append(float("inf"))

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "lidar_link"
        scan.angle_min = ang_min
        scan.angle_max = ang_max
        scan.angle_increment = ang_inc
        scan.range_min = r_min
        scan.range_max = r_max
        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def _cmd_vel_cb(self, msg: Twist):
        self.v = msg.linear.x
        self.omega = msg.angular.z

    def _joint_cmd_cb(self, msg: JointState):
        name_to_idx = {n: i for i, n in enumerate(self.arm_names)}
        for i, n in enumerate(msg.name):
            if n in name_to_idx and i < len(msg.position):
                self.target_arm_pos[name_to_idx[n]] = msg.position[i]

    def _step(self):
        self.yaw += self.omega * self.dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt

        # Wheel kinematics (r = 0.11 m, sep = 0.54 m)
        v_l = self.v - self.omega * 0.27
        v_r = self.v + self.omega * 0.27
        self.left_wheel_pos += (v_l / 0.11) * self.dt
        self.right_wheel_pos += (v_r / 0.11) * self.dt

        # Smooth first-order arm motion
        for i in range(len(self.arm_pos)):
            self.arm_pos[i] += 0.25 * (self.target_arm_pos[i] - self.arm_pos[i])

        now = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = "odom"
        od.child_frame_id = "base_footprint"
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw
        od.twist.twist.linear.x = self.v
        od.twist.twist.angular.z = self.omega
        self.odom_pub.publish(od)

        js = JointState()
        js.header.stamp = now
        js.name = self.arm_names + ["left_wheel_joint", "right_wheel_joint"]
        js.position = self.arm_pos + [self.left_wheel_pos, self.right_wheel_pos]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = SimKinematicBridge()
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
