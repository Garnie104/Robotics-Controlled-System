#!/usr/bin/env python3
"""
Lightweight Kinematic Robot Simulator Bridge (for RViz-only / headless mode).
Integrates /cmd_vel -> /odom + TF (odom -> base_footprint) and mirrors
/joint_states_cmd -> /joint_states so RViz2 & all ROS nodes run identically
without needing Gazebo physics.
"""

import math
import os

import yaml
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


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

        self.arm_names = [
            "left_shoulder_joint",
            "left_elbow_joint",
            "right_shoulder_joint",
            "right_elbow_joint",
        ]
        self.arm_pos = [1.45, 2.40, 1.45, 2.40]
        self.target_arm_pos = list(self.arm_pos)

        self.odom_pub = self.create_publisher(Odometry, "/odom", 20)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self.create_subscription(JointState, "/joint_states_cmd", self._joint_cmd_cb, 10)

        self.dt = 0.02  # 50 Hz
        self.create_timer(self.dt, self._step)
        self.get_logger().info("sim_kinematic_bridge running at 50 Hz.")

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
        for i in range(4):
            self.arm_pos[i] += 0.15 * (self.target_arm_pos[i] - self.arm_pos[i])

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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
