#!/usr/bin/env python3
"""
Node Kendali Dual-Arm Manipulator 2-DoF (Inverse Kinematics ke Zona Akar)
Mengarahkan ujung nozzle ke bawah tajuk pada radius zona akar (0.52-0.78 m)
dengan verifikasi FK, manipulability |J|, footprint semprot 60 deg, dan jarak aman batang.
"""

import json
import math
import os

import yaml
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from orchard_core import fk_2dof, manipulability_2dof, solve_2dof_ik


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class DualArmIK(Node):
    STOW_THETA1 = 1.45
    STOW_THETA2 = 2.40
    JOINT_NAMES = [
        "left_shoulder_joint",
        "left_elbow_joint",
        "right_shoulder_joint",
        "right_elbow_joint",
    ]
    SPRAY_HALF_ANGLE_RAD = math.radians(30.0)  # 60 deg full flat-fan cone

    def __init__(self):
        super().__init__("dual_arm_ik")

        default_map = os.path.join(
            get_package_share_directory("dual_arm_orchard"),
            "config",
            "orchard_map.yaml",
        )
        self.declare_parameter("map_file", default_map)
        map_file = self.get_parameter("map_file").get_parameter_value().string_value

        with open(map_file, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        robot_cfg = self.cfg["robot"]
        self.shoulder_y = float(robot_cfg["shoulder_y_offset"])
        self.shoulder_z = float(robot_cfg["shoulder_z_height"])
        self.L1 = float(robot_cfg["link1_length"])
        self.L2 = float(robot_cfg["link2_length"])

        self.trees = {t["id"]: t for t in self.cfg["trees"]}
        self.x = float(robot_cfg["start_pose"]["x"])
        self.y = float(robot_cfg["start_pose"]["y"])
        self.yaw = float(robot_cfg["start_pose"]["yaw"])

        self.current_joints = [
            self.STOW_THETA1,
            self.STOW_THETA2,
            self.STOW_THETA1,
            self.STOW_THETA2,
        ]
        self.active_spray_points = []
        self.deploy_timer = None

        self.traj_pub = self.create_publisher(JointTrajectory, "/set_joint_trajectory", 10)
        self.joint_cmd_pub = self.create_publisher(JointState, "/joint_states_cmd", 10)
        self.status_pub = self.create_publisher(String, "/arm_status", 10)
        self.spray_pub = self.create_publisher(MarkerArray, "/spray_markers", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(String, "/arm_command", self._cmd_cb, 10)

        self.marker_timer = self.create_timer(0.2, self._publish_spray_markers)
        self.init_stow_timer = self.create_timer(1.0, self._initial_stow_once)
        self._did_init_stow = False

        self.get_logger().info(
            f"dual_arm_ik ready (L1={self.L1:.2f} m, L2={self.L2:.2f} m, shoulder_z={self.shoulder_z:.2f} m)."
        )

    def _initial_stow_once(self):
        if not self._did_init_stow:
            self._send_joint_targets(self.current_joints, duration_s=0.5)
            self._did_init_stow = True
            self.init_stow_timer.cancel()

    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def _nozzle_world_pose(self, side: str, theta1: float, theta2: float):
        r, dz = fk_2dof(theta1, theta2, self.L1, self.L2)
        sign = 1.0 if side == "left" else -1.0
        y_local = sign * (self.shoulder_y + r)
        z_world = self.shoulder_z + dz
        x_world = self.x - math.sin(self.yaw) * y_local
        y_world = self.y + math.cos(self.yaw) * y_local
        return (x_world, y_world, z_world)

    def _send_joint_targets(self, targets, duration_s=1.0):
        # 1) Gazebo JointTrajectory (base_footprint is lumped SDF root link)
        traj = JointTrajectory()
        traj.header.frame_id = "base_footprint"
        traj.joint_names = list(self.JOINT_NAMES)

        steps = 6
        start = list(self.current_joints)
        for i in range(1, steps + 1):
            alpha = i / float(steps)
            pt = JointTrajectoryPoint()
            pt.positions = [
                start[j] + alpha * (targets[j] - start[j]) for j in range(4)
            ]
            t_sec = alpha * duration_s
            sec = int(t_sec)
            nsec = int((t_sec - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nsec)
            traj.points.append(pt)
        self.traj_pub.publish(traj)

        # 2) RViz kinematic bridge joint command
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.JOINT_NAMES)
        js.position = [float(v) for v in targets]
        self.joint_cmd_pub.publish(js)

        self.current_joints = list(targets)

    def _cmd_cb(self, msg: String):
        data = json.loads(msg.data)
        cmd = data.get("cmd", "")

        if self.deploy_timer is not None:
            self.deploy_timer.cancel()
            self.deploy_timer = None

        if cmd == "STOW":
            self.active_spray_points = []
            self._publish_spray_markers()
            targets = [
                self.STOW_THETA1,
                self.STOW_THETA2,
                self.STOW_THETA1,
                self.STOW_THETA2,
            ]
            self._send_joint_targets(targets, duration_s=0.9)
            self._finish_after(1.0, "STOWED", [])
            return

        if cmd == "DEPLOY_SPRAY":
            tree_ids = data.get("tree_ids", [])
            targets = [
                self.STOW_THETA1,
                self.STOW_THETA2,
                self.STOW_THETA1,
                self.STOW_THETA2,
            ]
            results = []
            spray_markers = []

            for tid in tree_ids:
                tree = self.trees[tid]
                tx, ty = float(tree["x"]), float(tree["y"])
                root_r = float(tree["root_radius_m"])
                spray_z = float(tree["nozzle_z_m"])
                height_m = float(tree["height_m"])

                dx_w = tx - self.x
                dy_w = ty - self.y
                dy_body = -math.sin(self.yaw) * dx_w + math.cos(self.yaw) * dy_w
                side = "left" if dy_body >= 0.0 else "right"

                dist_trunk = math.hypot(dx_w, dy_w)
                ux = dx_w / max(dist_trunk, 1e-6)
                uy = dy_w / max(dist_trunk, 1e-6)
                target_world_x = tx - ux * root_r
                target_world_y = ty - uy * root_r
                target_world_z = spray_z

                target_lat_body = abs(
                    -math.sin(self.yaw) * (target_world_x - self.x)
                    + math.cos(self.yaw) * (target_world_y - self.y)
                )
                r_shoulder = target_lat_body - self.shoulder_y
                dz_shoulder = target_world_z - self.shoulder_z

                theta1, theta2 = solve_2dof_ik(r_shoulder, dz_shoulder, self.L1, self.L2)
                nx, ny, nz = self._nozzle_world_pose(side, theta1, theta2)

                err_m = math.hypot(
                    math.hypot(nx - target_world_x, ny - target_world_y),
                    nz - target_world_z,
                )
                cone_r = max(0.05, nz * math.tan(self.SPRAY_HALF_ANGLE_RAD))
                # Distance from wetted root footprint edge to trunk surface (r_trunk = 0.08 m)
                trunk_dry_clearance_m = math.hypot(nx - tx, ny - ty) - 0.08 - cone_r
                w_manip = manipulability_2dof(theta2, self.L1, self.L2)

                if side == "left":
                    targets[0] = theta1
                    targets[1] = theta2
                else:
                    targets[2] = theta1
                    targets[3] = theta2

                spray_markers.append({
                    "id": tid,
                    "nozzle": (nx, ny, nz),
                    "ground": (nx, ny, 0.015),
                    "cone_r": cone_r,
                })

                results.append({
                    "tree_id": tid,
                    "side": side,
                    "height_m": height_m,
                    "root_radius_m": root_r,
                    "nozzle_z_m": spray_z,
                    "theta1_deg": round(math.degrees(theta1), 2),
                    "theta2_deg": round(math.degrees(theta2), 2),
                    "manipulability_w": round(w_manip, 4),
                    "nozzle_error_cm": round(err_m * 100.0, 3),
                    "spray_footprint_r_cm": round(cone_r * 100.0, 2),
                    "trunk_clearance_m": round(trunk_dry_clearance_m, 3),
                })

            self._send_joint_targets(targets, duration_s=1.0)
            self._finish_after(1.1, "SPRAYING", results, spray_markers)

    def _finish_after(self, delay_s, status_str, results, spray_markers=None):
        def _cb():
            if self.deploy_timer is not None:
                self.deploy_timer.cancel()
                self.deploy_timer = None
            if spray_markers is not None:
                self.active_spray_points = spray_markers
                self._publish_spray_markers()
            out = String()
            out.data = json.dumps({"status": status_str, "results": results})
            self.status_pub.publish(out)

        self.deploy_timer = self.create_timer(delay_s, _cb)

    def _publish_spray_markers(self):
        ma = MarkerArray()
        clear = Marker()
        clear.header.frame_id = "odom"
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.ns = "spray"
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)

        for idx, sp in enumerate(self.active_spray_points):
            nx, ny, nz = sp["nozzle"]
            gx, gy, gz = sp["ground"]
            cone_r = sp["cone_r"]

            # Water jet cone from low nozzle down to ground root zone
            m = Marker()
            m.header.frame_id = "odom"
            m.header.stamp = clear.header.stamp
            m.ns = "spray"
            m.id = idx + 1
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.points = [Point(x=nx, y=ny, z=nz), Point(x=gx, y=gy, z=gz)]
            m.scale.x = 0.035
            m.scale.y = cone_r * 1.4
            m.scale.z = 0.08
            m.color = ColorRGBA(r=0.0, g=0.80, b=1.0, a=0.85)
            ma.markers.append(m)

            # Wet root-zone footprint disc on ground
            disc = Marker()
            disc.header.frame_id = "odom"
            disc.header.stamp = clear.header.stamp
            disc.ns = "spray"
            disc.id = idx + 100
            disc.type = Marker.CYLINDER
            disc.action = Marker.ADD
            disc.pose.position.x = gx
            disc.pose.position.y = gy
            disc.pose.position.z = 0.012
            disc.scale.x = cone_r * 2.0
            disc.scale.y = cone_r * 2.0
            disc.scale.z = 0.02
            disc.color = ColorRGBA(r=0.05, g=0.65, b=1.0, a=0.70)
            ma.markers.append(disc)

        self.spray_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DualArmIK()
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
