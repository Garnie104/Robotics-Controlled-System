#!/usr/bin/env python3
"""
Node Kendali Dual-Arm Manipulator 2-DoF + Passive/Coupled Leveling Nozzle Wrist
(Inverse Kinematics ke Zona Akar dengan Umpan Balik /joint_states Aktual).
Mengarahkan ujung nozzle ke bawah tajuk pada radius zona akar (0.52-0.78 m),
menunggu sendi benar-benar tiba di target pada /joint_states sebelum menyemprot,
dan menghitung galat FK aktual serta jarak kering aman batang.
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


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class DualArmIK(Node):
    # Non-crossing stow pose: tips stay 18.6 cm apart and 5 cm above 60 L tank
    STOW_THETA1 = 1.50
    STOW_THETA2 = 2.78
    STOW_WRIST = normalize_angle(-(STOW_THETA1 + STOW_THETA2))
    JOINT_NAMES = [
        "left_shoulder_joint",
        "left_elbow_joint",
        "left_nozzle_joint",
        "right_shoulder_joint",
        "right_elbow_joint",
        "right_nozzle_joint",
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

        self.stow_targets = [
            self.STOW_THETA1,
            self.STOW_THETA2,
            self.STOW_WRIST,
            self.STOW_THETA1,
            self.STOW_THETA2,
            self.STOW_WRIST,
        ]
        self.current_joints = list(self.stow_targets)
        self.actual_joints = {}
        self.active_spray_points = []
        self.pending_action = None

        self.traj_pub = self.create_publisher(JointTrajectory, "/set_joint_trajectory", 10)
        self.joint_cmd_pub = self.create_publisher(JointState, "/joint_states_cmd", 10)
        self.status_pub = self.create_publisher(String, "/arm_status", 10)
        self.spray_pub = self.create_publisher(MarkerArray, "/spray_markers", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(JointState, "/joint_states", self._joint_states_cb, 20)
        self.create_subscription(String, "/arm_command", self._cmd_cb, 10)

        self.marker_timer = self.create_timer(0.2, self._publish_spray_markers)
        self.wait_timer = self.create_timer(0.05, self._wait_joints_tick)  # 20 Hz settlement check
        self.init_stow_timer = self.create_timer(0.5, self._initial_stow_once)
        self._did_init_stow = False

        self.get_logger().info(
            f"dual_arm_ik ready (L1={self.L1:.2f} m, L2={self.L2:.2f} m, shoulder_z={self.shoulder_z:.2f} m, "
            f"6-joint leveling wrist + /joint_states sync ON)."
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _initial_stow_once(self):
        if self._did_init_stow:
            return
        if self._now_s() <= 0.0:
            return
        if self.traj_pub.get_subscription_count() == 0 and self.joint_cmd_pub.get_subscription_count() == 0:
            return
        start_pos = [self.actual_joints.get(n, 0.0) for n in self.JOINT_NAMES]
        self._send_joint_targets(self.stow_targets, duration_s=0.6, start_override=start_pos)
        self._did_init_stow = True
        self.init_stow_timer.cancel()

    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def _joint_states_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self.actual_joints[name] = float(pos)

    def _nozzle_world_pose(self, side: str, theta1: float, theta2: float):
        r, dz = fk_2dof(theta1, theta2, self.L1, self.L2)
        sign = 1.0 if side == "left" else -1.0
        y_local = sign * (self.shoulder_y + r)
        z_world = self.shoulder_z + dz
        x_world = self.x - math.sin(self.yaw) * y_local
        y_world = self.y + math.cos(self.yaw) * y_local
        return (x_world, y_world, z_world)

    def _send_joint_targets(self, targets, duration_s=0.8, start_override=None):
        # 1) Gazebo JointTrajectory: plugin interprets each point's time_from_start as per-step DELTA
        traj = JointTrajectory()
        traj.header.frame_id = "base_footprint"
        traj.joint_names = list(self.JOINT_NAMES)

        steps = 4
        step_dt = float(duration_s) / float(steps)
        sec = int(step_dt)
        nsec = int(round((step_dt - sec) * 1e9))
        if start_override is not None:
            start = list(start_override)
        elif all(n in self.actual_joints for n in self.JOINT_NAMES):
            start = [self.actual_joints[n] for n in self.JOINT_NAMES]
        else:
            start = list(self.current_joints)

        for i in range(1, steps + 1):
            alpha = i / float(steps)
            pt = JointTrajectoryPoint()
            pt.positions = [
                float(start[j] + alpha * (targets[j] - start[j])) for j in range(len(self.JOINT_NAMES))
            ]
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

        if cmd == "STOW":
            self.active_spray_points = []
            self._publish_spray_markers()
            self._send_joint_targets(self.stow_targets, duration_s=0.8)
            self.pending_action = {
                "status": "STOWED",
                "targets": list(self.stow_targets),
                "start_t": self._now_s(),
                "timeout_s": 3.0,
                "tree_specs": [],
            }
            return

        if cmd == "DEPLOY_SPRAY":
            tree_ids = data.get("tree_ids", [])
            targets = list(self.stow_targets)
            tree_specs = []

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
                theta_wrist = normalize_angle(-(theta1 + theta2))

                if side == "left":
                    targets[0] = theta1
                    targets[1] = theta2
                    targets[2] = theta_wrist
                else:
                    targets[3] = theta1
                    targets[4] = theta2
                    targets[5] = theta_wrist

                tree_specs.append({
                    "tree_id": tid,
                    "side": side,
                    "tx": tx,
                    "ty": ty,
                    "height_m": height_m,
                    "root_radius_m": root_r,
                    "nozzle_z_m": spray_z,
                    "target_world": (target_world_x, target_world_y, target_world_z),
                    "cmd_theta1": theta1,
                    "cmd_theta2": theta2,
                    "cmd_wrist": theta_wrist,
                })

            self._send_joint_targets(targets, duration_s=0.8)
            self.pending_action = {
                "status": "SPRAYING",
                "targets": targets,
                "start_t": self._now_s(),
                "timeout_s": 3.0,
                "tree_specs": tree_specs,
            }

    def _joints_settled(self, targets) -> bool:
        if not all(n in self.actual_joints for n in self.JOINT_NAMES):
            return False
        for i, name in enumerate(self.JOINT_NAMES):
            # Wrapped angular error (handles wrist +/-pi wraparound cleanly)
            err = abs(normalize_angle(self.actual_joints[name] - targets[i]))
            tol = 0.05 if "nozzle" in name else 0.020
            if err > tol:
                return False
        return True

    def _wait_joints_tick(self):
        if self.pending_action is None:
            return
        pa = self.pending_action
        elapsed = self._now_s() - pa["start_t"]
        settled = self._joints_settled(pa["targets"])
        # Wait at least 0.15 s so simulator processes the command before reading actual_joints
        if (settled and elapsed >= 0.15) or (elapsed >= pa["timeout_s"]):
            if not settled:
                self.get_logger().warn(
                    f"Arm action {pa['status']} timed out after {elapsed:.2f} s; reporting actual /joint_states."
                )
            self.pending_action = None
            if pa["status"] == "SPRAYING":
                results = []
                spray_markers = []
                for sp in pa["tree_specs"]:
                    side = sp["side"]
                    sh_name = f"{side}_shoulder_joint"
                    el_name = f"{side}_elbow_joint"
                    wr_name = f"{side}_nozzle_joint"
                    act_t1 = self.actual_joints.get(sh_name, sp["cmd_theta1"])
                    act_t2 = self.actual_joints.get(el_name, sp["cmd_theta2"])
                    act_tw = self.actual_joints.get(wr_name, sp["cmd_wrist"])
                    nx, ny, nz = self._nozzle_world_pose(side, act_t1, act_t2)
                    twx, twy, twz = sp["target_world"]

                    err_m = math.hypot(math.hypot(nx - twx, ny - twy), nz - twz)
                    cone_r = max(0.05, nz * math.tan(self.SPRAY_HALF_ANGLE_RAD))
                    trunk_dry_clearance_m = math.hypot(nx - sp["tx"], ny - sp["ty"]) - 0.08 - cone_r
                    w_manip = manipulability_2dof(act_t2, self.L1, self.L2)
                    nozzle_tilt_deg = abs(math.degrees(normalize_angle(act_t1 + act_t2 + act_tw)))

                    spray_markers.append({
                        "id": sp["tree_id"],
                        "nozzle": (nx, ny, nz),
                        "ground": (nx, ny, 0.015),
                        "cone_r": cone_r,
                    })
                    results.append({
                        "tree_id": sp["tree_id"],
                        "side": side,
                        "height_m": sp["height_m"],
                        "root_radius_m": sp["root_radius_m"],
                        "nozzle_z_m": round(nz, 3),
                        "theta1_deg": round(math.degrees(act_t1), 2),
                        "theta2_deg": round(math.degrees(act_t2), 2),
                        "wrist_tilt_deg": round(nozzle_tilt_deg, 2),
                        "manipulability_w": round(w_manip, 4),
                        "nozzle_error_cm": round(err_m * 100.0, 3),
                        "spray_footprint_r_cm": round(cone_r * 100.0, 2),
                        "trunk_clearance_m": round(trunk_dry_clearance_m, 3),
                    })
                self.active_spray_points = spray_markers
                self._publish_spray_markers()
                out = String()
                out.data = json.dumps({"status": "SPRAYING", "results": results})
                self.status_pub.publish(out)
            else:
                out = String()
                out.data = json.dumps({"status": "STOWED", "results": []})
                self.status_pub.publish(out)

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
