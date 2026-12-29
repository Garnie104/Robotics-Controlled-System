#!/usr/bin/env python3
"""
Dynamic Obstacle Manager Node.
Monitors /odom and /nav_status to spawn unexpected road-blocking crates mid-mission
(via Gazebo /spawn_entity when use_gazebo=true, and via /dynamic_obstacles +
/dynamic_obstacle_markers for RViz2 and plotting).
Note: astar_nav.py NEVER subscribes to /dynamic_obstacles; it only detects these
crates genuinely through the 2D LiDAR /scan stream.
"""

import json
import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


def make_crate_sdf(name: str, sx: float, sy: float, sz: float) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="col">
        <pose>0 0 {sz*0.5:.3f} 0 0 0</pose>
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
      </collision>
      <visual name="vis">
        <pose>0 0 {sz*0.5:.3f} 0 0 0</pose>
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        <material>
          <ambient>0.92 0.12 0.62 1</ambient>
          <diffuse>0.92 0.12 0.62 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class DynamicObstacleManager(Node):
    def __init__(self):
        super().__init__("dynamic_obstacle_manager")
        default_map = os.path.join(
            get_package_share_directory("dual_arm_orchard"),
            "config",
            "orchard_map.yaml",
        )
        self.declare_parameter("map_file", default_map)
        self.declare_parameter("use_gazebo", False)

        map_file = self.get_parameter("map_file").get_parameter_value().string_value
        self.use_gazebo = self.get_parameter("use_gazebo").get_parameter_value().bool_value

        with open(map_file, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        self.obstacles = list(cfg.get("dynamic_obstacles", []))
        self.spawned_names = set()
        self.active_list = []
        self.arrived_goals = set()
        self.robot_xy = None

        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.dyn_pub = self.create_publisher(String, "/dynamic_obstacles", qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/dynamic_obstacle_markers", qos)

        self.spawn_cli = None
        if self.use_gazebo and self.obstacles:
            from gazebo_msgs.srv import SpawnEntity
            self._SpawnEntity = SpawnEntity
            self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")

        self.create_subscription(Odometry, "/odom", self._odom_cb, 20)
        self.create_subscription(String, "/nav_status", self._nav_status_cb, 10)
        self.create_timer(0.10, self._check_triggers)

        # Publish initial empty state cleanly
        self._publish_active()
        self.get_logger().info(
            f"dynamic_obstacle_manager ready ({len(self.obstacles)} dynamic obstacle(s), use_gazebo={self.use_gazebo})."
        )

    def _odom_cb(self, msg: Odometry):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _nav_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if data.get("status") == "ARRIVED":
                self.arrived_goals.add(str(data.get("goal_id", "")))
        except Exception:
            pass

    def _check_triggers(self):
        if not self.obstacles or self.robot_xy is None:
            return
        rx, ry = self.robot_xy
        changed = False
        for obs in self.obstacles:
            name = obs["name"]
            if name in self.spawned_names:
                continue
            req_goal = obs.get("require_after_goal")
            if req_goal and req_goal not in self.arrived_goals:
                continue
            txmin = float(obs["trigger_x_min"])
            tymin = float(obs["trigger_y_min"])
            txmax = float(obs["trigger_x_max"])
            tymax = float(obs["trigger_y_max"])
            if not (txmin <= rx <= txmax and tymin <= ry <= tymax):
                continue

            cx = 0.5 * (float(obs["x_min"]) + float(obs["x_max"]))
            cy = 0.5 * (float(obs["y_min"]) + float(obs["y_max"]))
            if math.hypot(rx - cx, ry - cy) < 1.6:
                continue

            self.spawned_names.add(name)
            self.active_list.append(obs)
            changed = True
            self.get_logger().warn(
                f"[DYNAMIC OBSTACLE] Spawned {name} at ({cx:.2f}, {cy:.2f}) "
                f"while robot at ({rx:.2f}, {ry:.2f})!"
            )
            if self.use_gazebo and self.spawn_cli is not None:
                self._spawn_in_gazebo(obs, cx, cy)

        if changed:
            self._publish_active()

    def _spawn_in_gazebo(self, obs: dict, cx: float, cy: float):
        if not self.spawn_cli.service_is_ready():
            self.get_logger().warn("/spawn_entity service not ready yet; scheduling retry.")
            holder = {"t": None}

            def _retry():
                if self.spawn_cli.service_is_ready():
                    if holder["t"] is not None:
                        holder["t"].cancel()
                    self._send_spawn_req(obs, cx, cy)

            holder["t"] = self.create_timer(0.5, _retry)
            return
        self._send_spawn_req(obs, cx, cy)

    def _send_spawn_req(self, obs: dict, cx: float, cy: float):
        sx = float(obs["x_max"]) - float(obs["x_min"])
        sy = float(obs["y_max"]) - float(obs["y_min"])
        sz = float(obs.get("height_m", 0.55))
        req = self._SpawnEntity.Request()
        req.name = obs["name"]
        req.xml = make_crate_sdf(obs["name"], sx, sy, sz)
        req.initial_pose.position.x = cx
        req.initial_pose.position.y = cy
        req.initial_pose.position.z = 0.0
        fut = self.spawn_cli.call_async(req)
        fut.add_done_callback(
            lambda f, n=obs["name"]: self.get_logger().info(f"Gazebo spawned {n}: {f.result().status_message if f.result() else 'ERR'}")
        )

    def _publish_active(self):
        msg = String()
        msg.data = json.dumps(self.active_list)
        self.dyn_pub.publish(msg)

        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        mid = 0
        for obs in self.active_list:
            cx = 0.5 * (float(obs["x_min"]) + float(obs["x_max"]))
            cy = 0.5 * (float(obs["y_min"]) + float(obs["y_max"]))
            sx = float(obs["x_max"]) - float(obs["x_min"])
            sy = float(obs["y_max"]) - float(obs["y_min"])
            sz = float(obs.get("height_m", 0.55))

            mid += 1
            m = Marker()
            m.header.frame_id = "odom"
            m.header.stamp = now
            m.ns = "dyn_obs"
            m.id = mid
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = sz * 0.5
            m.scale.x = sx
            m.scale.y = sy
            m.scale.z = sz
            m.color = ColorRGBA(r=0.92, g=0.12, b=0.62, a=0.92)
            ma.markers.append(m)

            mid += 1
            lbl = Marker()
            lbl.header.frame_id = "odom"
            lbl.header.stamp = now
            lbl.ns = "dyn_obs"
            lbl.id = mid
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = cx
            lbl.pose.position.y = cy
            lbl.pose.position.z = sz + 0.45
            lbl.scale.z = 0.28
            lbl.color = ColorRGBA(r=1.0, g=0.35, b=0.80, a=1.0)
            lbl.text = f"DYN OBS\n{obs['name']}"
            ma.markers.append(lbl)

        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleManager()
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
