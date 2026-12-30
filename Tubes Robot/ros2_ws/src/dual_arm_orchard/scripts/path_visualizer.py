#!/usr/bin/env python3
"""
Visual-Only Live Path Projection Node (Gazebo 11 + RViz2).
Renders 3 clean, non-colliding, LiDAR-invisible layers inside Gazebo 11 using
unique alternating model names (spawn-new-then-delete-old avoids Gazebo 11 Ogre
respawn invisibility bugs!):
  - viz_active_path_<n>   (bright solid green) : exact real-time A* route robot will take
  - viz_old_path_<n>      (red dashed)         : cancelled pre-replan path (shown ONLY on replan)
  - viz_target_beacon_<n> (cyan halo + pin)    : active target stop marker
Also publishes crisp RViz2 target/status labels on /path_comparison_markers.
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


def _ribbon_segments_xml(pts, width, height, z_center, rgba, dashed=False, dash_len=0.45, gap_len=0.28):
    """Build SDF <visual> boxes connecting polyline points (NO <collision>!)."""
    r, g, b, a = rgba
    parts = []
    seg_id = 0
    for i in range(len(pts) - 1):
        x0, y0 = float(pts[i][0]), float(pts[i][1])
        x1, y1 = float(pts[i + 1][0]), float(pts[i + 1][1])
        dx = x1 - x0
        dy = y1 - y0
        total = math.hypot(dx, dy)
        if total < 0.05:
            continue
        yaw = math.atan2(dy, dx)
        ux = dx / total
        uy = dy / total

        if not dashed:
            spans = [(0.0, total)]
        else:
            spans = []
            pos = 0.0
            while pos < total:
                end = min(total, pos + dash_len)
                if end - pos >= 0.08:
                    spans.append((pos, end))
                pos += dash_len + gap_len

        for s0, s1 in spans:
            length = s1 - s0
            mid = 0.5 * (s0 + s1)
            mx = x0 + ux * mid
            my = y0 + uy * mid
            seg_id += 1
            parts.append(f"""      <visual name="seg_{seg_id}">
        <cast_shadows>false</cast_shadows>
        <pose>{mx:.3f} {my:.3f} {z_center:.3f} 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{length:.3f} {width:.3f} {height:.3f}</size></box></geometry>
        <material>
          <ambient>{r:.2f} {g:.2f} {b:.2f} {a:.2f}</ambient>
          <diffuse>{r:.2f} {g:.2f} {b:.2f} {a:.2f}</diffuse>
          <emissive>{r*0.80:.2f} {g*0.80:.2f} {b*0.80:.2f} {a:.2f}</emissive>
        </material>
      </visual>""")
    return "\n".join(parts)


def make_path_sdf(name, pts, width, height, z_center, rgba, dashed=False):
    vis = _ribbon_segments_xml(pts, width, height, z_center, rgba, dashed=dashed)
    if not vis:
        return None
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{vis}
    </link>
  </model>
</sdf>"""


def make_beacon_sdf(name, gx, gy):
    """Visual-only glowing cyan target ring + floating pin above the active stop."""
    segs = []
    radius = 0.56
    n_seg = 12
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        am = 0.5 * (a0 + a1)
        seg_len = 2.0 * radius * math.sin(math.pi / n_seg) + 0.02
        px = gx + radius * math.cos(am)
        py = gy + radius * math.sin(am)
        yaw = am + math.pi * 0.5
        segs.append(f"""      <visual name="ring_{i}">
        <cast_shadows>false</cast_shadows>
        <pose>{px:.3f} {py:.3f} 0.036 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{seg_len:.3f} 0.07 0.022</size></box></geometry>
        <material>
          <ambient>0.0 0.90 1.0 1.0</ambient>
          <diffuse>0.0 0.90 1.0 1.0</diffuse>
          <emissive>0.0 0.65 0.85 1.0</emissive>
        </material>
      </visual>""")
    segs.append(f"""      <visual name="pin">
        <cast_shadows>false</cast_shadows>
        <pose>{gx:.3f} {gy:.3f} 1.35 0 0 0</pose>
        <geometry><cylinder><radius>0.055</radius><length>0.90</length></cylinder></geometry>
        <material>
          <ambient>0.0 0.90 1.0 0.85</ambient>
          <diffuse>0.0 0.90 1.0 0.85</diffuse>
          <emissive>0.0 0.60 0.85 0.85</emissive>
        </material>
      </visual>
      <visual name="head">
        <cast_shadows>false</cast_shadows>
        <pose>{gx:.3f} {gy:.3f} 1.92 0 0 0</pose>
        <geometry><sphere><radius>0.14</radius></sphere></geometry>
        <material>
          <ambient>0.0 1.0 0.90 1.0</ambient>
          <diffuse>0.0 1.0 0.90 1.0</diffuse>
          <emissive>0.0 0.80 0.70 1.0</emissive>
        </material>
      </visual>""")
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{chr(10).join(segs)}
    </link>
  </model>
</sdf>"""


def make_watered_tree_sdf(name, tx, ty, height_m):
    """Visual-only aqua-emerald wet-soil ring + bright green beacon orb above a watered tree."""
    segs = []
    radius = 0.58
    n_seg = 12
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        am = 0.5 * (a0 + a1)
        seg_len = 2.0 * radius * math.sin(math.pi / n_seg) + 0.02
        px = tx + radius * math.cos(am)
        py = ty + radius * math.sin(am)
        yaw = am + math.pi * 0.5
        segs.append(f"""      <visual name="wet_ring_{i}">
        <cast_shadows>false</cast_shadows>
        <pose>{px:.3f} {py:.3f} 0.026 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{seg_len:.3f} 0.09 0.024</size></box></geometry>
        <material>
          <ambient>0.0 0.95 0.55 1.0</ambient>
          <diffuse>0.0 0.95 0.55 1.0</diffuse>
          <emissive>0.0 0.65 0.35 1.0</emissive>
        </material>
      </visual>""")
    orb_z = float(height_m) + 0.42
    stem_z = float(height_m) + 0.16
    segs.append(f"""      <visual name="stem">
        <cast_shadows>false</cast_shadows>
        <pose>{tx:.3f} {ty:.3f} {stem_z:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.04</radius><length>0.46</length></cylinder></geometry>
        <material>
          <ambient>0.10 0.95 0.30 1.0</ambient>
          <diffuse>0.10 0.95 0.30 1.0</diffuse>
          <emissive>0.05 0.65 0.20 1.0</emissive>
        </material>
      </visual>
      <visual name="orb">
        <cast_shadows>false</cast_shadows>
        <pose>{tx:.3f} {ty:.3f} {orb_z:.3f} 0 0 0</pose>
        <geometry><sphere><radius>0.16</radius></sphere></geometry>
        <material>
          <ambient>0.10 1.0 0.28 1.0</ambient>
          <diffuse>0.10 1.0 0.28 1.0</diffuse>
          <emissive>0.08 0.80 0.20 1.0</emissive>
        </material>
      </visual>""")
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{chr(10).join(segs)}
    </link>
  </model>
</sdf>"""


def make_tank_bar_sdf(name, rx, ry, ratio):
    """Visual-only 3D water tank level bar floating above the robot (above LiDAR plane!)."""
    ratio = max(0.0, min(1.0, float(ratio)))
    if ratio > 0.50:
        r, g, b = 0.08, 0.78, 1.0
    elif ratio > 0.25:
        r, g, b = 1.0, 0.82, 0.12
    else:
        r, g, b = 1.0, 0.20, 0.12

    bar_len = 0.84
    bar_w = 0.16
    bar_h = 0.08
    z_bar = 1.08
    fill_len = max(0.02, bar_len * ratio)
    fill_cx = rx - 0.5 * (bar_len - fill_len)

    ticks = []
    for frac in (0.25, 0.50, 0.75):
        tx = rx - 0.5 * bar_len + frac * bar_len
        ticks.append(f"""      <visual name="tick_{int(frac*100)}">
        <cast_shadows>false</cast_shadows>
        <pose>{tx:.3f} {ry:.3f} {z_bar + 0.048:.3f} 0 0 0</pose>
        <geometry><box><size>0.020 {bar_w + 0.02:.3f} 0.015</size></box></geometry>
        <material>
          <ambient>1.0 1.0 1.0 1.0</ambient>
          <diffuse>1.0 1.0 1.0 1.0</diffuse>
          <emissive>0.7 0.7 0.7 1.0</emissive>
        </material>
      </visual>""")

    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="bg">
        <cast_shadows>false</cast_shadows>
        <pose>{rx:.3f} {ry:.3f} {z_bar:.3f} 0 0 0</pose>
        <geometry><box><size>{bar_len + 0.06:.3f} {bar_w + 0.05:.3f} {bar_h:.3f}</size></box></geometry>
        <material>
          <ambient>0.10 0.12 0.16 1.0</ambient>
          <diffuse>0.10 0.12 0.16 1.0</diffuse>
        </material>
      </visual>
      <visual name="fill">
        <cast_shadows>false</cast_shadows>
        <pose>{fill_cx:.3f} {ry:.3f} {z_bar + 0.012:.3f} 0 0 0</pose>
        <geometry><box><size>{fill_len:.3f} {bar_w:.3f} {bar_h:.3f}</size></box></geometry>
        <material>
          <ambient>{r:.2f} {g:.2f} {b:.2f} 1.0</ambient>
          <diffuse>{r:.2f} {g:.2f} {b:.2f} 1.0</diffuse>
          <emissive>{r*0.75:.2f} {g*0.75:.2f} {b*0.75:.2f} 1.0</emissive>
        </material>
      </visual>
{chr(10).join(ticks)}
    </link>
  </model>
</sdf>"""


class PathVisualizer(Node):
    LAYERS = ("viz_active_path", "viz_old_path", "viz_target_beacon")

    def __init__(self):
        super().__init__("path_visualizer")
        self.declare_parameter("use_gazebo", False)
        self.use_gazebo = self.get_parameter("use_gazebo").get_parameter_value().bool_value

        self.marker_pub = self.create_publisher(MarkerArray, "/path_comparison_markers", 10)

        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/path_overlay", self._overlay_cb, qos)
        self.create_subscription(String, "/mission_viz_state", self._viz_state_cb, qos)

        # Spawn-new-then-delete-old state per layer using unique monotonic model names
        self.spawn_cli = None
        self.del_cli = None
        self._busy = False
        self._counter = 0
        self._pending = {}       # layer_key -> builder_fn or None
        self._active_name = {}   # layer_key -> currently spawned unique Gazebo model name
        self._to_delete = []     # old Gazebo model names queued for cleanup
        self._watered_spawned = set()
        self._watered_pending = []  # list of (tree_id, x, y, height_m)
        self._last_tank_draw = None  # (tank_l, rx, ry, wall_t)

        if self.use_gazebo:
            from gazebo_msgs.srv import DeleteEntity, SpawnEntity
            self._SpawnEntity = SpawnEntity
            self._DeleteEntity = DeleteEntity
            self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")
            self.del_cli = self.create_client(DeleteEntity, "/delete_entity")
            self.create_timer(0.08, self._pump_queue)

        self.get_logger().info(
            f"path_visualizer ready (use_gazebo={self.use_gazebo}, green path + red replan + beacon + watered trees + tank gauge)."
        )

    def _viz_state_cb(self, msg: String):
        if not self.use_gazebo:
            return
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Invalid /mission_viz_state JSON: {exc}")
            return

        # 1) Sync persistent watered-tree markers (spawn newly watered, delete re-dried trees!)
        current_watered_ids = set()
        for wt in data.get("watered_trees", []):
            tid = str(wt.get("id", ""))
            if not tid:
                continue
            current_watered_ids.add(tid)
            if tid not in self._watered_spawned:
                self._watered_spawned.add(tid)
                self._watered_pending.append((
                    tid,
                    float(wt["x"]),
                    float(wt["y"]),
                    float(wt.get("height_m", 1.0)),
                ))
        for stale_tid in list(self._watered_spawned - current_watered_ids):
            self._watered_spawned.discard(stale_tid)
            self._watered_pending = [w for w in self._watered_pending if w[0] != stale_tid]
            self._to_delete.append(f"viz_watered_{stale_tid}")

        # 2) Throttle live tank gauge bar updates above robot (~2 Hz / meaningful move or level change)
        tank_l = float(data.get("tank_l", 0.0))
        cap_l = max(float(data.get("tank_capacity_l", 60.0)), 1e-6)
        rx = float(data.get("robot_x", 0.0))
        ry = float(data.get("robot_y", 0.0))
        ratio = max(0.0, min(1.0, tank_l / cap_l))
        now_w = self.get_clock().now().nanoseconds * 1e-9

        should_draw = False
        if self._last_tank_draw is None:
            should_draw = True
        else:
            prev_l, prev_x, prev_y, prev_t = self._last_tank_draw
            moved = math.hypot(rx - prev_x, ry - prev_y)
            if abs(tank_l - prev_l) >= 0.5 or (moved >= 0.35 and (now_w - prev_t) >= 0.35):
                should_draw = True
        if should_draw:
            self._last_tank_draw = (tank_l, rx, ry, now_w)
            self._pending["viz_tank_bar"] = (
                lambda n, x=rx, y=ry, rt=ratio: make_tank_bar_sdf(n, x, y, rt)
            )

    def _overlay_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Invalid /path_overlay JSON: {exc}")
            return

        self._publish_rviz_markers(data)

        if not self.use_gazebo:
            return

        event = data.get("event", "")
        if event == "CLEAR":
            for layer in self.LAYERS:
                self._pending[layer] = None
            return

        active_pts = list(data.get("active_path", []))
        old_pts = list(data.get("old_path", []))
        goal_xy = data.get("goal_xy")

        # Keep green active path crisp & raised clearly above road surface (top=0.011 m)
        self._pending["viz_active_path"] = (
            (lambda n, p=active_pts: make_path_sdf(
                n, p, width=0.16, height=0.016, z_center=0.022, rgba=(0.05, 0.98, 0.25, 1.0), dashed=False
            ))
            if len(active_pts) >= 2 else None
        )
        # Red dashed ribbon appears ONLY when a live replan cancels a route
        self._pending["viz_old_path"] = (
            (lambda n, p=old_pts: make_path_sdf(
                n, p, width=0.13, height=0.016, z_center=0.032, rgba=(1.0, 0.14, 0.14, 1.0), dashed=True
            ))
            if len(old_pts) >= 2 else None
        )
        self._pending["viz_target_beacon"] = (
            (lambda n, g=goal_xy: make_beacon_sdf(n, float(g[0]), float(g[1])))
            if goal_xy and len(goal_xy) == 2 else None
        )

    def _publish_rviz_markers(self, data: dict):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        clr = Marker()
        clr.header.frame_id = "odom"
        clr.header.stamp = now
        clr.ns = "path_cmp"
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)

        goal_xy = data.get("goal_xy")
        if data.get("event") != "CLEAR" and goal_xy and len(goal_xy) == 2:
            gx, gy = float(goal_xy[0]), float(goal_xy[1])
            gid = data.get("goal_id", "TARGET")
            act_len = data.get("active_len_m", 0.0)
            old_len = data.get("old_len_m")

            ring = Marker()
            ring.header.frame_id = "odom"
            ring.header.stamp = now
            ring.ns = "path_cmp"
            ring.id = 1
            ring.type = Marker.CYLINDER
            ring.action = Marker.ADD
            ring.pose.position.x = gx
            ring.pose.position.y = gy
            ring.pose.position.z = 0.03
            ring.scale.x = 1.12
            ring.scale.y = 1.12
            ring.scale.z = 0.025
            ring.color = ColorRGBA(r=0.0, g=0.90, b=1.0, a=0.45)
            ma.markers.append(ring)

            lines = [f"TARGET: {gid}", f"Rute A*: {act_len:.2f} m"]
            if old_len is not None and old_len > 0.0:
                lines.append(f"Rute Batal: {old_len:.2f} m (REPLAN)")

            lbl = Marker()
            lbl.header.frame_id = "odom"
            lbl.header.stamp = now
            lbl.ns = "path_cmp"
            lbl.id = 2
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = gx
            lbl.pose.position.y = gy
            lbl.pose.position.z = 2.05
            lbl.scale.z = 0.30
            lbl.color = ColorRGBA(r=0.75, g=1.0, b=0.80, a=1.0)
            lbl.text = "\n".join(lines)
            ma.markers.append(lbl)

        self.marker_pub.publish(ma)

    def _pump_queue(self):
        if self._busy:
            return
        if not self.spawn_cli.service_is_ready() or not self.del_cli.service_is_ready():
            return

        # Prioritize persistent watered-tree markers first (spawned once each!)
        if self._watered_pending:
            tid, tx, ty, th = self._watered_pending.pop(0)
            model_name = f"viz_watered_{tid}"
            xml = make_watered_tree_sdf(model_name, tx, ty, th)
            self._busy = True
            sreq = self._SpawnEntity.Request()
            sreq.name = model_name
            sreq.xml = xml
            sreq.initial_pose.position.x = 0.0
            sreq.initial_pose.position.y = 0.0
            sreq.initial_pose.position.z = 0.0
            fut = self.spawn_cli.call_async(sreq)
            fut.add_done_callback(lambda _f: self._after_delete())
            return

        # Prioritize spawning new active path / beacon / old path / tank bar BEFORE deleting retired models
        if self._pending:
            layer = next(iter(self._pending.keys()))
            builder = self._pending.pop(layer)
            old_name = self._active_name.get(layer)

            if builder is None:
                if old_name is not None:
                    self._active_name.pop(layer, None)
                    self._to_delete.append(old_name)
                return

            self._counter += 1
            new_name = f"{layer}_{self._counter}"
            xml = builder(new_name)
            if not xml:
                if old_name is not None:
                    self._active_name.pop(layer, None)
                    self._to_delete.append(old_name)
                return

            self._busy = True
            sreq = self._SpawnEntity.Request()
            sreq.name = new_name
            sreq.xml = xml
            sreq.initial_pose.position.x = 0.0
            sreq.initial_pose.position.y = 0.0
            sreq.initial_pose.position.z = 0.0
            fut = self.spawn_cli.call_async(sreq)
            fut.add_done_callback(
                lambda f, lk=layer, nn=new_name, on=old_name: self._after_spawn(f, lk, nn, on)
            )
            return

        if self._to_delete:
            del_name = self._to_delete.pop(0)
            self._busy = True
            dreq = self._DeleteEntity.Request()
            dreq.name = del_name
            fut = self.del_cli.call_async(dreq)
            fut.add_done_callback(lambda _f: self._after_delete())

    def _after_spawn(self, fut, layer: str, new_name: str, old_name):
        try:
            res = fut.result()
            if res is not None and res.success:
                self._active_name[layer] = new_name
                if old_name is not None and old_name != new_name:
                    self._to_delete.append(old_name)
            else:
                msg = res.status_message if res is not None else "no result"
                self.get_logger().warn(f"Spawn {new_name} failed: {msg}")
        except Exception as exc:
            self.get_logger().warn(f"Spawn {new_name} error: {exc}")
        finally:
            self._busy = False

    def _after_delete(self):
        self._busy = False


def main(args=None):
    rclpy.init(args=args)
    node = PathVisualizer()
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
