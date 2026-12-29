#!/usr/bin/env python3
"""
Generator aset skenario 5 Koridor + 1 Lorong Melintang Tengah (x = 9.00 m):
1. config/orchard_5corridors_full.yaml      (20 pohon kering, 10 titik henti)
2. config/orchard_5corridors_selective.yaml (12 pohon kering TARGET, 8 pohon lembap SKIP, 7 titik henti)
3. config/orchard_5corridors_dynamic.yaml   (sama dengan selective + 2 dynamic obstacle di rute aktif A*)
4. worlds/orchard_5corridors.world          (arena 3D Gazebo 11 lengkap dengan 20 pohon & rintangan)
5. materials/textures/label_T13..T20.png, label_REFILL_5ROW.png + entri di tree_labels.material
"""

import copy
import math
import os
import sys
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from orchard_core import OrchardGrid, build_stops_from_cfg, optimize_capacitated_route
from generate_labels import render_signboard


CORRIDORS_Y = [2.40, 6.80, 11.20, 15.60, 20.00]
HEADLANDS_X = [1.75, 9.00, 16.25]
ARENA_W = 18.0
ARENA_H = 22.4


def build_base_5row_cfg():
    blocked = [
        # Perimeter walls
        {"name": "wall_south", "x_min": 0.0, "y_min": 0.0, "x_max": ARENA_W, "y_max": 0.50},
        {"name": "wall_north", "x_min": 0.0, "y_min": 21.90, "x_max": ARENA_W, "y_max": ARENA_H},
        {"name": "wall_west",  "x_min": 0.0, "y_min": 0.0, "x_max": 1.00, "y_max": ARENA_H},
        {"name": "wall_east",  "x_min": 17.00, "y_min": 0.0, "x_max": ARENA_W, "y_max": ARENA_H},
    ]

    # 12 planting bed strips leaving 1.50 m clear vertical roads at x=1.75, x=9.00, x=16.25
    y_bands = [
        ("south_edge", 0.50, 1.75),
        ("1_2_strip",  3.05, 6.15),
        ("2_3_strip",  7.45, 10.55),
        ("3_4_strip",  11.85, 14.95),
        ("4_5_strip",  16.25, 19.35),
        ("north_edge", 20.65, 21.90),
    ]
    for bname, ymin, ymax in y_bands:
        blocked.append({"name": f"row_w_{bname}", "x_min": 2.50, "y_min": ymin, "x_max": 8.25, "y_max": ymax})
        blocked.append({"name": f"row_e_{bname}", "x_min": 9.75, "y_min": ymin, "x_max": 15.50, "y_max": ymax})

    # 6 static obstacles forcing branching detours through the center cross-aisle (x=9.00)
    static_obs = [
        {"name": "obs_east_trench_1",   "x_min": 15.50, "y_min": 4.15,  "x_max": 17.00, "y_max": 5.05},
        {"name": "obs_west_trench_2",   "x_min": 1.00,  "y_min": 12.95, "x_max": 2.50,  "y_max": 13.85},
        {"name": "obs_east_trench_4",   "x_min": 15.50, "y_min": 12.95, "x_max": 17.00, "y_max": 13.85},
        {"name": "obs_center_trench_3", "x_min": 8.25,  "y_min": 17.35, "x_max": 9.75,  "y_max": 18.25},
        {"name": "obs_corr2_block",     "x_min": 10.60, "y_min": 7.15,  "x_max": 11.40, "y_max": 7.45},
        {"name": "obs_corr4_block",     "x_min": 6.40,  "y_min": 14.95, "x_max": 7.20,  "y_max": 15.25},
    ]
    blocked.extend(static_obs)

    # 20 citrus trees: 2 stops per corridor (West x=5.25, East x=12.75), 2 trees per stop (south & north)
    heights = [
        0.80, 1.00, 1.20, 1.00,
        0.80, 1.20, 1.00, 0.80,
        1.20, 1.00, 0.80, 1.20,
        1.00, 0.80, 1.20, 1.00,
        0.80, 1.00, 1.20, 0.80,
    ]
    spec_by_h = {
        0.80: (1.04, 0.54, 0.16),
        1.00: (1.30, 0.65, 0.20),
        1.20: (1.56, 0.76, 0.24),
    }
    moist_dry = [
        28.8, 28.8, 28.9, 28.9,
        28.8, 28.9, 28.9, 28.7,
        28.9, 28.7, 28.8, 29.0,
        28.6, 28.9, 28.9, 28.8,
        28.9, 28.7, 28.9, 28.6,
    ]

    trees = []
    idx = 0
    for c_idx, cy in enumerate(CORRIDORS_Y, start=1):
        for sx in (5.25, 12.75):
            for dy in (-1.45, 1.45):
                idx += 1
                h = heights[idx - 1]
                cdiam, rrad, nz = spec_by_h[h]
                trees.append({
                    "id": f"T{idx:02d}",
                    "corridor": c_idx,
                    "x": round(sx, 2),
                    "y": round(cy + dy, 2),
                    "stop_x": round(sx, 2),
                    "stop_y": round(cy, 2),
                    "height_m": h,
                    "canopy_diam_m": cdiam,
                    "root_radius_m": rrad,
                    "root_band_width_m": 0.35,
                    "root_depth_m": 0.25,
                    "soil_moisture_pct": moist_dry[idx - 1],
                    "target_moisture_pct": 32.0,
                    "app_efficiency": 0.90,
                    "nozzle_z_m": nz,
                })

    return {
        "arena": {
            "scenario_name": "5row_full",
            "width": ARENA_W,
            "height": ARENA_H,
            "resolution": 0.25,
            "robot_inflation_radius": 0.30,
            "corridors_y": CORRIDORS_Y,
            "headlands_x": HEADLANDS_X,
            "orchard_100m_scale_factor": 6.25,
        },
        "robot": {
            "start_pose": {"x": 1.75, "y": 2.40, "yaw": 0.0},
            "chassis_size_m": [0.72, 0.50, 0.16],
            "wheel_diameter_m": 0.22,
            "wheel_separation_m": 0.54,
            "tank_size_m": [0.50, 0.38, 0.34],
            "tank_capacity_l": 60.0,
            "initial_tank_l": 60.0,
            "shoulder_y_offset": 0.25,
            "shoulder_z_height": 0.56,
            "link1_length": 0.45,
            "link2_length": 0.45,
            "flow_rate_per_arm_lps": 3.6,
            "valve_ramp_s": 0.08,
            "valve_shutoff_lag_s": 0.05,
        },
        "refill_station": {
            "x": 1.75,
            "y": 9.00,
            "label": "Refill Station",
        },
        "blocked_regions": blocked,
        "trees": trees,
    }


def make_selective_cfg(base_cfg):
    cfg = copy.deepcopy(base_cfg)
    cfg["arena"]["scenario_name"] = "5row_selective"
    # 8 moist trees (soil_moisture_pct >= 32.0 -> dose 0 L -> SKIP), 12 dry TARGET trees across 7 active stops:
    # Full stops skipped: C1 East (T03,T04), C3 West (T09,T10), C5 West (T17,T18)
    # Single-arm stops: C2 West (T05 moist, T06 dry), C3 East (T12 moist, T11 dry)
    moist_map = {
        "T03": 33.6, "T04": 34.1,
        "T05": 33.2,
        "T09": 34.0, "T10": 33.5,
        "T12": 33.8,
        "T17": 33.4, "T18": 34.2,
    }
    for t in cfg["trees"]:
        if t["id"] in moist_map:
            t["soil_moisture_pct"] = moist_map[t["id"]]
    return cfg


def pick_dynamic_obstacles(sel_cfg):
    """Inspect exact optimal legs of 5row_selective and place 2 road-blocking crates that force clean A* detours."""
    grid = OrchardGrid(sel_cfg)
    stops = build_stops_from_cfg(sel_cfg)
    start_xy = (float(sel_cfg["robot"]["start_pose"]["x"]), float(sel_cfg["robot"]["start_pose"]["y"]))
    refill_xy = (float(sel_cfg["refill_station"]["x"]), float(sel_cfg["refill_station"]["y"]))
    plan = optimize_capacitated_route(
        grid, start_xy, refill_xy, stops,
        float(sel_cfg["robot"]["tank_capacity_l"]),
        float(sel_cfg["robot"]["initial_tank_l"]),
        east_x=max(sel_cfg["arena"]["headlands_x"]),
    )

    # Walk legs and choose 2 long straight legs (>= 6 m) with valid alternate detours
    dyn_obs = []
    prev_xy = start_xy
    test_grid = copy.deepcopy(grid)
    candidates_info = []
    for i, item in enumerate(plan["schedule"]):
        goal_xy = (item["x"], item["y"])
        leg = grid.plan_astar(prev_xy, goal_xy, smooth=True)
        pts = [prev_xy] + leg["waypoints"]
        # Inspect individual straight segments
        for s_i in range(len(pts) - 1):
            p0, p1 = pts[s_i], pts[s_i + 1]
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if seg_len >= 5.0:
                candidates_info.append((i, item["goal_id"], prev_xy, goal_xy, p0, p1, seg_len))
        prev_xy = goal_xy

    print("[INFO] 5row_selective optimal sequence:", [s["goal_id"] for s in plan["schedule"]])
    print(f"[INFO] 5row_selective optimal dist: {plan['global_optimal_astar_m']:.2f} m | {len(stops)} stops | {sum(len(s['trees']) for s in stops)} dry trees")

    used_legs = set()
    for i, gid, leg_start, leg_end, p0, p1, seg_len in candidates_info:
        if len(dyn_obs) >= 2:
            break
        if i in used_legs:
            continue
        # Place crate at 60% along the straight segment (avoiding intersections right on headlands/stops)
        ux = (p1[0] - p0[0]) / seg_len
        uy = (p1[1] - p0[1]) / seg_len
        is_horiz = abs(ux) >= abs(uy)
        bx = p0[0] + ux * (seg_len * 0.62)
        by = p0[1] + uy * (seg_len * 0.62)
        # Keep away from road intersections / tree stops (center cross-aisle x=9.00, headlands 1.75/16.25, stops 5.25/12.75)
        if is_horiz:
            # Snap near midpoint between intersection and stop or intersection
            if min(abs(bx - rx) for rx in (1.75, 5.25, 9.00, 12.75, 16.25)) < 1.2:
                continue
            half_w, half_h = 0.45, 0.52
        else:
            if min(abs(by - ry) for ry in CORRIDORS_Y + [9.00]) < 1.3:
                continue
            half_w, half_h = 0.52, 0.45

        # Verify that after adding this crate, detour still exists!
        trial = copy.deepcopy(test_grid)
        trial.add_dynamic_obstacle_world(bx, by, inflation_r=0.45)
        # Also block box footprint corners
        for ox in (bx - half_w * 0.6, bx + half_w * 0.6):
            for oy in (by - half_h * 0.6, by + half_h * 0.6):
                trial.add_dynamic_obstacle_world(ox, oy, inflation_r=0.32)
        detour = trial.plan_astar(p0, leg_end, smooth=True)
        if not detour["waypoints"] or detour["length_m"] > 60.0:
            continue

        # Trigger zone near the start of that segment (at 12% of segment, guaranteed >= 2.2 m from crate)
        tx = p0[0] + ux * min(1.0, seg_len * 0.15)
        ty = p0[1] + uy * min(1.0, seg_len * 0.15)
        if math.hypot(tx - bx, ty - by) < 2.2:
            continue

        idx = len(dyn_obs) + 1
        obs_entry = {
            "name": f"dyn_obs_{idx}",
            "x_min": round(bx - half_w, 2),
            "y_min": round(by - half_h, 2),
            "x_max": round(bx + half_w, 2),
            "y_max": round(by + half_h, 2),
            "height_m": 0.55,
            "trigger_x_min": round(tx - 0.85, 2),
            "trigger_y_min": round(ty - 0.85, 2),
            "trigger_x_max": round(tx + 0.85, 2),
            "trigger_y_max": round(ty + 0.85, 2),
            "target_goal_hint": gid,
        }
        dyn_obs.append(obs_entry)
        test_grid = trial
        used_legs.add(i)
        print(
            f"[INFO] Placed {obs_entry['name']} on leg #{i} ({gid}) at ({bx:.2f}, {by:.2f}), "
            f"trigger ({tx:.2f}, {ty:.2f}), detour len={detour['length_m']:.2f} m"
        )

    # Fallback: if fewer than 2 auto-picked, pick the two cleanest horizontal/vertical spans on schedule
    if len(dyn_obs) < 2:
        # Compute directly along straight road segments between intersections
        prev_xy = start_xy
        for i, item in enumerate(plan["schedule"]):
            if len(dyn_obs) >= 2:
                break
            if i in used_legs:
                prev_xy = (item["x"], item["y"])
                continue
            goal_xy = (item["x"], item["y"])
            leg = test_grid.plan_astar(prev_xy, goal_xy, smooth=True)
            pts = [prev_xy] + leg["waypoints"]
            for s_i in range(len(pts) - 1):
                p0, p1 = pts[s_i], pts[s_i + 1]
                seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                if seg_len < 3.4:
                    continue
                ux = (p1[0] - p0[0]) / seg_len
                uy = (p1[1] - p0[1]) / seg_len
                is_horiz = abs(ux) >= abs(uy)
                bx = p0[0] + ux * (seg_len * 0.58)
                by = p0[1] + uy * (seg_len * 0.58)
                half_w, half_h = (0.45, 0.52) if is_horiz else (0.52, 0.45)
                trial = copy.deepcopy(test_grid)
                for ox in (bx - half_w * 0.6, bx, bx + half_w * 0.6):
                    for oy in (by - half_h * 0.6, by, by + half_h * 0.6):
                        trial.add_dynamic_obstacle_world(ox, oy, inflation_r=0.35)
                detour = trial.plan_astar(p0, goal_xy, smooth=True)
                if not detour["waypoints"]:
                    continue
                idx = len(dyn_obs) + 1
                obs_entry = {
                    "name": f"dyn_obs_{idx}",
                    "x_min": round(bx - half_w, 2),
                    "y_min": round(by - half_h, 2),
                    "x_max": round(bx + half_w, 2),
                    "y_max": round(by + half_h, 2),
                    "height_m": 0.55,
                    "trigger_x_min": round(p0[0] - 0.85, 2),
                    "trigger_y_min": round(p0[1] - 0.85, 2),
                    "trigger_x_max": round(p0[0] + 0.85, 2),
                    "trigger_y_max": round(p0[1] + 0.85, 2),
                    "target_goal_hint": item["goal_id"],
                }
                dyn_obs.append(obs_entry)
                test_grid = trial
                used_legs.add(i)
                print(
                    f"[INFO] (Fallback) Placed {obs_entry['name']} on leg #{i} ({item['goal_id']}) "
                    f"at ({bx:.2f}, {by:.2f}), detour len={detour['length_m']:.2f} m"
                )
                break
            prev_xy = goal_xy

    return dyn_obs


def dump_yaml(cfg, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, sort_keys=False, allow_unicode=True)
    print(f"[WRITE] {path}")


def generate_5row_world(cfg, out_path):
    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.6">',
        '  <world name="orchard_5corridors">',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>true</cast_shadows>',
        '      <pose>0 0 14 0 0 0</pose>',
        '      <diffuse>0.85 0.85 0.85 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <attenuation><range>1000</range><constant>0.9</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>',
        '      <direction>-0.5 0.1 -0.9</direction>',
        '    </light>',
        '',
        '    <gui fullscreen="0">',
        '      <camera name="user_camera">',
        '        <pose>9.0 -6.5 22.0 0 0.96 1.57</pose>',
        '        <view_controller>orbit</view_controller>',
        '      </camera>',
        '    </gui>',
        '',
        '    <physics type="ode">',
        '      <real_time_update_rate>500</real_time_update_rate>',
        '      <max_step_size>0.002</max_step_size>',
        '    </physics>',
        '',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="link">',
        '        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>',
        '        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>',
        '          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Grass</name></script></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
        '    <!-- Dedicated 1.26 m Wide Roads: 5 Corridors + West/Center/East Vertical Roads -->',
        '    <model name="corridor_roads">',
        '      <static>true</static>',
        '      <link name="roads">',
    ]

    y_min_road = min(CORRIDORS_Y) - 0.63
    y_max_road = max(CORRIDORS_Y) + 0.63
    y_mid_road = 0.5 * (y_min_road + y_max_road)
    y_len_road = y_max_road - y_min_road
    y_line_len = max(CORRIDORS_Y) - min(CORRIDORS_Y) + 0.05

    for ci, cy in enumerate(CORRIDORS_Y, start=1):
        lines.append(
            f'        <visual name="corr{ci}_road"><pose>9.0 {cy:.2f} 0.004 0 0 0</pose>'
            f'<geometry><box><size>15.76 1.26 0.008</size></box></geometry>'
            f'<material><ambient>0.46 0.40 0.32 1</ambient><diffuse>0.46 0.40 0.32 1</diffuse></material></visual>'
        )
        lines.append(
            f'        <visual name="center_c{ci}"><pose>9.0 {cy:.2f} 0.009 0 0 0</pose>'
            f'<geometry><box><size>14.55 0.05 0.004</size></box></geometry>'
            f'<material><ambient>0.96 0.86 0.16 1</ambient><diffuse>0.96 0.86 0.16 1</diffuse></material></visual>'
        )
        # Curbs split cleanly at center cross-aisle (x=9.00, gap 8.25..9.75)
        for side_lbl, cx_curb in (("w", 5.375), ("e", 12.625)):
            for sn, dy in (("s", -0.65), ("n", 0.65)):
                lines.append(
                    f'        <visual name="curb_c{ci}_{side_lbl}_{sn}"><pose>{cx_curb:.3f} {cy+dy:.2f} 0.012 0 0 0</pose>'
                    f'<geometry><box><size>5.75 0.06 0.025</size></box></geometry>'
                    f'<material><ambient>0.72 0.72 0.70 1</ambient><diffuse>0.72 0.72 0.70 1</diffuse></material></visual>'
                )

    for hi, hx in enumerate(HEADLANDS_X, start=1):
        lines.append(
            f'        <visual name="vert_road_{hi}"><pose>{hx:.2f} {y_mid_road:.2f} 0.004 0 0 0</pose>'
            f'<geometry><box><size>1.26 {y_len_road:.2f} 0.008</size></box></geometry>'
            f'<material><ambient>0.46 0.40 0.32 1</ambient><diffuse>0.46 0.40 0.32 1</diffuse></material></visual>'
        )
        lines.append(
            f'        <visual name="center_vert_{hi}"><pose>{hx:.2f} {y_mid_road:.2f} 0.009 0 0 0</pose>'
            f'<geometry><box><size>0.05 {y_line_len:.2f} 0.004</size></box></geometry>'
            f'<material><ambient>0.96 0.86 0.16 1</ambient><diffuse>0.96 0.86 0.16 1</diffuse></material></visual>'
        )

    # White cross-ticks at the 10 stopping stations
    tick_id = 0
    for cy in CORRIDORS_Y:
        for sx in (5.25, 12.75):
            tick_id += 1
            lines.append(
                f'        <visual name="stop_tick_{tick_id}"><pose>{sx:.2f} {cy:.2f} 0.0095 0 0 0</pose>'
                f'<geometry><box><size>0.06 0.42 0.004</size></box></geometry>'
                f'<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>'
            )

    lines.extend([
        '      </link>',
        '    </model>',
        '',
    ])

    rx = float(cfg["refill_station"]["x"])
    ry = float(cfg["refill_station"]["y"])
    lines.extend([
        f'    <model name="refill_station"><static>true</static><pose>{rx:.2f} {ry:.2f} 0 0 0 0</pose><link name="link">',
        '      <visual name="silo_vis"><geometry><mesh><uri>model://dual_arm_orchard/meshes/refill_silo.stl</uri></mesh></geometry>',
        '        <material><ambient>0.12 0.55 0.92 1</ambient><diffuse>0.12 0.55 0.92 1</diffuse></material></visual>',
        '      <visual name="label"><pose>-0.85 0 2.10 0.55 0 0</pose><geometry><box><size>0.90 0.44 0.015</size></box></geometry>',
        '        <material><script><uri>model://dual_arm_orchard/materials/scripts</uri><uri>model://dual_arm_orchard/materials/textures</uri><name>DualArmOrchard/Label_REFILL_5ROW</name></script></material></visual>',
        '    </link></model>',
        '',
    ])

    # Perimeter walls (matching blocked_regions wall_* 1:1)
    for reg in cfg["blocked_regions"]:
        if not reg["name"].startswith("wall_"):
            continue
        cx = 0.5 * (reg["x_min"] + reg["x_max"])
        cy = 0.5 * (reg["y_min"] + reg["y_max"])
        sx = reg["x_max"] - reg["x_min"]
        sy = reg["y_max"] - reg["y_min"]
        lines.extend([
            f'    <model name="{reg["name"]}"><static>true</static><pose>{cx:.2f} {cy:.2f} 0 0 0 0</pose><link name="link">',
            f'      <collision name="col"><pose>0 0 0.30 0 0 0</pose><geometry><box><size>{sx:.2f} {sy:.2f} 0.60</size></box></geometry></collision>',
            f'      <visual name="vis"><pose>0 0 0.30 0 0 0</pose><geometry><box><size>{sx:.2f} {sy:.2f} 0.60</size></box></geometry>',
            '        <material><ambient>0.42 0.38 0.32 1</ambient><diffuse>0.42 0.38 0.32 1</diffuse></material></visual>',
            '    </link></model>',
        ])
    lines.append('')

    # Static Obstacles
    for reg in cfg["blocked_regions"]:
        if not reg["name"].startswith("obs_"):
            continue
        cx = 0.5 * (reg["x_min"] + reg["x_max"])
        cy = 0.5 * (reg["y_min"] + reg["y_max"])
        sx = reg["x_max"] - reg["x_min"]
        sy = reg["y_max"] - reg["y_min"]
        lines.extend([
            f'    <model name="{reg["name"]}"><static>true</static><pose>{cx:.2f} {cy:.2f} 0 0 0 0</pose><link name="link">',
            f'      <collision name="col"><pose>0 0 0.18 0 0 0</pose><geometry><box><size>{sx:.2f} {sy:.2f} 0.36</size></box></geometry></collision>',
            f'      <visual name="vis"><geometry><mesh><uri>model://dual_arm_orchard/meshes/trench_barrier.stl</uri><scale>{sx:.2f} {sy:.2f} 0.36</scale></mesh></geometry>',
            '        <material><ambient>0.80 0.28 0.12 1</ambient><diffuse>0.80 0.28 0.12 1</diffuse></material></visual>',
            '    </link></model>',
        ])
    lines.append('')

    # 20 High-Detail Citrus Trees
    for ti, t in enumerate(cfg["trees"], start=1):
        tid = t["id"]
        tx, ty = float(t["x"]), float(t["y"])
        h = float(t["height_m"])
        d = float(t["canopy_diam_m"])
        trunk_s = round(h * 0.65, 3)
        can_z = round(h - 0.24 * d, 3)
        can_sz = round(d * 0.68, 3)
        rot = round((ti * 0.7) % (2.0 * math.pi), 2)
        lbl_z = round(h + 0.34, 2)
        lines.extend([
            f'    <model name="tree_{tid}"><static>true</static><pose>{tx:.2f} {ty:.2f} 0 0 0 0</pose><link name="l">',
            f'      <collision name="c"><pose>0 0 {0.5*trunk_s:.2f} 0 0 0</pose><geometry><cylinder><radius>0.08</radius><length>{trunk_s:.2f}</length></cylinder></geometry></collision>',
            '      <visual name="soil"><pose>0 0 0.005 0 0 0</pose><geometry><cylinder><radius>0.26</radius><length>0.01</length></cylinder></geometry><material><ambient>0.28 0.19 0.11 1</ambient><diffuse>0.28 0.19 0.11 1</diffuse></material></visual>',
            f'      <visual name="trunk"><pose>0 0 0 0 0 {rot}</pose><geometry><mesh><uri>model://dual_arm_orchard/meshes/citrus_trunk.stl</uri><scale>1 1 {trunk_s:.3f}</scale></mesh></geometry><material><ambient>0.42 0.26 0.12 1</ambient><diffuse>0.42 0.26 0.12 1</diffuse></material></visual>',
            f'      <visual name="canopy"><pose>0 0 {can_z:.3f} 0 0 {rot}</pose><geometry><mesh><uri>model://dual_arm_orchard/meshes/citrus_canopy.stl</uri><scale>{d:.3f} {d:.3f} {can_sz:.3f}</scale></mesh></geometry><material><ambient>0.14 0.52 0.16 1</ambient><diffuse>0.14 0.52 0.16 1</diffuse></material></visual>',
            f'      <visual name="fruits"><pose>0 0 {can_z:.3f} 0 0 {rot}</pose><geometry><mesh><uri>model://dual_arm_orchard/meshes/citrus_fruits.stl</uri><scale>{d:.3f} {d:.3f} {can_sz:.3f}</scale></mesh></geometry><material><ambient>0.68 0.85 0.15 1</ambient><diffuse>0.68 0.85 0.15 1</diffuse></material></visual>',
            f'      <visual name="label"><pose>0 0 {lbl_z:.2f} 0.55 0 0</pose><geometry><box><size>0.82 0.40 0.015</size></box></geometry><material><script><uri>model://dual_arm_orchard/materials/scripts</uri><uri>model://dual_arm_orchard/materials/textures</uri><name>DualArmOrchard/Label_{tid}_5ROW</name></script></material></visual>',
            '    </link></model>',
        ])

    lines.extend([
        '  </world>',
        '</sdf>',
    ])

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[WRITE] {out_path}")


def append_5row_labels(cfg):
    tex_dir = os.path.join(PKG_DIR, "materials", "textures")
    mat_path = os.path.join(PKG_DIR, "materials", "scripts", "tree_labels.material")
    os.makedirs(tex_dir, exist_ok=True)

    with open(mat_path, "r", encoding="utf-8") as f:
        mat_txt = f.read()

    new_blocks = []
    # Generate dedicated 5-row coordinate signboards (Label_T01_5ROW..Label_T20_5ROW)
    for t in cfg["trees"]:
        tid = t["id"]
        mat_name = f"DualArmOrchard/Label_{tid}_5ROW"
        fname = f"label_{tid}_5ROW.png"
        sub = f"({float(t['x']):.2f}, {float(t['y']):.2f})"
        render_signboard(os.path.join(tex_dir, fname), tid, sub, "#1b5e20", "#1b5e20")
        if mat_name not in mat_txt:
            new_blocks.append(
                f"material {mat_name}\n{{\n  technique\n  {{\n    pass\n    {{\n      lighting off\n"
                f"      texture_unit\n      {{\n        texture {fname}\n      }}\n    }}\n  }}\n}}\n"
            )

    rx = float(cfg["refill_station"]["x"])
    ry = float(cfg["refill_station"]["y"])
    rf_mat = "DualArmOrchard/Label_REFILL_5ROW"
    if rf_mat not in mat_txt:
        fname = "label_REFILL_5ROW.png"
        render_signboard(os.path.join(tex_dir, fname), "REFILL", f"({rx:.2f}, {ry:.2f})", "#0d47a1", "#0d47a1")
        new_blocks.append(
            f"material {rf_mat}\n{{\n  technique\n  {{\n    pass\n    {{\n      lighting off\n"
            f"      texture_unit\n      {{\n        texture {fname}\n      }}\n    }}\n  }}\n}}\n"
        )

    if new_blocks:
        with open(mat_path, "a", encoding="utf-8") as f:
            f.write("\n" + "\n".join(new_blocks))
        print(f"[UPDATE] Appended {len(new_blocks)} label materials to {mat_path}")
    else:
        print("[INFO] All 5row label materials already present.")


def main():
    base_cfg = build_base_5row_cfg()
    sel_cfg = make_selective_cfg(base_cfg)
    dyn_cfg = copy.deepcopy(sel_cfg)
    dyn_cfg["arena"]["scenario_name"] = "5row_dynamic"
    dyn_cfg["dynamic_obstacles"] = [
        {
            "name": "dyn_obs_1",
            "x_min": 6.69,
            "y_min": 6.20,
            "x_max": 7.59,
            "y_max": 7.40,
            "height_m": 0.55,
            "trigger_x_min": 2.00,
            "trigger_y_min": 6.00,
            "trigger_x_max": 4.20,
            "trigger_y_max": 7.60,
            "require_after_goal": "REFILL_STATION",
            "target_goal_hint": "STOP_3",
        },
        {
            "name": "dyn_obs_2",
            "x_min": 1.15,
            "y_min": 4.55,
            "x_max": 2.35,
            "y_max": 5.45,
            "height_m": 0.55,
            "trigger_x_min": 1.00,
            "trigger_y_min": 2.10,
            "trigger_x_max": 2.35,
            "trigger_y_max": 3.10,
            "require_after_goal": "STOP_1",
            "target_goal_hint": "STOP_2",
        },
    ]

    dump_yaml(base_cfg, os.path.join(PKG_DIR, "config", "orchard_5corridors_full.yaml"))
    dump_yaml(sel_cfg, os.path.join(PKG_DIR, "config", "orchard_5corridors_selective.yaml"))
    dump_yaml(dyn_cfg, os.path.join(PKG_DIR, "config", "orchard_5corridors_dynamic.yaml"))
    generate_5row_world(base_cfg, os.path.join(PKG_DIR, "worlds", "orchard_5corridors.world"))
    append_5row_labels(base_cfg)


if __name__ == "__main__":
    main()
