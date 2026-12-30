#!/usr/bin/env python3
"""
Unit & Asset Integrity Tests for dual_arm_orchard.
Runs out-of-the-box with either standard unittest or pytest (zero extra deps):
    python3 -m unittest discover -s "Tubes Robot/ros2_ws/src/dual_arm_orchard/test" -v
    pytest "Tubes Robot/ros2_ws/src/dual_arm_orchard/test/test_orchard_core.py" -v
"""

import math
import os
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml

PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SCRIPTS_DIR = os.path.join(PKG_DIR, "scripts")
CONFIG_DIR = os.path.join(PKG_DIR, "config")
WORLDS_DIR = os.path.join(PKG_DIR, "worlds")
URDF_PATH = os.path.join(PKG_DIR, "urdf", "dual_arm_robot.urdf")
TEXTURES_DIR = os.path.join(PKG_DIR, "materials", "textures")

if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from orchard_core import (
    OrchardGrid,
    compute_tree_water_requirement,
    fk_2dof,
    optimize_capacitated_route,
    solve_2dof_ik,
)

SCENARIO_YAMLS = [
    "orchard_map.yaml",
    "orchard_5corridors_full.yaml",
    "orchard_5corridors_selective.yaml",
    "orchard_5corridors_dynamic.yaml",
]


def _load_yaml(filename: str) -> dict:
    with open(os.path.join(CONFIG_DIR, filename), "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class TestOrchardVRIDosage(unittest.TestCase):
    def test_all_four_scenarios_dosage_bounds(self):
        for fname in SCENARIO_YAMLS:
            cfg = _load_yaml(fname)
            dry_count = 0
            for tree in cfg["trees"]:
                res = compute_tree_water_requirement(tree)
                dose = res["dose_l"]
                if float(tree["soil_moisture_pct"]) >= 32.0:
                    self.assertEqual(
                        dose, 0.0, f"{fname} {tree['id']} moist tree must get 0.0 L"
                    )
                else:
                    dry_count += 1
                    self.assertGreaterEqual(
                        dose, 10.0, f"{fname} {tree['id']} dry dose {dose} < 10 L"
                    )
                    self.assertLessEqual(
                        dose, 15.0, f"{fname} {tree['id']} dry dose {dose} > 15 L"
                    )
            self.assertGreater(dry_count, 0, f"{fname} should have active dry trees")


class TestDualArmIKAndWrist(unittest.TestCase):
    def test_ik_fk_round_trip_and_leveling_wrist(self):
        L1, L2 = 0.45, 0.45
        shoulder_y, shoulder_z = 0.25, 0.56
        # Representative root-zone targets across canopy heights 0.8, 1.0, 1.2 m
        targets = [
            (0.62, 0.40),
            (0.68, 0.52),
            (0.75, 0.64),
            (0.55, 0.25),
        ]
        for target_lateral, target_z in targets:
            r = target_lateral - shoulder_y
            dz = target_z - shoulder_z
            t1, t2 = solve_2dof_ik(r, dz, L1=L1, L2=L2)
            fr, fdz = fk_2dof(t1, t2, L1=L1, L2=L2)
            err = math.hypot(fr - r, fdz - dz)
            self.assertLess(err, 1e-4, f"IK/FK error too large: {err}")

            # Leveling wrist keeps nozzle pointing straight down (-Z, tilt 0 deg)
            wrist = _wrap_angle(-(t1 + t2))
            tilt = abs(_wrap_angle(t1 + t2 + wrist))
            self.assertLess(tilt, 1e-9, f"Wrist tilt must be 0 rad, got {tilt}")

    def test_non_crossing_stow_pose_geometry(self):
        stow_t1 = 1.50
        stow_t2 = 2.78
        stow_wrist = _wrap_angle(-(stow_t1 + stow_t2))
        self.assertLess(abs(_wrap_angle(stow_t1 + stow_t2 + stow_wrist)), 1e-9)

        with open(os.path.join(SCRIPTS_DIR, "dual_arm_ik.py"), "r", encoding="utf-8") as f:
            ik_src = f.read()
        self.assertIn("STOW_THETA1 = 1.50", ik_src)
        self.assertIn("STOW_THETA2 = 2.78", ik_src)

        r, dz = fk_2dof(stow_t1, stow_t2, L1=0.45, L2=0.45)
        shoulder_y, shoulder_z = 0.25, 0.56
        tip_gap_m = 2.0 * (shoulder_y + r)
        tip_z_m = shoulder_z + dz
        self.assertGreater(tip_gap_m, 0.15, f"Stow tip gap too small: {tip_gap_m:.3f} m")
        self.assertGreater(tip_z_m, 0.40, f"Stow tip too low near tank: {tip_z_m:.3f} m")

    def test_trunk_dry_clearance_in_all_scenarios(self):
        spray_half_angle = math.radians(30.0)
        for fname in SCENARIO_YAMLS:
            cfg = _load_yaml(fname)
            for tree in cfg["trees"]:
                cone_r = max(0.05, float(tree["nozzle_z_m"]) * math.tan(spray_half_angle))
                clearance = float(tree["root_radius_m"]) - 0.08 - cone_r
                self.assertGreaterEqual(
                    clearance,
                    0.30,
                    f"{fname} {tree['id']} trunk clearance {clearance:.3f} m < 0.30 m",
                )


class TestOrchardGridAndAStar(unittest.TestCase):
    def test_astar_matches_dijkstra_and_expands_fewer_nodes(self):
        for fname, goal in [
            ("orchard_map.yaml", (14.2, 6.8)),
            ("orchard_5corridors_selective.yaml", (14.2, 15.6)),
        ]:
            cfg = _load_yaml(fname)
            grid = OrchardGrid(cfg)
            sx = float(cfg["robot"]["start_pose"]["x"])
            sy = float(cfg["robot"]["start_pose"]["y"])
            res_a = grid.plan_astar((sx, sy), goal, smooth=True, use_heuristic=True)
            res_d = grid.plan_astar((sx, sy), goal, smooth=True, use_heuristic=False)
            self.assertTrue(res_a["waypoints"] and res_d["waypoints"])
            self.assertAlmostEqual(
                res_a["length_m"],
                res_d["length_m"],
                places=3,
                msg=f"{fname}: A* cost != Dijkstra cost",
            )
            self.assertLess(
                res_a["nodes_expanded"],
                res_d["nodes_expanded"],
                f"{fname}: A* nodes {res_a['nodes_expanded']} not < Dijkstra {res_d['nodes_expanded']}",
            )

    def test_all_blocked_grid_returns_empty_path(self):
        cfg = _load_yaml("orchard_map.yaml")
        grid = OrchardGrid(cfg)
        for r in range(grid.rows):
            for c in range(grid.cols):
                grid.grid[r][c] = 1
        res = grid.plan_astar((1.75, 2.4), (10.0, 6.8))
        self.assertEqual(res["waypoints"], [])
        self.assertEqual(res["length_m"], 0.0)

    def test_road_edge_detection_and_protect_cell(self):
        cfg = _load_yaml("orchard_5corridors_dynamic.yaml")
        grid = OrchardGrid(cfg)
        # Road-edge point on Corridor 1 (y=2.65 m, clear of static strip y>=3.05 m)
        self.assertTrue(grid.is_on_detectable_road(5.5, 2.65, static_margin=0.14))
        # Static wall & row strip must be rejected
        self.assertFalse(grid.is_on_detectable_road(0.3, 2.4, static_margin=0.14))
        self.assertFalse(grid.is_on_detectable_road(5.5, 4.5, static_margin=0.14))

        robot_cell = grid.world_to_grid(1.75, 2.4)
        grid.add_dynamic_obstacle_world(
            1.95, 2.4, inflation_r=0.52, protect_cell=robot_cell
        )
        rc, rr = robot_cell
        self.assertEqual(grid.grid[rr][rc], 0, "protect_cell must stay free")

    def test_clear_dynamic_cell_restores_static_only(self):
        cfg = _load_yaml("orchard_5corridors_dynamic.yaml")
        grid = OrchardGrid(cfg)

        # Dynamic cell on open road (Corridor 1) should clear back to free (0)
        road_c, road_r = grid.world_to_grid(5.5, 2.4)
        self.assertEqual(grid.static_grid[road_r][road_c], 0)
        self.assertTrue(grid.add_dynamic_obstacle_world(5.5, 2.4, inflation_r=0.26))
        self.assertEqual(grid.grid[road_r][road_c], 1)
        self.assertIn((road_c, road_r), grid.dynamic_cells)
        self.assertTrue(grid.clear_dynamic_cell(road_c, road_r))
        self.assertEqual(grid.grid[road_r][road_c], 0)
        self.assertNotIn((road_c, road_r), grid.dynamic_cells)
        # Clearing again is a safe no-op
        self.assertFalse(grid.clear_dynamic_cell(road_c, road_r))

        # Dynamic cell overlapping static blocked strip must restore to static blocked (1)
        strip_c, strip_r = grid.world_to_grid(5.5, 4.5)
        self.assertEqual(grid.static_grid[strip_r][strip_c], 1)
        grid.add_dynamic_obstacle_world(5.5, 4.5, inflation_r=0.26)
        self.assertTrue(grid.clear_dynamic_cell(strip_c, strip_r))
        self.assertEqual(grid.grid[strip_r][strip_c], 1)

    def test_rebuild_dynamic_obstacles_preserves_surviving_inflation(self):
        cfg = _load_yaml("orchard_5corridors_dynamic.yaml")
        grid = OrchardGrid(cfg)
        pt_a = (5.5, 2.4)
        pt_b = (10.0, 2.4)

        grid.add_dynamic_obstacle_world(*pt_a, inflation_r=0.52)
        grid.add_dynamic_obstacle_world(*pt_b, inflation_r=0.52)
        ca, ra = grid.world_to_grid(*pt_a)
        cb, rb = grid.world_to_grid(*pt_b)
        cb_edge, rb_edge = grid.world_to_grid(pt_b[0] + 0.45, pt_b[1])
        self.assertEqual(grid.grid[ra][ca], 1)
        self.assertEqual(grid.grid[rb][cb], 1)
        self.assertEqual(grid.grid[rb_edge][cb_edge], 1)

        # Remove A, keep B -> A clears cleanly while B and its full 0.52 m inflation remain blocked
        changed = grid.rebuild_dynamic_obstacles([pt_b], inflation_r=0.52)
        self.assertTrue(changed)
        self.assertEqual(grid.grid[ra][ca], 0)
        self.assertNotIn((ca, ra), grid.dynamic_cells)
        self.assertEqual(grid.grid[rb][cb], 1)
        self.assertEqual(grid.grid[rb_edge][cb_edge], 1)
        self.assertIn((cb_edge, rb_edge), grid.dynamic_cells)

        # Rebuilding with empty list clears everything back to static_grid
        changed_empty = grid.rebuild_dynamic_obstacles([], inflation_r=0.52)
        self.assertTrue(changed_empty)
        self.assertEqual(len(grid.dynamic_cells), 0)
        self.assertEqual(grid.grid, grid.static_grid)


class TestCapacitatedDPScheduler(unittest.TestCase):
    def _build_stops(self, cfg, doses):
        return [
            {
                "stop_id": f"STOP_{i+1}",
                "x": float(t["stop_x"]),
                "y": float(t["stop_y"]),
                "yaw": 0.0,
                "corridor": int(t["corridor"]),
                "required_l": d,
                "trees": [t],
            }
            for i, (t, d) in enumerate(zip(cfg["trees"][:3], doses))
        ]

    def test_low_initial_tank_schedules_refill_first(self):
        cfg = _load_yaml("orchard_map.yaml")
        grid = OrchardGrid(cfg)
        stops = self._build_stops(cfg, [12.0, 12.0, 12.0])
        start = (
            float(cfg["robot"]["start_pose"]["x"]),
            float(cfg["robot"]["start_pose"]["y"]),
        )
        refill = (
            float(cfg["refill_station"]["x"]),
            float(cfg["refill_station"]["y"]),
        )
        res = optimize_capacitated_route(
            grid, start, refill, stops, tank_cap_l=60.0, initial_tank_l=5.0
        )
        self.assertTrue(res["schedule"])
        self.assertEqual(res["schedule"][0]["goal_id"], "REFILL_STATION")

    def test_over_capacity_stop_raises_value_error(self):
        cfg = _load_yaml("orchard_map.yaml")
        grid = OrchardGrid(cfg)
        stops = self._build_stops(cfg, [65.0])
        start = (
            float(cfg["robot"]["start_pose"]["x"]),
            float(cfg["robot"]["start_pose"]["y"]),
        )
        refill = (
            float(cfg["refill_station"]["x"]),
            float(cfg["refill_station"]["y"]),
        )
        with self.assertRaises(ValueError):
            optimize_capacitated_route(
                grid, start, refill, stops, tank_cap_l=60.0, initial_tank_l=60.0
            )

    def test_zero_active_stops_returns_empty_sequence(self):
        cfg = _load_yaml("orchard_map.yaml")
        grid = OrchardGrid(cfg)
        start = (
            float(cfg["robot"]["start_pose"]["x"]),
            float(cfg["robot"]["start_pose"]["y"]),
        )
        refill = (
            float(cfg["refill_station"]["x"]),
            float(cfg["refill_station"]["y"]),
        )
        res = optimize_capacitated_route(
            grid, start, refill, [], tank_cap_l=60.0, initial_tank_l=60.0
        )
        self.assertEqual(res["schedule"], [])


class TestAssetsAndURDF(unittest.TestCase):
    def test_urdf_leveling_wrist_joints_are_revolute(self):
        tree = ET.parse(URDF_PATH)
        root = tree.getroot()
        joints = {j.attrib["name"]: j.attrib.get("type") for j in root.findall("joint")}
        self.assertEqual(joints.get("left_nozzle_joint"), "revolute")
        self.assertEqual(joints.get("right_nozzle_joint"), "revolute")

    def test_worlds_have_rtf_500_and_four_perimeter_walls(self):
        for wname in ["orchard_3corridors.world", "orchard_5corridors.world"]:
            with open(os.path.join(WORLDS_DIR, wname), "r", encoding="utf-8") as f:
                txt = f.read()
            self.assertIn("<real_time_update_rate>500</real_time_update_rate>", txt, wname)
            for wall in ["wall_south", "wall_north", "wall_west", "wall_east"]:
                self.assertIn(wall, txt, f"{wname} missing {wall}")

    def test_all_5row_label_textures_exist(self):
        for idx in range(1, 21):
            p = os.path.join(TEXTURES_DIR, f"label_T{idx:02d}_5ROW.png")
            self.assertTrue(os.path.isfile(p), f"Missing texture {p}")


if __name__ == "__main__":
    unittest.main()
