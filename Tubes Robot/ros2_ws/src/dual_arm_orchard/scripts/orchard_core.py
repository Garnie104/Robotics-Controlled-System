#!/usr/bin/env python3
"""
Shared Engineering Mathematics & Planning Core for Dual-Arm Orchard Robot:
1. First-principles soil-water balance Variable-Rate Irrigation (VRI)
2. 2-DoF Planar Elbow-Up Inverse Kinematics & Manipulability
3. C-space Inflated 2D Grid A* + Line-of-Sight (LOS) Path Smoothing
4. Global Capacitated Route Optimizer (Exact Pareto DP over stops + refill)
"""

import heapq
import math
import time


def compute_tree_water_requirement(tree: dict) -> dict:
    """
    Physical soil-water balance irrigation calculation per tree:
      A_root = 2 * pi * R_root * w_r
      d_def  = ((theta_target - theta_curr) / 100.0) * Z_r * 1000.0   [mm]
      V_req  = (A_root * d_def) / eta                                [L]
    """
    r_root = float(tree["root_radius_m"])
    w_r = float(tree["root_band_width_m"])
    z_r = float(tree["root_depth_m"])
    theta_curr = float(tree["soil_moisture_pct"])
    theta_tgt = float(tree["target_moisture_pct"])
    eta = float(tree["app_efficiency"])

    root_area_m2 = 2.0 * math.pi * r_root * w_r
    deficit_mm = max(0.0, ((theta_tgt - theta_curr) / 100.0) * z_r * 1000.0)
    dose_l = (root_area_m2 * deficit_mm) / max(eta, 1e-6)
    return {
        "root_area_m2": round(root_area_m2, 4),
        "deficit_mm": round(deficit_mm, 3),
        "dose_l": round(dose_l, 3),
    }


def solve_2dof_ik(r: float, dz: float, L1: float = 0.45, L2: float = 0.45):
    """
    Two-Link Planar Manipulator Inverse Kinematics (Elbow-Up configuration).
    (r, dz) in shoulder plane: r = outward lateral reach, dz = vertical offset.
    Returns (theta1_rad, theta2_rad).
    """
    d = math.hypot(r, dz)
    max_reach = (L1 + L2) - 0.01
    if d > max_reach:
        scale = max_reach / d
        r *= scale
        dz *= scale
        d = max_reach
    elif d < 0.05:
        r = 0.05
        dz = 0.0
        d = 0.05

    cos_t2 = (d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_t2 = max(-1.0, min(1.0, cos_t2))
    theta2 = -math.acos(cos_t2)  # negative -> elbow-up above ground/canopy

    k1 = L1 + L2 * math.cos(theta2)
    k2 = L2 * math.sin(theta2)
    theta1 = math.atan2(dz, r) - math.atan2(k2, k1)
    return theta1, theta2


def fk_2dof(theta1: float, theta2: float, L1: float = 0.45, L2: float = 0.45):
    r = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    dz = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)
    return r, dz


def manipulability_2dof(theta2: float, L1: float = 0.45, L2: float = 0.45) -> float:
    """Planar 2-link manipulability index |det(J)| = L1 * L2 * |sin(theta2)|."""
    return abs(L1 * L2 * math.sin(theta2))


class OrchardGrid:
    """C-space inflated 2D occupancy grid with A* and LOS string-pulling."""

    def __init__(self, cfg: dict):
        arena = cfg["arena"]
        self.width_m = float(arena["width"])
        self.height_m = float(arena["height"])
        self.res = float(arena["resolution"])
        self.inflation_r = float(arena.get("robot_inflation_radius", 0.34))
        self.cols = int(round(self.width_m / self.res))
        self.rows = int(round(self.height_m / self.res))

        self.raw_grid = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        self.grid = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        self.dynamic_grid = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        self.dynamic_cells = set()
        self.soft_cost = [[0.0 for _ in range(self.cols)] for _ in range(self.rows)]
        self.static_blocked_regions = list(cfg["blocked_regions"])
        self._build_grids(self.static_blocked_regions)
        self.static_grid = [row[:] for row in self.grid]

    def _build_grids(self, blocked_regions):
        inf = self.inflation_r
        for reg in blocked_regions:
            x_min = float(reg["x_min"])
            y_min = float(reg["y_min"])
            x_max = float(reg["x_max"])
            y_max = float(reg["y_max"])
            for r in range(self.rows):
                cy = (r + 0.5) * self.res
                for c in range(self.cols):
                    cx = (c + 0.5) * self.res
                    if x_min <= cx <= x_max and y_min <= cy <= y_max:
                        self.raw_grid[r][c] = 1
                    # Exact Euclidean distance to rectangle for C-space inflation
                    dx = max(x_min - cx, 0.0, cx - x_max)
                    dy = max(y_min - cy, 0.0, cy - y_max)
                    if math.hypot(dx, dy) <= inf:
                        self.grid[r][c] = 1

        # Strong centering potential so robot stays dead-center on the dedicated straight roads
        for r in range(self.rows):
            for c in range(self.cols):
                if self.grid[r][c] == 1:
                    continue
                min_d = 99
                for dr in range(-2, 3):
                    for dc in range(-2, 3):
                        nr, nc = r + dr, c + dc
                        if 0 <= nr < self.rows and 0 <= nc < self.cols:
                            if self.grid[nr][nc] == 1:
                                min_d = min(min_d, max(abs(dr), abs(dc)))
                if min_d == 1:
                    self.soft_cost[r][c] = 0.80
                elif min_d == 2:
                    self.soft_cost[r][c] = 0.25

    def world_to_grid(self, x: float, y: float):
        c = max(0, min(self.cols - 1, int(x / self.res)))
        r = max(0, min(self.rows - 1, int(y / self.res)))
        return (c, r)

    def grid_to_world(self, c: int, r: int):
        return ((c + 0.5) * self.res, (r + 0.5) * self.res)

    def is_cell_blocked(self, c: int, r: int) -> bool:
        if not (0 <= c < self.cols and 0 <= r < self.rows):
            return True
        return self.grid[r][c] == 1

    def is_on_static_road(self, wx: float, wy: float) -> bool:
        """True if (wx, wy) lies strictly inside a road cell free in the initial static map."""
        if not (0.0 <= wx < self.width_m and 0.0 <= wy < self.height_m):
            return False
        c, r = self.world_to_grid(wx, wy)
        return self.static_grid[r][c] == 0

    def is_on_detectable_road(self, wx: float, wy: float, static_margin: float = 0.14) -> bool:
        """True if (wx, wy) is inside the arena and at least static_margin away from every static blocked region.
        Filters static walls/curbs/obstacles (despite LiDAR Gaussian noise) while allowing road-edge dynamic crates.
        """
        if not (0.0 <= wx < self.width_m and 0.0 <= wy < self.height_m):
            return False
        for reg in self.static_blocked_regions:
            dx = max(float(reg["x_min"]) - wx, 0.0, wx - float(reg["x_max"]))
            dy = max(float(reg["y_min"]) - wy, 0.0, wy - float(reg["y_max"]))
            if math.hypot(dx, dy) < static_margin:
                return False
        return True

    def add_dynamic_obstacle_world(self, wx: float, wy: float, inflation_r: float = None, protect_cell=None) -> bool:
        """Mark road cells within inflation_r of a LiDAR-detected hit. Returns True if any new cell was blocked."""
        if inflation_r is None:
            inflation_r = self.inflation_r
        rad_cells = int(math.ceil(inflation_r / self.res)) + 1
        c0, r0 = self.world_to_grid(wx, wy)
        added = False
        for r in range(max(0, r0 - rad_cells), min(self.rows, r0 + rad_cells + 1)):
            cy = (r + 0.5) * self.res
            for c in range(max(0, c0 - rad_cells), min(self.cols, c0 + rad_cells + 1)):
                if protect_cell is not None and (c, r) == protect_cell:
                    continue
                cx = (c + 0.5) * self.res
                if math.hypot(cx - wx, cy - wy) <= inflation_r:
                    if self.dynamic_grid[r][c] == 0:
                        self.dynamic_grid[r][c] = 1
                        self.dynamic_cells.add((c, r))
                        if self.grid[r][c] == 0:
                            self.grid[r][c] = 1
                            added = True
        return added

    def clear_dynamic_cell(self, c: int, r: int) -> bool:
        """Restore a single dynamically marked cell back to its static occupancy state."""
        if not (0 <= c < self.cols and 0 <= r < self.rows):
            return False
        if (c, r) not in self.dynamic_cells:
            return False
        self.dynamic_cells.discard((c, r))
        self.dynamic_grid[r][c] = 0
        self.grid[r][c] = self.static_grid[r][c]
        return True

    def rebuild_dynamic_obstacles(self, raw_hits, inflation_r: float = None, protect_cell=None) -> bool:
        """Reset dynamic layer to static_grid and re-inflate all surviving raw hit points.
        Prevents grazing rays from stripping safety inflation around still-present obstacles.
        Returns True if the occupied dynamic cell set changed.
        """
        prev_cells = set(self.dynamic_cells)
        self.dynamic_grid = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        self.dynamic_cells = set()
        self.grid = [row[:] for row in self.static_grid]
        for wx, wy in raw_hits:
            self.add_dynamic_obstacle_world(wx, wy, inflation_r=inflation_r, protect_cell=protect_cell)
        return self.dynamic_cells != prev_cells

    def is_segment_blocked(self, p0, p1) -> bool:
        """Check whether segment p0->p1 intersects any currently blocked (static or dynamic) cell."""
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        steps = max(2, int(math.ceil(dist / (self.res * 0.5))))
        for i in range(steps + 1):
            t = i / float(steps)
            x = p0[0] + t * (p1[0] - p0[0])
            y = p0[1] + t * (p1[1] - p0[1])
            c, r = self.world_to_grid(x, y)
            if self.grid[r][c] == 1:
                return True
        return False

    def _nearest_free_cell(self, cell):
        c0, r0 = cell
        if self.grid[r0][c0] == 0:
            return cell
        best = None
        best_d = 1e9
        for r in range(self.rows):
            for c in range(self.cols):
                if self.grid[r][c] == 0:
                    d = (c - c0) ** 2 + (r - r0) ** 2
                    if d < best_d:
                        best_d = d
                        best = (c, r)
        return best

    def _smooth_los(self, pts):
        """Simplify strictly collinear intermediate points while keeping 90-deg road turns sharp."""
        if len(pts) <= 2:
            return pts
        simplified = [pts[0]]
        for i in range(1, len(pts) - 1):
            vx1 = pts[i][0] - simplified[-1][0]
            vy1 = pts[i][1] - simplified[-1][1]
            vx2 = pts[i + 1][0] - pts[i][0]
            vy2 = pts[i + 1][1] - pts[i][1]
            if abs(vx1 * vy2 - vy1 * vx2) > 1e-4 or (vx1 * vx2 + vy1 * vy2) < 0:
                simplified.append(pts[i])
        simplified.append(pts[-1])
        return simplified

    def compute_distance_matrix(self, coords: list) -> list:
        """
        Multi-target 4-connected orthogonal Dijkstra from each node
        so all planned paths follow the dedicated straight roads cleanly.
        """
        m = len(coords)
        dist_mat = [[0.0] * m for _ in range(m)]
        cells = [self._nearest_free_cell(self.world_to_grid(x, y)) for (x, y) in coords]
        motions = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        ]

        for i in range(m - 1):
            start = cells[i]
            targets_needed = {cells[j]: j for j in range(i + 1, m)}
            remaining = set(targets_needed.keys())
            open_heap = [(0.0, start)]
            g_score = {start: 0.0}
            came_from = {}
            closed = set()

            while open_heap and remaining:
                g_cur, current = heapq.heappop(open_heap)
                if current in closed:
                    continue
                closed.add(current)
                remaining.discard(current)
                if not remaining:
                    break
                cx, cy = current
                for dx, dy, step_cost in motions:
                    nx, ny = cx + dx, cy + dy
                    if not (0 <= nx < self.cols and 0 <= ny < self.rows):
                        continue
                    if self.grid[ny][nx] == 1:
                        continue
                    nb = (nx, ny)
                    tg = g_cur + step_cost + self.soft_cost[ny][nx]
                    if tg < g_score.get(nb, float("inf")):
                        came_from[nb] = current
                        g_score[nb] = tg
                        heapq.heappush(open_heap, (tg, nb))

            for j in range(i + 1, m):
                goal = cells[j]
                if goal not in came_from and goal != start:
                    dist_mat[i][j] = dist_mat[j][i] = 1e6
                    continue
                path_cells = []
                cur = goal
                while cur in came_from:
                    path_cells.append(cur)
                    cur = came_from[cur]
                path_cells.append(start)
                path_cells.reverse()
                pts = [self.grid_to_world(c, r) for (c, r) in path_cells]
                pts[0] = (float(coords[i][0]), float(coords[i][1]))
                pts[-1] = (float(coords[j][0]), float(coords[j][1]))
                sm = self._smooth_los(pts)
                d = sum(
                    math.hypot(sm[k + 1][0] - sm[k][0], sm[k + 1][1] - sm[k][1])
                    for k in range(len(sm) - 1)
                )
                dist_mat[i][j] = dist_mat[j][i] = d
        return dist_mat

    def plan_astar(self, start_xy, goal_xy, smooth: bool = True, use_heuristic: bool = True) -> dict:
        t0 = time.perf_counter()
        start = self._nearest_free_cell(self.world_to_grid(*start_xy))
        goal = self._nearest_free_cell(self.world_to_grid(*goal_xy))
        if start is None or goal is None:
            return {
                "waypoints": [],
                "raw_length_m": 0.0,
                "length_m": 0.0,
                "compute_time_ms": (time.perf_counter() - t0) * 1000.0,
                "nodes_expanded": 0,
                "explored_cells": [],
            }

        open_heap = []
        heapq.heappush(open_heap, (0.0, 0.0, start))
        came_from = {}
        g_score = {start: 0.0}
        closed = set()
        nodes_expanded = 0

        # 4-connected orthogonal road-following A* with Manhattan heuristic
        motions = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        ]

        def heuristic(a, b):
            if not use_heuristic:
                return 0.0
            return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))

        found = False
        while open_heap:
            _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            nodes_expanded += 1
            if current == goal:
                found = True
                break

            cx, cy = current
            for dx, dy, step_cost in motions:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < self.cols and 0 <= ny < self.rows):
                    continue
                if self.grid[ny][nx] == 1:
                    continue
                neighbor = (nx, ny)
                tg = g_score[current] + step_cost + self.soft_cost[ny][nx]
                if tg < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tg
                    heapq.heappush(open_heap, (tg + heuristic(neighbor, goal), -tg, neighbor))

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if not found:
            return {
                "waypoints": [],
                "raw_length_m": 0.0,
                "length_m": 0.0,
                "compute_time_ms": elapsed_ms,
                "nodes_expanded": nodes_expanded,
                "explored_cells": [self.grid_to_world(c, r) for (c, r) in closed],
            }

        cells = []
        cur = goal
        while cur in came_from:
            cells.append(cur)
            cur = came_from[cur]
        cells.append(start)
        cells.reverse()

        raw_pts = [self.grid_to_world(c, r) for (c, r) in cells]
        raw_pts[0] = (float(start_xy[0]), float(start_xy[1]))
        raw_pts[-1] = (float(goal_xy[0]), float(goal_xy[1]))

        raw_len = sum(
            math.hypot(raw_pts[i + 1][0] - raw_pts[i][0], raw_pts[i + 1][1] - raw_pts[i][1])
            for i in range(len(raw_pts) - 1)
        )

        pts = self._smooth_los(raw_pts) if smooth else raw_pts
        # Remove starting point if identical to robot current position
        if len(pts) > 1 and math.hypot(pts[0][0] - start_xy[0], pts[0][1] - start_xy[1]) < 0.05:
            pts_out = pts[1:]
        else:
            pts_out = pts

        smooth_len = 0.0
        prev = start_xy
        for p in pts_out:
            smooth_len += math.hypot(p[0] - prev[0], p[1] - prev[1])
            prev = p

        return {
            "waypoints": pts_out,
            "raw_length_m": raw_len,
            "length_m": smooth_len,
            "compute_time_ms": elapsed_ms,
            "nodes_expanded": nodes_expanded,
            "explored_cells": [self.grid_to_world(c, r) for (c, r) in closed],
        }


def build_stops_from_cfg(cfg: dict) -> list:
    """Group active (dry) trees by physical stopping coordinate (stop_x, stop_y) and compute VRI dose.
    Moist trees (dose_l <= 0.05 L) are skipped so A* only routes to stops that actually need water.
    """
    grouped = []
    seen = {}
    for t in cfg["trees"]:
        vri = compute_tree_water_requirement(t)
        t_enriched = dict(t)
        t_enriched.update(vri)
        t_enriched["needs_water"] = (vri["dose_l"] > 0.05)
        if not t_enriched["needs_water"]:
            continue
        key = (round(float(t["stop_x"]), 3), round(float(t["stop_y"]), 3))
        if key not in seen:
            entry = {
                "stop_id": f"STOP_{len(grouped) + 1}",
                "x": key[0],
                "y": key[1],
                "yaw": 0.0,
                "corridor": int(t["corridor"]),
                "trees": [],
                "required_l": 0.0,
            }
            seen[key] = entry
            grouped.append(entry)
        seen[key]["trees"].append(t_enriched)
        seen[key]["required_l"] = round(seen[key]["required_l"] + vri["dose_l"], 3)
    return grouped


def _pareto_insert(states_list, tank_rem: float, dist: float, latency_sum: float, trace: list):
    """
    Maintain non-dominated Pareto front (higher tank_rem, lower dist),
    using cumulative stop service latency as a general tie-breaker on equal-distance paths.
    """
    for t_s, d_s, l_s, _ in states_list:
        if t_s >= tank_rem - 1e-6:
            if d_s < dist - 1e-4 or (abs(d_s - dist) <= 1e-4 and l_s <= latency_sum + 1e-4):
                return
    filtered = [
        item for item in states_list
        if not (
            tank_rem >= item[0] - 1e-6
            and (
                dist < item[1] - 1e-4
                or (abs(dist - item[1]) <= 1e-4 and latency_sum <= item[2] + 1e-4)
            )
        )
    ]
    filtered.append((tank_rem, dist, latency_sum, trace))
    states_list[:] = filtered


def _arrival_tangent(prev_xy: tuple, waypoints: list) -> tuple:
    """Extract the incoming motion direction (dx, dy) from the last non-trivial A* segment."""
    pts = [prev_xy] + list(waypoints or [])
    for idx in range(len(pts) - 1, 0, -1):
        dx = pts[idx][0] - pts[idx - 1][0]
        dy = pts[idx][1] - pts[idx - 1][1]
        if math.hypot(dx, dy) > 0.15:
            return (dx, dy)
    if len(pts) >= 2:
        dx = pts[-1][0] - pts[0][0]
        dy = pts[-1][1] - pts[0][1]
        if math.hypot(dx, dy) > 1e-6:
            return (dx, dy)
    return (1.0, 0.0)


def _symmetric_stop_yaw(stop: dict, arrival_dx: float, arrival_dy: float) -> float:
    """
    Align the robot perpendicular to the stop->tree vector (so lateral dual arms face trees cleanly),
    picking whichever of the two 180-deg symmetric orientations best matches the actual A* arrival vector.
    """
    tree_dy = sum(abs(float(t["y"]) - stop["y"]) for t in stop["trees"]) / max(len(stop["trees"]), 1)
    tree_abs_dx = sum(abs(float(t["x"]) - stop["x"]) for t in stop["trees"]) / max(len(stop["trees"]), 1)
    arr_yaw = math.atan2(arrival_dy, arrival_dx)
    if tree_dy >= tree_abs_dx:
        candidates = (0.0, math.pi)
    else:
        candidates = (math.pi / 2.0, -math.pi / 2.0)
    return min(candidates, key=lambda c: abs(math.atan2(math.sin(c - arr_yaw), math.cos(c - arr_yaw))))


def optimize_capacitated_route(
    grid: OrchardGrid,
    start_xy: tuple,
    refill_xy: tuple,
    stops: list,
    tank_cap_l: float,
    initial_tank_l: float,
    east_x: float = 16.25,
) -> dict:
    """
    Exact Global Capacitated Shortest-Path Routing via Pareto Dynamic Programming (n <= 12),
    with a Capacitated Nearest-Neighbor fallback for larger maps (n > 12).
    Also evaluates Naive Fixed Sweep, Local Fixed-Order A*, and A* vs Dijkstra node expansions.
    """
    t0 = time.perf_counter()
    n = len(stops)
    if n == 0:
        return {
            "schedule": [],
            "global_optimal_astar_m": 0.0,
            "local_fixed_astar_m": 0.0,
            "naive_fixed_sweep_m": 0.0,
            "savings_vs_naive_pct": 0.0,
            "savings_vs_local_pct": 0.0,
            "optimizer_compute_ms": 0.0,
            "local_refills": 0,
            "total_astar_nodes_expanded": 0,
            "total_dijkstra_nodes_expanded": 0,
        }

    for s in stops:
        if s["required_l"] > tank_cap_l + 1e-6:
            raise ValueError(
                f"Stop {s['stop_id']} requires {s['required_l']:.3f} L > tank capacity {tank_cap_l:.3f} L"
            )

    # Node indices: 0=START, 1=REFILL, 2..n+1=stops[0..n-1]
    coords = [start_xy, refill_xy] + [(s["x"], s["y"]) for s in stops]
    m = len(coords)
    dist_mat = grid.compute_distance_matrix(coords)

    best_dist = float("inf")
    best_trace = []

    if n <= 12:
        # 1) Exact Global Capacitated DP over visited bitmask
        # dp[(mask, node)] -> list of (tank_rem, total_dist, latency_sum, action_trace)
        dp = {(0, 0): [(initial_tank_l, 0.0, 0.0, [])]}

        masks_by_k = [[] for _ in range(n + 1)]
        for mask in range(1 << n):
            masks_by_k[bin(mask).count("1")].append(mask)

        for k in range(n + 1):
            if k < n:
                for mask in masks_by_k[k]:
                    refill_states = dp.setdefault((mask, 1), [])
                    candidate_nodes = [0] if k == 0 else range(2, m)
                    for u in candidate_nodes:
                        if (mask, u) not in dp:
                            continue
                        for tank_rem, d_so_far, lat_so_far, trace in dp[(mask, u)]:
                            if tank_rem < tank_cap_l - 1e-6:
                                _pareto_insert(
                                    refill_states,
                                    tank_cap_l,
                                    d_so_far + dist_mat[u][1],
                                    lat_so_far,
                                    trace + [("REFILL", None)],
                                )

            if k == n:
                break

            for mask in masks_by_k[k]:
                for u in range(m):
                    if (mask, u) not in dp:
                        continue
                    for tank_rem, d_so_far, lat_so_far, trace in dp[(mask, u)]:
                        for s_idx in range(n):
                            if mask & (1 << s_idx):
                                continue
                            req = stops[s_idx]["required_l"]
                            if tank_rem + 1e-6 >= req:
                                v_node = s_idx + 2
                                new_mask = mask | (1 << s_idx)
                                d_new = d_so_far + dist_mat[u][v_node]
                                nxt = dp.setdefault((new_mask, v_node), [])
                                _pareto_insert(
                                    nxt,
                                    round(tank_rem - req, 4),
                                    d_new,
                                    lat_so_far + d_new,
                                    trace + [("STOP", s_idx)],
                                )

        full_mask = (1 << n) - 1
        best_key = (float("inf"), float("inf"))
        for u in range(2, m):
            for tank_rem, d_val, lat_val, trace in dp.get((full_mask, u), []):
                key = (round(d_val, 3), lat_val)
                if key < best_key:
                    best_key = key
                    best_dist = d_val
                    best_trace = trace
    else:
        # Scalable greedy fallback for n > 12: Capacitated Nearest Neighbor
        unvisited = set(range(n))
        cur = 0
        tank = initial_tank_l
        best_dist = 0.0
        while unvisited:
            feasible = [i for i in unvisited if stops[i]["required_l"] <= tank + 1e-6]
            if not feasible:
                best_dist += dist_mat[cur][1]
                best_trace.append(("REFILL", None))
                cur = 1
                tank = tank_cap_l
                feasible = [i for i in unvisited if stops[i]["required_l"] <= tank + 1e-6]
            nxt_idx = min(feasible, key=lambda i: dist_mat[cur][i + 2])
            best_dist += dist_mat[cur][nxt_idx + 2]
            best_trace.append(("STOP", nxt_idx))
            cur = nxt_idx + 2
            tank = round(tank - stops[nxt_idx]["required_l"], 4)
            unvisited.remove(nxt_idx)

    opt_ms = (time.perf_counter() - t0) * 1000.0

    # 2) Baseline A: Local Reactive A* on fixed stop order STOP_1..STOP_n
    cur = 0
    tank = initial_tank_l
    local_fixed_dist = 0.0
    local_refills = 0
    for s_idx in range(n):
        req = stops[s_idx]["required_l"]
        if tank + 1e-6 < req:
            local_fixed_dist += dist_mat[cur][1]
            cur = 1
            tank = tank_cap_l
            local_refills += 1
        local_fixed_dist += dist_mat[cur][s_idx + 2]
        cur = s_idx + 2
        tank -= req

    # 3) Baseline B: Naive Unoptimized Corridor Sweep (full east headland loops, no shortcuts)
    cur_xy = start_xy
    tank = initial_tank_l
    naive_dist = 0.0
    for s in stops:
        req = s["required_l"]
        if tank + 1e-6 < req:
            naive_dist += abs(east_x - cur_xy[0]) + abs(refill_xy[1] - cur_xy[1]) + abs(east_x - refill_xy[0])
            cur_xy = refill_xy
            tank = tank_cap_l
        gx, gy = s["x"], s["y"]
        if abs(gy - cur_xy[1]) > 0.8:
            naive_dist += abs(east_x - cur_xy[0]) + abs(gy - cur_xy[1]) + abs(east_x - gx)
        else:
            naive_dist += abs(gx - cur_xy[0]) + abs(gy - cur_xy[1])
        cur_xy = (gx, gy)
        tank -= req

    # Compute yaw aligned to actual A* arrival vector & A* vs Dijkstra node expansion totals
    planned_schedule = []
    prev_xy = start_xy
    total_astar_nodes = 0
    total_dijkstra_nodes = 0
    for kind, s_idx in best_trace:
        target_xy = refill_xy if kind == "REFILL" else (stops[s_idx]["x"], stops[s_idx]["y"])
        leg = grid.plan_astar(prev_xy, target_xy, smooth=True, use_heuristic=True)
        leg_dij = grid.plan_astar(prev_xy, target_xy, smooth=True, use_heuristic=False)
        total_astar_nodes += leg["nodes_expanded"]
        total_dijkstra_nodes += leg_dij["nodes_expanded"]
        arr_dx, arr_dy = _arrival_tangent(prev_xy, leg["waypoints"])
        if kind == "REFILL":
            refill_yaw = math.pi / 2.0 if abs(arr_dy) >= abs(arr_dx) and arr_dy >= 0 else (
                -math.pi / 2.0 if abs(arr_dy) >= abs(arr_dx) else (0.0 if arr_dx >= 0 else math.pi)
            )
            planned_schedule.append({
                "type": "REFILL",
                "goal_id": "REFILL_STATION",
                "x": refill_xy[0],
                "y": refill_xy[1],
                "yaw": refill_yaw,
            })
            prev_xy = refill_xy
        else:
            s = stops[s_idx]
            yaw = _symmetric_stop_yaw(s, arr_dx, arr_dy)
            planned_schedule.append({
                "type": "STOP",
                "stop_idx": s_idx,
                "goal_id": s["stop_id"],
                "x": s["x"],
                "y": s["y"],
                "yaw": yaw,
            })
            prev_xy = target_xy

    return {
        "schedule": planned_schedule,
        "global_optimal_astar_m": round(best_dist, 3),
        "local_fixed_astar_m": round(local_fixed_dist, 3),
        "naive_fixed_sweep_m": round(naive_dist, 3),
        "savings_vs_naive_pct": round((naive_dist - best_dist) / max(naive_dist, 1e-6) * 100.0, 2),
        "savings_vs_local_pct": round((local_fixed_dist - best_dist) / max(local_fixed_dist, 1e-6) * 100.0, 2),
        "optimizer_compute_ms": round(opt_ms, 3),
        "local_refills": local_refills,
        "total_astar_nodes_expanded": total_astar_nodes,
        "total_dijkstra_nodes_expanded": total_dijkstra_nodes,
    }
