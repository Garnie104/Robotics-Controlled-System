#!/usr/bin/env python3
"""
Procedural Binary STL Mesh Generator for Dual-Arm Orchard Simulation.
Generates 11 detailed agricultural robot and orchard environment STL meshes
using pure Python + NumPy with outward-consistent triangle normals.
"""

import os
import struct
import math
import numpy as np


def write_binary_stl(filepath: str, triangles: np.ndarray, header_text: str = "dual_arm_orchard STL"):
    """Write (N, 3, 3) float32 triangles to standard binary STL."""
    tris = np.asarray(triangles, dtype=np.float32)
    if tris.ndim != 3 or tris.shape[1:] != (3, 3):
        raise ValueError(f"Expected (N, 3, 3) triangles, got {tris.shape}")

    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    # Filter degenerate zero-area triangles
    valid = (norms[:, 0] > 1e-10)
    tris = tris[valid]
    normals = normals[valid] / norms[valid]

    n_tris = len(tris)
    header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", n_tris))
        for i in range(n_tris):
            f.write(struct.pack(
                "<12fH",
                float(normals[i, 0]), float(normals[i, 1]), float(normals[i, 2]),
                float(tris[i, 0, 0]), float(tris[i, 0, 1]), float(tris[i, 0, 2]),
                float(tris[i, 1, 0]), float(tris[i, 1, 1]), float(tris[i, 1, 2]),
                float(tris[i, 2, 0]), float(tris[i, 2, 1]), float(tris[i, 2, 2]),
                0,
            ))
    return n_tris


def add_quad(tris_list, p0, p1, p2, p3):
    """Add outward-facing quad (p0, p1, p2, p3) CCW."""
    tris_list.append([p0, p1, p2])
    tris_list.append([p0, p2, p3])


def make_box(cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    x0, x1 = cx - hx, cx + hx
    y0, y1 = cy - hy, cy + hy
    z0, z1 = cz - hz, cz + hz
    t = []
    # +Z, -Z
    add_quad(t, [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1])
    add_quad(t, [x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0])
    # +X, -X
    add_quad(t, [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1])
    add_quad(t, [x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1])
    # +Y, -Y
    add_quad(t, [x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1])
    add_quad(t, [x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1])
    return np.array(t, dtype=np.float32)


def make_chamfered_box(cx, cy, cz, sx, sy, sz, chamfer=0.03):
    """8-sided chamfered rectangular prism along Z with sloped top/bottom edges."""
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    c = min(chamfer, hx * 0.4, hy * 0.4)
    ring = [
        (hx, hy - c), (hx - c, hy), (-hx + c, hy), (-hx, hy - c),
        (-hx, -hy + c), (-hx + c, -hy), (hx - c, -hy), (hx, -hy + c),
    ]
    z0, z1 = cz - hz, cz + hz
    t = []
    n = len(ring)
    for i in range(n):
        x_a, y_a = ring[i]
        x_b, y_b = ring[(i + 1) % n]
        add_quad(
            t,
            [cx + x_a, cy + y_a, z0],
            [cx + x_b, cy + y_b, z0],
            [cx + x_b, cy + y_b, z1],
            [cx + x_a, cy + y_a, z1],
        )
        t.append([[cx, cy, z1], [cx + x_a, cy + y_a, z1], [cx + x_b, cy + y_b, z1]])
        t.append([[cx, cy, z0], [cx + x_b, cy + y_b, z0], [cx + x_a, cy + y_a, z0]])
    return np.array(t, dtype=np.float32)


def make_frustum(p0, p1, r0, r1, segs=20, cap0=True, cap1=True):
    """Tapered cylinder/cone from p0 (radius r0) to p1 (radius r1)."""
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    axis = p1 - p0
    length = np.linalg.norm(axis)
    if length < 1e-9:
        return np.zeros((0, 3, 3), dtype=np.float32)
    ez = axis / length
    ref = np.array([1.0, 0.0, 0.0]) if abs(ez[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    ex = np.cross(ref, ez)
    ex /= np.linalg.norm(ex)
    ey = np.cross(ez, ex)

    angles = np.linspace(0.0, 2.0 * math.pi, segs, endpoint=False)
    t = []
    for i in range(segs):
        a0 = angles[i]
        a1 = angles[(i + 1) % segs]
        d0 = math.cos(a0) * ex + math.sin(a0) * ey
        d1 = math.cos(a1) * ex + math.sin(a1) * ey
        q00 = p0 + r0 * d0
        q01 = p0 + r0 * d1
        q10 = p1 + r1 * d0
        q11 = p1 + r1 * d1
        if r0 > 1e-6 and r1 > 1e-6:
            add_quad(t, q00, q01, q11, q10)
        elif r1 <= 1e-6 and r0 > 1e-6:
            t.append([q00, q01, p1])
        elif r0 <= 1e-6 and r1 > 1e-6:
            t.append([p0, q11, q10])
        if cap0 and r0 > 1e-6:
            t.append([p0, q01, q00])
        if cap1 and r1 > 1e-6:
            t.append([p1, q10, q11])
    return np.array(t, dtype=np.float32)


def make_sphere(center, radius, n_lat=10, n_lon=16, perturb=0.0, seed=0):
    cx, cy, cz = center
    rng = np.random.default_rng(seed)
    lats = np.linspace(-0.5 * math.pi, 0.5 * math.pi, n_lat + 1)
    lons = np.linspace(0.0, 2.0 * math.pi, n_lon, endpoint=False)

    grid = np.zeros((n_lat + 1, n_lon, 3), dtype=np.float64)
    for i, lat in enumerate(lats):
        for j, lon in enumerate(lons):
            if i == 0:
                r = radius
                x, y, z = 0.0, 0.0, -r
            elif i == n_lat:
                r = radius
                x, y, z = 0.0, 0.0, r
            else:
                bump = 1.0 + (rng.uniform(-perturb, perturb) if perturb > 0 else 0.0)
                r = radius * bump
                x = r * math.cos(lat) * math.cos(lon)
                y = r * math.cos(lat) * math.sin(lon)
                z = r * math.sin(lat)
            grid[i, j] = [cx + x, cy + y, cz + z]

    t = []
    for i in range(n_lat):
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            p00 = grid[i, j]
            p01 = grid[i, jn]
            p10 = grid[i + 1, j]
            p11 = grid[i + 1, jn]
            if i == 0:
                t.append([p00, p11, p10])
            elif i == n_lat - 1:
                t.append([p00, p01, p10])
            else:
                add_quad(t, p00, p01, p11, p10)
    return np.array(t, dtype=np.float32)


def make_annular_ring(inner_r, outer_r, z0, z1, segs=36):
    angles = np.linspace(0.0, 2.0 * math.pi, segs, endpoint=False)
    t = []
    for i in range(segs):
        a0 = angles[i]
        a1 = angles[(i + 1) % segs]
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        ib0 = [inner_r * c0, inner_r * s0, z0]
        ib1 = [inner_r * c1, inner_r * s1, z0]
        it0 = [inner_r * c0, inner_r * s0, z1]
        it1 = [inner_r * c1, inner_r * s1, z1]
        ob0 = [outer_r * c0, outer_r * s0, z0]
        ob1 = [outer_r * c1, outer_r * s1, z0]
        ot0 = [outer_r * c0, outer_r * s0, z1]
        ot1 = [outer_r * c1, outer_r * s1, z1]
        # Top, bottom, outer wall, inner wall
        add_quad(t, it0, ot0, ot1, it1)
        add_quad(t, ob0, ib0, ib1, ob1)
        add_quad(t, ob0, ob1, ot1, ot0)
        add_quad(t, ib1, ib0, it0, it1)
    return np.array(t, dtype=np.float32)


def build_chassis_body():
    parts = [
        # Main lower frame (0.72 x 0.46 x 0.12) centered at z=0.05
        make_chamfered_box(0.0, 0.0, 0.05, 0.72, 0.46, 0.11, chamfer=0.045),
        # Front sloped skid bumper
        make_chamfered_box(0.36, 0.0, 0.025, 0.08, 0.42, 0.06, chamfer=0.02),
        # Rear bumper + tow bar
        make_chamfered_box(-0.36, 0.0, 0.025, 0.08, 0.42, 0.06, chamfer=0.02),
        # Electronics/controller housing at front
        make_chamfered_box(0.22, 0.0, 0.15, 0.22, 0.34, 0.10, chamfer=0.025),
        # Wheel fenders left & right
        make_box(0.0, 0.24, 0.11, 0.26, 0.07, 0.03),
        make_box(0.0, -0.24, 0.11, 0.26, 0.07, 0.03),
        # Side deck rails
        make_box(-0.04, 0.205, 0.125, 0.52, 0.025, 0.04),
        make_box(-0.04, -0.205, 0.125, 0.52, 0.025, 0.04),
        # Shoulder mounting gantry (pillars + top crossbar at z=0.45)
        make_box(0.0, 0.21, 0.28, 0.06, 0.05, 0.34),
        make_box(0.0, -0.21, 0.28, 0.06, 0.05, 0.34),
        make_frustum([0.0, -0.25, 0.45], [0.0, 0.25, 0.45], 0.032, 0.032, segs=18),
    ]
    return np.concatenate(parts, axis=0)


def build_lugged_wheel():
    # Axis along Y, outer tire radius = 0.11 m, width = 0.065 m
    parts = [
        # Main tire carcass
        make_frustum([0.0, -0.0325, 0.0], [0.0, 0.0325, 0.0], 0.102, 0.102, segs=28),
        # Center wheel hub & axle boss
        make_frustum([0.0, -0.038, 0.0], [0.0, 0.038, 0.0], 0.055, 0.055, segs=18),
        make_frustum([0.0, -0.042, 0.0], [0.0, 0.042, 0.0], 0.022, 0.022, segs=12),
    ]
    # 16 agricultural tread lugs around circumference
    n_lugs = 16
    for i in range(n_lugs):
        ang = 2.0 * math.pi * i / n_lugs
        cx = 0.103 * math.cos(ang)
        cz = 0.103 * math.sin(ang)
        # Small oriented lug block
        r_in, r_out = 0.098, 0.110
        da = 0.075
        y0, y1 = -0.030, 0.030
        a_m, a_p = ang - da, ang + da
        t = []
        p_i0 = [r_in * math.cos(a_m), y0, r_in * math.sin(a_m)]
        p_i1 = [r_in * math.cos(a_p), y0, r_in * math.sin(a_p)]
        p_i2 = [r_in * math.cos(a_p), y1, r_in * math.sin(a_p)]
        p_i3 = [r_in * math.cos(a_m), y1, r_in * math.sin(a_m)]
        p_o0 = [r_out * math.cos(a_m), y0, r_out * math.sin(a_m)]
        p_o1 = [r_out * math.cos(a_p), y0, r_out * math.sin(a_p)]
        p_o2 = [r_out * math.cos(a_p), y1, r_out * math.sin(a_p)]
        p_o3 = [r_out * math.cos(a_m), y1, r_out * math.sin(a_m)]
        add_quad(t, p_o0, p_o1, p_o2, p_o3)
        add_quad(t, p_i0, p_o0, p_o3, p_i3)
        add_quad(t, p_i1, p_i2, p_o2, p_o1)
        add_quad(t, p_i0, p_i1, p_o1, p_o0)
        add_quad(t, p_i3, p_o3, p_o2, p_i2)
        parts.append(np.array(t, dtype=np.float32))
    return np.concatenate(parts, axis=0)


def build_ribbed_tank():
    # Centered at (0, 0, 0) in tank local frame, size 0.50 x 0.38 x 0.34 m (gross ~64.6 L, usable 60 L)
    parts = [
        make_chamfered_box(0.0, 0.0, 0.0, 0.50, 0.38, 0.34, chamfer=0.055),
        # 4 horizontal/vertical structural ribs
        make_chamfered_box(-0.14, 0.0, 0.0, 0.035, 0.40, 0.35, chamfer=0.01),
        make_chamfered_box(0.0, 0.0, 0.0, 0.035, 0.40, 0.35, chamfer=0.01),
        make_chamfered_box(0.14, 0.0, 0.0, 0.035, 0.40, 0.35, chamfer=0.01),
        # Top filler neck + screw cap
        make_frustum([0.12, 0.0, 0.17], [0.12, 0.0, 0.22], 0.065, 0.065, segs=20),
        make_frustum([0.12, 0.0, 0.22], [0.12, 0.0, 0.25], 0.074, 0.074, segs=20),
        # Side sight-glass water gauge
        make_box(0.08, 0.195, 0.0, 0.03, 0.02, 0.26),
        make_box(0.08, -0.195, 0.0, 0.03, 0.02, 0.26),
    ]
    return np.concatenate(parts, axis=0)


def build_arm_link():
    # Extends along +Y from y=0 to y=0.45 m
    parts = [
        # Servo motor drum at joint origin (axis along X)
        make_frustum([-0.036, 0.0, 0.0], [0.036, 0.0, 0.0], 0.042, 0.042, segs=20),
        # Tapered main structural beam along +Y
        make_frustum([0.0, 0.02, 0.0], [0.0, 0.43, 0.0], 0.028, 0.020, segs=14),
        # Side reinforcement web
        make_box(0.0, 0.225, 0.0, 0.018, 0.38, 0.036),
        # Distal clevis forks at y=0.45
        make_box(0.026, 0.435, 0.0, 0.012, 0.055, 0.046),
        make_box(-0.026, 0.435, 0.0, 0.012, 0.055, 0.046),
    ]
    return np.concatenate(parts, axis=0)


def build_spray_nozzle():
    # Mounted at distal end of forearm; sprays downward (-Z)
    parts = [
        make_frustum([0.0, -0.02, 0.0], [0.0, 0.03, 0.0], 0.024, 0.024, segs=16),
        make_frustum([0.0, 0.01, 0.0], [0.0, 0.01, -0.045], 0.020, 0.014, segs=16),
        # Flared flat-fan nozzle tip
        make_frustum([0.0, 0.01, -0.045], [0.0, 0.01, -0.075], 0.014, 0.030, segs=16),
    ]
    return np.concatenate(parts, axis=0)


def build_citrus_trunk():
    # Unit height Z in [0, 1.0], flared root collar at z=0, 3 forked limbs at top
    parts = [
        make_frustum([0.0, 0.0, 0.0], [0.0, 0.0, 0.14], 0.14, 0.085, segs=16),
        make_frustum([0.0, 0.0, 0.14], [0.01, 0.0, 0.58], 0.085, 0.068, segs=14),
        # 3 forked main limbs
        make_frustum([0.01, 0.0, 0.55], [0.16, 0.10, 0.96], 0.052, 0.028, segs=12),
        make_frustum([0.01, 0.0, 0.55], [-0.15, 0.12, 0.95], 0.050, 0.026, segs=12),
        make_frustum([0.01, 0.0, 0.55], [0.0, -0.17, 0.98], 0.052, 0.028, segs=12),
    ]
    return np.concatenate(parts, axis=0)


def build_citrus_canopy():
    # Normalized multi-lobed foliage crown (approx diameter ~1.0 m, centered near z=0)
    lobes = [
        ((0.0, 0.0, 0.02), 0.34),
        ((0.20, 0.12, -0.02), 0.25),
        ((-0.20, 0.14, 0.00), 0.24),
        ((0.05, -0.22, -0.02), 0.25),
        ((0.18, -0.14, 0.08), 0.22),
        ((-0.18, -0.16, 0.04), 0.23),
        ((0.0, 0.0, 0.20), 0.24),
        ((0.14, 0.04, 0.16), 0.20),
        ((-0.14, 0.02, 0.15), 0.20),
        ((0.0, 0.22, 0.05), 0.21),
    ]
    parts = [
        make_sphere(c, r, n_lat=8, n_lon=14, perturb=0.10, seed=100 + idx)
        for idx, (c, r) in enumerate(lobes)
    ]
    return np.concatenate(parts, axis=0)


def build_citrus_fruits():
    # 14 small lime/citrus fruits embedded on outer canopy shell (matches canopy unit scale)
    rng = np.random.default_rng(42)
    parts = []
    for k in range(14):
        az = 2.0 * math.pi * k / 14.0 + rng.uniform(-0.15, 0.15)
        el = rng.uniform(-0.25, 0.55)
        rad = rng.uniform(0.35, 0.43)
        pos = (
            rad * math.cos(el) * math.cos(az),
            rad * math.cos(el) * math.sin(az),
            rad * math.sin(el) + 0.04,
        )
        parts.append(make_sphere(pos, 0.042, n_lat=5, n_lon=8))
    return np.concatenate(parts, axis=0)


def build_root_zone_ring():
    # Outer radius = 1.0, inner radius = 0.65 (so scaling by R_outer gives root band)
    return make_annular_ring(inner_r=0.65, outer_r=1.0, z0=0.002, z1=0.024, segs=40)


def build_refill_silo():
    # Complete water refill silo standing on ground z=0
    parts = [
        # Concrete docking pad
        make_chamfered_box(0.0, 0.0, 0.02, 1.25, 0.95, 0.04, chamfer=0.04),
        # Tower steel support frame at x = -0.85
        make_box(-0.85 + 0.22, 0.22, 0.35, 0.05, 0.05, 0.70),
        make_box(-0.85 - 0.22, 0.22, 0.35, 0.05, 0.05, 0.70),
        make_box(-0.85 + 0.22, -0.22, 0.35, 0.05, 0.05, 0.70),
        make_box(-0.85 - 0.22, -0.22, 0.35, 0.05, 0.05, 0.70),
        # Main vertical cylindrical tank
        make_frustum([-0.85, 0.0, 0.68], [-0.85, 0.0, 1.55], 0.36, 0.36, segs=24),
        # Conical silo roof
        make_frustum([-0.85, 0.0, 1.55], [-0.85, 0.0, 1.82], 0.39, 0.02, segs=24),
        # Overhead fill boom arm extending toward pad
        make_frustum([-0.55, 0.0, 1.15], [0.0, 0.0, 1.15], 0.035, 0.035, segs=12),
        make_frustum([0.0, 0.0, 1.15], [0.0, 0.0, 0.85], 0.030, 0.022, segs=12),
    ]
    return np.concatenate(parts, axis=0)


def build_trench_barrier():
    # Unit normalized 1.0 x 1.0 x 1.0 (scaled per obstacle in world)
    parts = [
        # Outer sloped concrete walls
        make_chamfered_box(0.0, 0.0, 0.35, 1.0, 1.0, 0.70, chamfer=0.08),
        # Top cap rail
        make_box(0.0, 0.0, 0.76, 0.92, 0.92, 0.12),
        # Corner safety bollards
        make_frustum([0.42, 0.42, 0.76], [0.42, 0.42, 1.00], 0.05, 0.05, segs=10),
        make_frustum([-0.42, 0.42, 0.76], [-0.42, 0.42, 1.00], 0.05, 0.05, segs=10),
        make_frustum([0.42, -0.42, 0.76], [0.42, -0.42, 1.00], 0.05, 0.05, segs=10),
        make_frustum([-0.42, -0.42, 0.76], [-0.42, -0.42, 1.00], 0.05, 0.05, segs=10),
    ]
    return np.concatenate(parts, axis=0)


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    mesh_dir = os.path.abspath(os.path.join(script_dir, "..", "meshes"))
    os.makedirs(mesh_dir, exist_ok=True)

    builders = {
        "chassis_body.stl": build_chassis_body,
        "lugged_wheel.stl": build_lugged_wheel,
        "ribbed_tank.stl": build_ribbed_tank,
        "arm_link.stl": build_arm_link,
        "spray_nozzle.stl": build_spray_nozzle,
        "citrus_trunk.stl": build_citrus_trunk,
        "citrus_canopy.stl": build_citrus_canopy,
        "citrus_fruits.stl": build_citrus_fruits,
        "root_zone_ring.stl": build_root_zone_ring,
        "refill_silo.stl": build_refill_silo,
        "trench_barrier.stl": build_trench_barrier,
    }

    for fname, fn in builders.items():
        tris = fn()
        out_path = os.path.join(mesh_dir, fname)
        n = write_binary_stl(out_path, tris, f"dual_arm_orchard:{fname}")
        print(f"Generated {fname:22s} -> {n:5d} triangles")


if __name__ == "__main__":
    main()
