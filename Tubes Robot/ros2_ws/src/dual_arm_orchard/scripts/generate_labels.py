#!/usr/bin/env python3
"""
Generates high-contrast coordinate signboard PNG textures and OGRE material script
for all 12 citrus trees and the Refill Station in Gazebo 11.
"""

import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import yaml


def render_signboard(out_path: str, title: str, subtitle: str, border_color: str, title_color: str):
    fig, ax = plt.subplots(figsize=(3.2, 1.6), dpi=100)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")

    rect = patches.FancyBboxPatch(
        (0.04, 0.06), 0.92, 0.88,
        boxstyle="round,pad=0.02,rounding_size=0.06",
        facecolor="#f9fbf9",
        edgecolor=border_color,
        linewidth=5.0,
    )
    ax.add_patch(rect)
    ax.text(0.50, 0.65, title, ha="center", va="center", fontsize=26, fontweight="bold", color=title_color)
    ax.text(0.50, 0.27, subtitle, ha="center", va="center", fontsize=17, fontweight="bold", color="#222222")

    fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=100, facecolor="#ffffff")
    plt.close(fig)


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.abspath(os.path.join(script_dir, ".."))
    map_file = os.path.join(pkg_dir, "config", "orchard_map.yaml")
    tex_dir = os.path.join(pkg_dir, "materials", "textures")
    mat_dir = os.path.join(pkg_dir, "materials", "scripts")
    os.makedirs(tex_dir, exist_ok=True)
    os.makedirs(mat_dir, exist_ok=True)

    with open(map_file, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    entries = []
    for t in cfg["trees"]:
        tid = t["id"]
        sub = f"({float(t['x']):.2f}, {float(t['y']):.2f})"
        fname = f"label_{tid}.png"
        render_signboard(os.path.join(tex_dir, fname), tid, sub, "#1b5e20", "#1b5e20")
        entries.append((f"DualArmOrchard/Label_{tid}", fname))

    rx = float(cfg["refill_station"]["x"])
    ry = float(cfg["refill_station"]["y"])
    render_signboard(
        os.path.join(tex_dir, "label_REFILL.png"),
        "REFILL",
        f"({rx:.2f}, {ry:.2f})",
        "#0d47a1",
        "#0d47a1",
    )
    entries.append(("DualArmOrchard/Label_REFILL", "label_REFILL.png"))

    mat_path = os.path.join(mat_dir, "tree_labels.material")
    lines = []
    for mat_name, tex_name in entries:
        lines.append(
            f"material {mat_name}\n"
            "{\n"
            "  technique\n"
            "  {\n"
            "    pass\n"
            "    {\n"
            "      lighting off\n"
            "      texture_unit\n"
            "      {\n"
            f"        texture {tex_name}\n"
            "      }\n"
            "    }\n"
            "  }\n"
            "}\n"
        )
    with open(mat_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    print(f"Generated {len(entries)} signboard textures and {mat_path}")


if __name__ == "__main__":
    main()
