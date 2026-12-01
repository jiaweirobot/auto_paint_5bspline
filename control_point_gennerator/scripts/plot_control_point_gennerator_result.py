#!/usr/bin/env python3

import argparse
import csv
import math
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/control_point_gennerator_mplconfig")

import matplotlib.pyplot as plt


def read_result(path):
    variables = []
    stats = {}
    poses = {}
    control_points = []
    samples = []
    with open(path, newline="") as stream:
        for row in csv.DictReader(stream):
            row_type = row["type"]
            if row_type == "variable":
                variables.append((row["name"], float(row["value"])))
            elif row_type == "stat":
                stats[row["name"]] = float(row["value"])
            elif row_type == "pose":
                poses[row["name"]] = (
                    float(row["x"]),
                    float(row["y"]),
                    float(row["yaw"]),
                )
            elif row_type == "control_point":
                control_points.append((float(row["x"]), float(row["y"])))
            elif row_type == "sample":
                samples.append(
                    (
                        float(row["x"]),
                        float(row["y"]),
                        float(row["yaw"]),
                        float(row["curvature"]),
                        float(row["arc_length"]),
                    )
                )
    return variables, stats, poses, control_points, samples


def draw_heading_arrow(axis, pose, label):
    x, y, yaw = pose
    length = 0.45
    axis.arrow(
        x,
        y,
        length * math.cos(yaw),
        length * math.sin(yaw),
        head_width=0.08,
        head_length=0.14,
        length_includes_head=True,
        linewidth=1.8,
        color="tab:red" if label == "start" else "tab:green",
    )
    axis.annotate(
        f"{label} {math.degrees(yaw):.1f} deg",
        (x, y),
        xytext=(8, 8),
        textcoords="offset points",
        fontsize=9,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.75},
    )


def unwrap_degrees(radians_values):
    if not radians_values:
        return []

    unwrapped = [radians_values[0]]
    for value in radians_values[1:]:
        previous = unwrapped[-1]
        delta = value - previous
        while delta > math.pi:
            value -= 2.0 * math.pi
            delta = value - previous
        while delta < -math.pi:
            value += 2.0 * math.pi
            delta = value - previous
        unwrapped.append(value)
    return [math.degrees(value) for value in unwrapped]


def add_summary(axis, variables, stats):
    lines = [f"{name}={value:.3f}" for name, value in variables]
    for name in ["best_cost", "best_path_length", "maximum_abs_curvature"]:
        if name in stats:
            lines.append(f"{name}={stats[name]:.3f}")
    if not lines:
        return
    axis.text(
        0.02,
        0.02,
        "\n".join(lines),
        transform=axis.transAxes,
        verticalalignment="bottom",
        fontsize=9,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.8},
    )


def main():
    parser = argparse.ArgumentParser(
        description="Plot the last control_point_gennerator CSV result."
    )
    parser.add_argument(
        "csv_path",
        nargs="?",
        default="/tmp/control_point_gennerator/latest.csv",
    )
    parser.add_argument("--max-curvature", type=float, default=None)
    parser.add_argument("--output", default="")
    parser.add_argument("--title", default="control_point_gennerator result")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    csv_path = Path(args.csv_path)
    variables, stats, poses, control_points, samples = read_result(csv_path)
    if not samples:
        raise RuntimeError(f"no sample rows found in {csv_path}")

    figure, axes = plt.subplots(3, 1, figsize=(9, 11), constrained_layout=True)

    if control_points:
        axes[0].plot(
            [point[0] for point in control_points],
            [point[1] for point in control_points],
            "o--",
            color="tab:orange",
            label="control polygon",
        )
        for index, point in enumerate(control_points):
            axes[0].annotate(f"P{index}", point, xytext=(4, 4), textcoords="offset points")

    axes[0].plot(
        [point[0] for point in samples],
        [point[1] for point in samples],
        linewidth=2.0,
        color="tab:blue",
        label="sampled trajectory",
    )
    if "start" in poses:
        draw_heading_arrow(axes[0], poses["start"], "start")
    else:
        draw_heading_arrow(axes[0], (samples[0][0], samples[0][1], samples[0][2]), "start")
    if "goal" in poses:
        draw_heading_arrow(axes[0], poses["goal"], "goal")
    else:
        draw_heading_arrow(axes[0], (samples[-1][0], samples[-1][1], samples[-1][2]), "goal")
    add_summary(axes[0], variables, stats)
    axes[0].axis("equal")
    axes[0].grid(True)
    axes[0].set_xlabel("x [m]")
    axes[0].set_ylabel("y [m]")
    axes[0].legend()

    arc_lengths = [point[4] for point in samples]
    axes[1].plot(arc_lengths, unwrap_degrees([point[2] for point in samples]))
    axes[1].grid(True)
    axes[1].set_xlabel("arc length [m]")
    axes[1].set_ylabel("heading [deg]")

    axes[2].plot(arc_lengths, [point[3] for point in samples])
    max_curvature = args.max_curvature
    if max_curvature is None:
        max_curvature = stats.get("max_curvature_limit", stats.get("maximum_abs_curvature"))
    if max_curvature is not None:
        axes[2].axhline(max_curvature, color="tab:red", linestyle="--", label="+limit")
        axes[2].axhline(-max_curvature, color="tab:red", linestyle="--", label="-limit")
        axes[2].legend()
    axes[2].grid(True)
    axes[2].set_xlabel("arc length [m]")
    axes[2].set_ylabel("curvature [1/m]")

    figure.suptitle(args.title)
    if args.output:
        output_path = Path(args.output)
    else:
        output_path = csv_path.with_suffix(".png")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=150)
    print(f"saved {output_path}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
