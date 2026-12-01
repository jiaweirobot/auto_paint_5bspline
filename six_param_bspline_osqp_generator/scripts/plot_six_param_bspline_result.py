#!/usr/bin/env python3

import argparse
import csv
import math

import matplotlib.pyplot as plt


def read_result(path):
    variables = []
    poses = {}
    control_points = []
    samples = []
    with open(path, newline="") as stream:
        for row in csv.DictReader(stream):
            if row["type"] == "variable":
                variables.append((row["name"], float(row["value"])))
            elif row["type"] == "pose":
                poses[row["name"]] = (
                    float(row["x"]),
                    float(row["y"]),
                    float(row["yaw"]),
                )
            elif row["type"] == "control_point":
                control_points.append((float(row["x"]), float(row["y"])))
            elif row["type"] == "sample":
                samples.append(
                    (
                        float(row["x"]),
                        float(row["y"]),
                        float(row["yaw"]),
                        float(row["curvature"]),
                        float(row["arc_length"]),
                    )
                )
    return variables, poses, control_points, samples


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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_path")
    parser.add_argument("--max-curvature", type=float, default=0.5)
    parser.add_argument("--output", default="")
    parser.add_argument("--title", default="")
    args = parser.parse_args()

    variables, poses, control_points, samples = read_result(args.csv_path)
    figure, axes = plt.subplots(1, 3, figsize=(16, 5))

    if control_points:
        axes[0].plot(
            [point[0] for point in control_points],
            [point[1] for point in control_points],
            "o--",
            label="control polygon",
        )
        for index, point in enumerate(control_points):
            axes[0].annotate(f"P{index}", point, xytext=(4, 4), textcoords="offset points")
    if samples:
        axes[0].plot(
            [point[0] for point in samples],
            [point[1] for point in samples],
            linewidth=2.0,
            label="B-spline",
        )
    if "start" in poses:
        draw_heading_arrow(axes[0], poses["start"], "start")
    elif samples:
        draw_heading_arrow(axes[0], (samples[0][0], samples[0][1], samples[0][2]), "start")
    if "goal" in poses:
        draw_heading_arrow(axes[0], poses["goal"], "goal")
    elif samples:
        draw_heading_arrow(axes[0], (samples[-1][0], samples[-1][1], samples[-1][2]), "goal")
    axes[0].axis("equal")
    axes[0].grid(True)
    axes[0].set_xlabel("x [m]")
    axes[0].set_ylabel("y [m]")
    axes[0].legend()

    if variables:
        text = "\n".join(f"{name}={value:.3f}" for name, value in variables)
        axes[0].text(
            0.02,
            0.02,
            text,
            transform=axes[0].transAxes,
            verticalalignment="bottom",
            bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.8},
        )

    if samples:
        axes[1].plot(
            [point[4] for point in samples],
            unwrap_degrees([point[2] for point in samples]),
            label="heading",
        )
    axes[1].grid(True)
    axes[1].set_xlabel("arc length [m]")
    axes[1].set_ylabel("heading [deg]")
    axes[1].legend()

    if samples:
        axes[2].plot(
            [point[4] for point in samples],
            [point[3] for point in samples],
            label="curvature",
        )
    axes[2].axhline(args.max_curvature, color="r", linestyle="--", label="limit")
    axes[2].axhline(-args.max_curvature, color="r", linestyle="--")
    axes[2].grid(True)
    axes[2].set_xlabel("arc length [m]")
    axes[2].set_ylabel("curvature [1/m]")
    axes[2].legend()

    if args.title:
        figure.suptitle(args.title)
    figure.tight_layout()
    if args.output:
        figure.savefig(args.output, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
