#!/usr/bin/env python3

import argparse
import math
import subprocess
import sys
from pathlib import Path

import matplotlib.pyplot as plt


DEFAULT_CASES = [
    (0.0, 0.0, 0.0, 6.0, 2.0, 0.0),
    (0.0, 0.0, 0.0, 6.0, 2.0, 30.0),
    (0.0, 0.0, 0.0, 4.0, 4.0, 90.0),
    (0.0, 0.0, 20.0, 6.0, -2.0, -20.0),
    (0.0, 0.0, 45.0, 5.0, 3.0, 0.0),
    (0.0, 0.0, -45.0, 5.0, -3.0, 0.0),
    (0.0, 0.0, 90.0, 3.0, 5.0, 90.0),
    (0.0, 0.0, 0.0, 3.0, 3.0, 90.0),
    (0.0, 0.0, 30.0, 6.0, 0.0, -30.0),
    (0.0, 0.0, -30.0, 6.0, 0.0, 30.0),
]


def run_command(command):
    completed = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    return completed.returncode, completed.stdout


def make_generation_command(case, csv_path, params_file, max_curvature):
    start_x, start_y, start_yaw, goal_x, goal_y, goal_yaw = case
    command = [
        "ros2",
        "run",
        "six_param_bspline_osqp_generator",
        "six_param_bspline_osqp_generator_demo",
        "--ros-args",
    ]
    if params_file:
        command.extend(["--params-file", params_file])
    command.extend(
        [
            "-p",
            f"start.x:={start_x}",
            "-p",
            f"start.y:={start_y}",
            "-p",
            f"start.yaw_deg:={start_yaw}",
            "-p",
            f"goal.x:={goal_x}",
            "-p",
            f"goal.y:={goal_y}",
            "-p",
            f"goal.yaw_deg:={goal_yaw}",
            "-p",
            f"constraints.max_curvature:={max_curvature}",
            "-p",
            f"output.csv_path:={csv_path}",
        ]
    )
    return command


def make_plot_command(csv_path, png_path, max_curvature, title):
    plot_script = Path(__file__).with_name("plot_six_param_bspline_result.py")
    return [
        sys.executable,
        str(plot_script),
        str(csv_path),
        "--max-curvature",
        str(max_curvature),
        "--output",
        str(png_path),
        "--title",
        title,
    ]


def parse_cases(case_count):
    if case_count <= len(DEFAULT_CASES):
        return DEFAULT_CASES[:case_count]

    cases = list(DEFAULT_CASES)
    while len(cases) < case_count:
        index = len(cases)
        angle = 2.0 * math.pi * index / max(1, case_count)
        distance = 5.0 + 1.0 * math.sin(0.7 * index)
        goal_x = distance * math.cos(angle)
        goal_y = distance * math.sin(angle)
        chord_yaw = math.degrees(math.atan2(goal_y, goal_x))
        start_offset = [-40.0, -20.0, 0.0, 20.0, 40.0][index % 5]
        goal_offset = [40.0, 20.0, 0.0, -20.0, -40.0][index % 5]
        start_yaw = chord_yaw + start_offset
        goal_yaw = chord_yaw + goal_offset
        cases.append((0.0, 0.0, start_yaw, goal_x, goal_y, goal_yaw))
    return cases


def draw_pose_arrow(axis, x, y, yaw_deg, label):
    yaw = math.radians(yaw_deg)
    length = 0.55
    axis.arrow(
        x,
        y,
        length * math.cos(yaw),
        length * math.sin(yaw),
        head_width=0.12,
        head_length=0.18,
        length_includes_head=True,
        linewidth=1.8,
    )
    axis.annotate(
        f"{label} {yaw_deg:.1f} deg",
        (x, y),
        xytext=(8, 8),
        textcoords="offset points",
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.8},
    )


def save_failure_snapshot(case, png_path, title, message):
    start_x, start_y, start_yaw, goal_x, goal_y, goal_yaw = case
    figure, axis = plt.subplots(figsize=(7, 6))
    axis.plot([start_x, goal_x], [start_y, goal_y], "k--", linewidth=1.0, label="start-goal line")
    axis.scatter([start_x, goal_x], [start_y, goal_y], s=50)
    draw_pose_arrow(axis, start_x, start_y, start_yaw, "start")
    draw_pose_arrow(axis, goal_x, goal_y, goal_yaw, "goal")
    axis.text(
        0.02,
        0.02,
        message[-600:],
        transform=axis.transAxes,
        verticalalignment="bottom",
        fontsize=8,
        bbox={"boxstyle": "round", "facecolor": "#fff1f1", "alpha": 0.9},
    )
    axis.set_title(title + " generation failed")
    axis.axis("equal")
    axis.grid(True)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.legend()
    figure.tight_layout()
    figure.savefig(png_path, dpi=150)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output-dir",
        default="/tmp/six_param_bspline_osqp_generator/loop_snapshots",
    )
    parser.add_argument("--case-count", type=int, default=len(DEFAULT_CASES))
    parser.add_argument("--max-curvature", type=float, default=0.5)
    parser.add_argument("--params-file", default="")
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    success_count = 0
    for index, case in enumerate(parse_cases(max(1, args.case_count))):
        case_name = f"case_{index:03d}"
        csv_path = output_dir / f"{case_name}.csv"
        png_path = output_dir / f"{case_name}.png"

        generation_command = make_generation_command(
            case,
            csv_path,
            args.params_file,
            args.max_curvature,
        )
        generation_code, generation_output = run_command(generation_command)
        start_x, start_y, start_yaw, goal_x, goal_y, goal_yaw = case
        title = (
            f"{case_name}: "
            f"S=({start_x:.2f},{start_y:.2f},{start_yaw:.1f}deg) "
            f"G=({goal_x:.2f},{goal_y:.2f},{goal_yaw:.1f}deg)"
        )
        if generation_code != 0:
            log_path = output_dir / f"{case_name}.log"
            log_path.write_text(generation_output, encoding="utf-8")
            save_failure_snapshot(case, png_path, title, generation_output)
            print(f"[{case_name}] generation failed, saved {png_path} and {log_path}")
            continue

        plot_command = make_plot_command(csv_path, png_path, args.max_curvature, title)
        plot_code, plot_output = run_command(plot_command)
        if plot_code != 0:
            print(f"[{case_name}] snapshot failed")
            print(plot_output)
            continue

        success_count += 1
        print(f"[{case_name}] saved {csv_path} and {png_path}")

    print(f"loop test complete: {success_count}/{max(1, args.case_count)} snapshots saved to {output_dir}")
    return 0 if success_count > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
