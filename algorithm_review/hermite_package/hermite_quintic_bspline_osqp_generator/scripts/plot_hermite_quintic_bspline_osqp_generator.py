#!/usr/bin/env python3

import argparse
import csv
import math
import os
from pathlib import Path

# 强制离线后端：不依赖 DISPLAY、X11 或交互式 GUI。
os.environ.setdefault("MPLBACKEND", "Agg")

import matplotlib
matplotlib.use("Agg")

from matplotlib import font_manager
from matplotlib import patches
from matplotlib import ticker
import matplotlib.pyplot as plt
import numpy as np


def configure_chinese_font():
    """显式注册系统中文字体，避免 Matplotlib 回退后出现方框。"""
    candidates = [
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
        "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
    ]
    detected = []
    for font_path in candidates:
        if not os.path.exists(font_path):
            continue
        try:
            font_manager.fontManager.addfont(font_path)
            detected.append(
                font_manager.FontProperties(fname=font_path).get_name())
        except (OSError, RuntimeError) as error:
            print(f"WARNING: 无法加载字体 {font_path}: {error}")
    detected.extend(["WenQuanYi Zen Hei", "Droid Sans Fallback", "DejaVu Sans"])
    matplotlib.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": list(dict.fromkeys(detected)),
        "axes.unicode_minus": False,
        "font.size": 11,
        "axes.titlesize": 13,
        "axes.labelsize": 11,
        "xtick.labelsize": 10,
        "ytick.labelsize": 10,
        "legend.fontsize": 9,
        "savefig.facecolor": "white",
    })


configure_chinese_font()


def force_numeric_ticks(axis):
    """强制显示普通数字刻度，避免科学计数或偏移量导致看不清。"""
    axis.tick_params(
        axis="both", which="major", labelsize=10, labelcolor="#111827",
        colors="#374151", direction="out", length=5, width=0.9)
    axis.tick_params(
        axis="both", which="minor", colors="#6b7280", length=3, width=0.7)
    formatter_x = ticker.ScalarFormatter(useOffset=False)
    formatter_y = ticker.ScalarFormatter(useOffset=False)
    formatter_x.set_scientific(False)
    formatter_y.set_scientific(False)
    axis.xaxis.set_major_formatter(formatter_x)
    axis.yaxis.set_major_formatter(formatter_y)
    for tick_label in axis.get_xticklabels() + axis.get_yticklabels():
        tick_label.set_visible(True)
        tick_label.set_fontsize(10)


def style_axis(axis):
    axis.grid(True, color="#cbd5e1", linewidth=0.6, alpha=0.8)
    axis.set_axisbelow(True)
    for spine in axis.spines.values():
        spine.set_color("#374151")
        spine.set_linewidth(0.9)
    force_numeric_ticks(axis)


def annotate_point(axis, point, text, offset=(6, 6), fontsize=8.0):
    axis.annotate(
        text, point, xytext=offset, textcoords="offset points",
        fontsize=fontsize, color="#111827",
        bbox={"boxstyle": "round,pad=0.18", "facecolor": "white",
              "edgecolor": "#e5e7eb", "alpha": 0.86},
        zorder=10)


def draw_dimensions(axis, start, goal, samples):
    """绘制弦长、轨迹长度和包围盒尺寸的数字标注。"""
    sx, sy = start[0], start[1]
    gx, gy = goal[0], goal[1]
    chord = math.hypot(gx - sx, gy - sy)
    delta_x = abs(gx - sx)
    delta_y = abs(gy - sy)

    axis.plot([sx, gx], [sy, gy], color="#64748b", linewidth=1.0,
              linestyle=(0, (4, 4)), label="起终点弦线", zorder=1)
    axis.annotate(
        f"弦长 |SE| = {chord:.3f} m",
        ((sx + gx) * 0.5, (sy + gy) * 0.5),
        xytext=(0, -20), textcoords="offset points", ha="center",
        fontsize=8.5, color="#334155",
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white",
              "edgecolor": "#cbd5e1", "alpha": 0.92})

    xs = [point["x"] for point in samples]
    ys = [point["y"] for point in samples]
    x_min = min(xs + [sx, gx])
    x_max = max(xs + [sx, gx])
    y_min = min(ys + [sy, gy])
    y_max = max(ys + [sy, gy])
    axis.add_patch(
        patches.Rectangle(
            (x_min, y_min), x_max - x_min, y_max - y_min,
            fill=False, edgecolor="#94a3b8", linewidth=0.9,
            linestyle=":", zorder=0, label="尺寸包围盒"))
    axis.annotate(
        f"包围盒: Δx = {delta_x:.3f} m, Δy = {delta_y:.3f} m",
        (x_min, y_min), xytext=(8, -36), textcoords="offset points",
        fontsize=8.5, color="#334155",
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white",
              "edgecolor": "#cbd5e1", "alpha": 0.92})
    axis.set_xlim(x_min - 0.08 * max(x_max - x_min, 1.0),
                  x_max + 0.20 * max(x_max - x_min, 1.0))
    axis.set_ylim(y_min - 0.24 * max(y_max - y_min, 1.0),
                  y_max + 0.18 * max(y_max - y_min, 1.0))


def read_result(path):
    samples = []
    control_points = []
    hermite = []
    poses = {}
    metrics = {}
    with open(path, newline="") as stream:
        for row in csv.DictReader(stream):
            if row["type"] == "sample":
                samples.append({
                    "x": float(row["x"]),
                    "y": float(row["y"]),
                    "yaw": float(row["yaw"]),
                    "curvature": float(row["curvature"]),
                    "curvature_rate": float(row["curvature_rate"]),
                    "arc_length": float(row["arc_length"]),
                })
            elif row["type"] == "control_point":
                control_points.append((float(row["x"]), float(row["y"])))
            elif row["type"] == "hermite":
                hermite.append((float(row["x"]), float(row["y"])))
            elif row["type"] == "pose":
                poses[row["name"]] = (
                    float(row["x"]), float(row["y"]), float(row["yaw"]))
            elif row["type"] == "metric":
                metrics[row["name"]] = float(row["value"])
    return samples, control_points, hermite, poses, metrics


def draw_heading(axis, pose, label, arrow_length):
    x, y, yaw = pose
    axis.arrow(
        x, y, arrow_length * math.cos(yaw), arrow_length * math.sin(yaw),
        width=arrow_length * 0.035, head_width=arrow_length * 0.16,
        head_length=arrow_length * 0.22,
        color="#dc2626", length_includes_head=True, zorder=9)
    axis.annotate(
        f"{label}\n({x:.3f}, {y:.3f})  {math.degrees(yaw):.1f}°",
        (x, y), xytext=(10, 10), textcoords="offset points",
        fontsize=8.5, color="#111827",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "white",
              "edgecolor": "#d1d5db", "alpha": 0.92})


def plot_limit_metric(
        axis,
        arc_length,
        values,
        limit,
        title,
        ylabel,
        color,
        unit,
        logarithmic_scale=False):
    axis.plot(arc_length, values, color=color, linewidth=1.9, label="实际值")
    axis.axhline(limit, color="#dc2626", linestyle="--", linewidth=1.2,
                 label=f"+上限 {limit:.6g} {unit}")
    axis.axhline(-limit, color="#dc2626", linestyle="--", linewidth=1.2,
                 label=f"-上限 {-limit:.6g} {unit}")
    axis.axhspan(-limit, limit, color="#dc2626", alpha=0.045)

    values_array = np.asarray(values, dtype=float)
    absolute_values = np.abs(values_array)
    peak_index = int(np.argmax(absolute_values))
    peak_value = float(values_array[peak_index])
    axis.scatter(
        [arc_length[peak_index]], [peak_value], color="#f59e0b",
        edgecolor="#92400e", s=60, zorder=5,
        label=f"最大绝对值 {abs(peak_value):.6g} {unit}")
    axis.annotate(
        f"max|.|={abs(peak_value):.6g} {unit}",
        (arc_length[peak_index], peak_value),
        xytext=(8, 12 if peak_value >= 0.0 else -24),
        textcoords="offset points", fontsize=8.5,
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white",
              "edgecolor": "#e5e7eb", "alpha": 0.9},
        zorder=11)

    if logarithmic_scale:
        axis.set_yscale("symlog", linthresh=1.0e-4)
    else:
        value_min = min(float(np.min(values_array)), -limit)
        value_max = max(float(np.max(values_array)), limit)
        span = max(value_max - value_min, 1.0e-6)
        axis.set_ylim(value_min - 0.08 * span, value_max + 0.08 * span)
        axis.yaxis.set_major_locator(ticker.MaxNLocator(nbins=7))

    axis.set_title(title, fontweight="semibold")
    axis.set_xlabel("弧长 s [m]")
    axis.set_ylabel(ylabel)
    style_axis(axis)
    axis.legend(loc="best", fontsize=8.2, framealpha=0.94)


def default_output_directory(csv_path: str) -> Path:
    """优先把结果放在当前工作空间源码功能包的 output/ 中。"""
    package_name = 'hermite_quintic_bspline_osqp_generator'

    def package_output(package_dir: Path):
        if (package_dir / 'package.xml').is_file():
            return package_dir / 'output'
        return None

    cwd = Path.cwd().resolve()
    for candidate in (cwd, *cwd.parents):
        direct_output = package_output(candidate)
        if direct_output is not None:
            return direct_output
        workspace_output = package_output(candidate / 'src' / package_name)
        if workspace_output is not None:
            return workspace_output

    # ros2 run 可以从任意目录启动。source install/setup.bash 后，
    # COLCON_PREFIX_PATH 指向 <workspace>/install，可据此反查源码包。
    for variable in ('COLCON_PREFIX_PATH', 'AMENT_PREFIX_PATH'):
        for entry in os.environ.get(variable, '').split(os.pathsep):
            if not entry:
                continue
            prefix = Path(entry).expanduser().resolve()
            workspaces = [prefix, prefix.parent]
            for workspace in workspaces:
                workspace_output = package_output(
                    workspace / 'src' / package_name)
                if workspace_output is not None:
                    return workspace_output

    return Path(csv_path).expanduser().resolve().parent


def main():
    parser = argparse.ArgumentParser(
        description='离线生成 Hermite/B-spline/航向/曲率/曲率变化率 2x2 图。')
    parser.add_argument('csv_path', help='生成器输出的 CSV')
    parser.add_argument(
        '--max-curvature', type=float, default=None,
        help='显示曲率限制；省略时从 CSV 的 max_curvature_limit 读取')
    parser.add_argument(
        '--max-curvature-rate', type=float, default=None,
        help='显示曲率变化率限制；省略时从 CSV 的 max_curvature_rate_limit 读取')
    parser.add_argument(
        '--output', default='',
        help='输出图片路径；默认写入功能包 output/<csv名>_2x2.png')
    parser.add_argument(
        '--output-dir', type=Path, default=None,
        help='输出目录；默认使用功能包源码目录下的 output/')
    parser.add_argument('--dpi', type=int, default=180)
    parser.add_argument(
        '--curvature-rate-log', action='store_true',
        help='曲率变化率使用 symlog 纵轴；默认使用普通线性坐标')
    parser.add_argument(
        '--hide-coordinates', action='store_true',
        help='不显示控制点/采样点坐标，只保留编号')
    args = parser.parse_args()

    samples, control_points, hermite, poses, metrics = read_result(
        args.csv_path)
    if not samples:
        raise ValueError(f'CSV 中没有 sample 数据: {args.csv_path}')

    max_curvature_limit = args.max_curvature
    if max_curvature_limit is None:
        max_curvature_limit = float(metrics.get('max_curvature_limit', 0.5))
    max_curvature_rate_limit = args.max_curvature_rate
    if max_curvature_rate_limit is None:
        max_curvature_rate_limit = float(
            metrics.get('max_curvature_rate_limit', 2.0))

    if args.output and args.output_dir is not None:
        parser.error('--output 和 --output-dir 不能同时使用')
    if args.output:
        output_path = Path(args.output)
    else:
        output_directory = (
            args.output_dir if args.output_dir is not None
            else default_output_directory(args.csv_path))
        output_path = output_directory / (
            f'{Path(args.csv_path).stem}_2x2.png')
    output_path = output_path.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    arc_length = np.asarray(
        [point['arc_length'] for point in samples], dtype=float)
    heading = np.degrees(np.unwrap(
        np.asarray([point['yaw'] for point in samples], dtype=float)))
    curvature = np.asarray(
        [point['curvature'] for point in samples], dtype=float)
    curvature_rate = np.asarray(
        [point['curvature_rate'] for point in samples], dtype=float)

    figure, axes = plt.subplots(2, 2, figsize=(18, 12), constrained_layout=True)
    path_axis, heading_axis, curvature_axis, rate_axis = axes.flat

    if hermite:
        path_axis.plot(
            [point[0] for point in hermite],
            [point[1] for point in hermite],
            'x--', color='#64748b', linewidth=1.2, markersize=6,
            label=f'三次 Hermite 采样（{len(hermite)} 点）')
        hermite_offsets = [(6, 10), (6, -20), (6, 10), (6, 10), (6, -20), (-46, 10)]
        for index, point in enumerate(hermite):
            text = f'H{index}'
            if not args.hide_coordinates:
                text += f' ({point[0]:.3f}, {point[1]:.3f})'
            annotate_point(
                path_axis, point, text,
                offset=hermite_offsets[index % len(hermite_offsets)],
                fontsize=7.6)

    if control_points:
        path_axis.plot(
            [point[0] for point in control_points],
            [point[1] for point in control_points],
            'o--', color='#f59e0b', linewidth=1.5, markersize=7,
            label='B-spline 控制多边形')
        control_offsets = [(6, 12), (6, -22), (6, 12), (6, 12), (6, -22), (-48, 12)]
        for index, point in enumerate(control_points):
            text = f'P{index}'
            if not args.hide_coordinates:
                text += f' ({point[0]:.3f}, {point[1]:.3f})'
            annotate_point(
                path_axis, point, text,
                offset=control_offsets[index % len(control_offsets)],
                fontsize=8.0)

    path_axis.plot(
        [point['x'] for point in samples],
        [point['y'] for point in samples],
        color='#2563eb', linewidth=2.7, label='优化后五次 B-spline')
    path_axis.scatter(
        [samples[0]['x']], [samples[0]['y']],
        color='#16a34a', s=90, zorder=12, label='起点')
    path_axis.scatter(
        [samples[-1]['x']], [samples[-1]['y']],
        color='#dc2626', s=110, marker='*', zorder=12, label='终点')

    sample_span = max(
        max(point['x'] for point in samples) - min(point['x'] for point in samples),
        max(point['y'] for point in samples) - min(point['y'] for point in samples),
        1.0)
    arrow_length = max(0.35, 0.08 * sample_span)
    if 'start' in poses:
        draw_heading(path_axis, poses['start'], '起点航向', arrow_length)
    if 'goal' in poses:
        draw_heading(path_axis, poses['goal'], '终点航向', arrow_length)
    if 'start' in poses and 'goal' in poses:
        draw_dimensions(path_axis, poses['start'], poses['goal'], samples)

    max_curvature = float(np.max(np.abs(curvature)))
    max_curvature_rate = float(np.max(np.abs(curvature_rate)))
    total_length = float(arc_length[-1] - arc_length[0])
    chord_length = 0.0
    if 'start' in poses and 'goal' in poses:
        chord_length = math.hypot(
            poses['goal'][0] - poses['start'][0],
            poses['goal'][1] - poses['start'][1])
    start_yaw = math.degrees(samples[0]['yaw'])
    end_yaw = math.degrees(samples[-1]['yaw'])
    summary = (
        f"起点: ({samples[0]['x']:.3f}, {samples[0]['y']:.3f}) m, "
        f"航向 {start_yaw:.2f}°\n"
        f"终点: ({samples[-1]['x']:.3f}, {samples[-1]['y']:.3f}) m, "
        f"航向 {end_yaw:.2f}°\n"
        f"弦长: {chord_length:.3f} m   轨迹长度: {total_length:.3f} m\n"
        f"max|κ| = {max_curvature:.6f} 1/m\n"
        f"max|dκ/ds| = {max_curvature_rate:.6f} 1/m²")
    path_axis.text(
        0.015, 0.015, summary, transform=path_axis.transAxes,
        va='bottom', ha='left', fontsize=8.6, linespacing=1.35,
        bbox={'boxstyle': 'round,pad=0.45', 'facecolor': 'white',
              'edgecolor': '#cbd5e1', 'alpha': 0.94}, zorder=20)
    path_axis.set_title(
        f'(a) 五次 B-spline 轨迹、{len(control_points)} 个控制点与起终点航向',
        fontweight='semibold')
    path_axis.set_xlabel('x [m]')
    path_axis.set_ylabel('y [m]')
    path_axis.axis('equal')
    style_axis(path_axis)
    path_axis.legend(loc='upper left', fontsize=8.0, framealpha=0.94)
    path_axis.xaxis.set_major_locator(ticker.MaxNLocator(nbins=8))
    path_axis.yaxis.set_major_locator(ticker.MaxNLocator(nbins=8))

    heading_axis.plot(
        arc_length, heading, color='#0891b2', linewidth=2.2, label='航向角')
    heading_axis.scatter(
        [arc_length[0], arc_length[-1]], [heading[0], heading[-1]],
        color=['#16a34a', '#dc2626'], s=65, zorder=5,
        label='起终点')
    for index, (x_value, y_value, color) in enumerate((
            (arc_length[0], heading[0], '#16a34a'),
            (arc_length[-1], heading[-1], '#dc2626'))):
        label = '起点' if index == 0 else '终点'
        heading_axis.annotate(
            f'{label}: s={x_value:.3f} m\n航向={y_value:.2f}°',
            (x_value, y_value),
            xytext=(10, 14 if index == 0 else -32),
            textcoords='offset points', fontsize=8.5, color=color,
            bbox={'boxstyle': 'round,pad=0.25', 'facecolor': 'white',
                  'edgecolor': '#d1d5db', 'alpha': 0.92})
    y_range = float(np.max(heading) - np.min(heading))
    heading_axis.set_ylim(float(np.min(heading)) - 0.12 * max(y_range, 1.0),
                          float(np.max(heading)) + 0.12 * max(y_range, 1.0))
    heading_axis.set_title('(b) 航向角随弧长变化', fontweight='semibold')
    heading_axis.set_xlabel('弧长 s [m]')
    heading_axis.set_ylabel('航向角 [°]')
    heading_axis.yaxis.set_major_locator(ticker.MaxNLocator(nbins=7))
    style_axis(heading_axis)
    heading_axis.legend(loc='best', fontsize=8.2, framealpha=0.94)

    plot_limit_metric(
        curvature_axis, arc_length, curvature,
        max_curvature_limit, '(c) 曲率与最大曲率约束', '曲率 κ [1/m]',
        '#7c3aed', '1/m')
    plot_limit_metric(
        rate_axis, arc_length, curvature_rate,
        max_curvature_rate_limit, '(d) 曲率变化率与最大变化率约束',
        '曲率变化率 dκ/ds [1/m²]', '#ea580c', '1/m²',
        logarithmic_scale=args.curvature_rate_log)

    csv_max_curvature = metrics.get('max_abs_curvature')
    csv_max_curvature_rate = metrics.get('max_abs_curvature_rate')
    if csv_max_curvature is not None:
        curvature_axis.text(
            0.02, 0.98,
            f'CSV 最大曲率: {csv_max_curvature:.6f} 1/m\n'
            f'限制: ±{max_curvature_limit:.6f} 1/m',
            transform=curvature_axis.transAxes, va='top', ha='left',
            fontsize=8.5,
            bbox={'boxstyle': 'round,pad=0.25', 'facecolor': 'white',
                  'edgecolor': '#d1d5db', 'alpha': 0.92})
    if csv_max_curvature_rate is not None:
        rate_axis.text(
            0.02, 0.98,
            f'CSV 最大曲率变化率: {csv_max_curvature_rate:.6f} 1/m²\n'
            f'限制: ±{max_curvature_rate_limit:.6f} 1/m²',
            transform=rate_axis.transAxes, va='top', ha='left',
            fontsize=8.5,
            bbox={'boxstyle': 'round,pad=0.25', 'facecolor': 'white',
                  'edgecolor': '#d1d5db', 'alpha': 0.92})

    figure.suptitle(
        f'三次 Hermite 初始化与 {len(control_points)} 控制点五次 B-spline OSQP 优化结果\n'
        f'轨迹长度 {total_length:.3f} m | 弦长 {chord_length:.3f} m | '
        f'max|κ| {max_curvature:.6f} 1/m | '
        f'max|dκ/ds| {max_curvature_rate:.6f} 1/m²',
        fontsize=15, fontweight='bold', linespacing=1.5)

    figure.savefig(
        str(output_path), dpi=args.dpi, bbox_inches='tight',
        pad_inches=0.25,
        facecolor='white')

    print(
        f'samples={len(samples)} '
        f'max_abs_curvature={max_curvature:.6f} '
        f'max_abs_curvature_rate={max_curvature_rate:.6f}')
    print(f'figure saved: {output_path}')
    print(
        f'limits used: max_curvature={max_curvature_limit:.6f} 1/m, '
        f'max_curvature_rate={max_curvature_rate_limit:.6f} 1/m²')


if __name__ == '__main__':
    main()
