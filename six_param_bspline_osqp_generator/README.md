# six_param_bspline_osqp_generator

该功能包用于根据起点和终点位姿生成一条三次 B-spline 曲线。它不直接把每个控制点都作为优化变量，而是把 6 个控制点压缩成 6 个几何参数，再用 OSQP 在变量边界、最大曲率和平滑性约束下求最优参数。

## 控制点参数化

优化变量为：

```text
x = [ds, de, dt2, dn2, dt3, dn3]
```

6 个控制点为：

```text
P0 = S
P1 = S + ds * Ts
P2 = S + dt2 * Tc + dn2 * Nc
P3 = E - dt3 * Tc + dn3 * Nc
P4 = E - de * Te
P5 = E
```

其中：

```text
S  = 起点位置
E  = 终点位置
Ts = 起点航向单位向量
Te = 终点航向单位向量
Tc = (E - S) / |E - S|
Nc = (-Tc.y, Tc.x)
```

因为使用三次 clamped B-spline，节点向量首尾重复度为 `p + 1`。曲线硬通过 `P0` 和 `P5`，起点切向由 `P1 - P0` 决定，终点切向由 `P5 - P4` 决定，所以起点、终点的位置和航向都是硬约束。

## OSQP 问题

目标函数由几部分组成：

- `weight_reference`：让 6 个变量靠近参考初值。
- `weight_first_difference`：惩罚相邻控制点距离，抑制控制多边形过长。
- `weight_second_difference`：惩罚二阶差分，提高曲线平滑性。
- `weight_third_difference`：惩罚三阶差分，降低曲率突变。
- `weight_normal_offset`：惩罚 `dn2/dn3` 法向偏移，让曲线不要过度绕行。
- `regularization`：给 Hessian 加微小正则，提升数值稳定性。

线性约束包括：

- `ds_min <= ds <= ds_max`
- `de_min <= de <= de_max`
- `dt2_min <= dt2 <= L * dt2_max_ratio`
- `dt3_min <= dt3 <= L * dt3_max_ratio`
- `|dn2| <= normal_offset_max`
- `|dn3| <= normal_offset_max`

上述约束均为 6 个变量各自的独立上下界，不再额外限制
`dt2 + dt3`，因此 `P2/P3` 不要求沿起终点连线方向保持顺序。

最大曲率约束 `|kappa| <= max_curvature` 是非线性的，代码采用序列线性化处理：先用无曲率线性化约束的 QP 得到初值，然后在若干采样点处对曲率做一阶线性近似，再重复求解 OSQP。最终会重新采样计算最大曲率，若仍超过限制，生成失败并返回错误信息。

## B-spline 后端配置

功能包内置了独立的 `bspline_curve.hpp/.cpp`，不依赖其他功能包。配置字段和 `bspline_control_point_generator` 保持一致：

```yaml
cubic_bspline_osqp:
  enabled: true
  param_mode: 1
  basis_mode: 3
  control_point_method: 0
```

含义如下：

- `enabled`：是否使用独立 `BsplineCurve` 后端生成节点向量、采样点和曲率。
- `param_mode`：参数化方式，`0=均匀`，`1=向心`，`2=弦长`。
- `basis_mode`：基函数/节点向量模式，`0=uniform open`，`1=uniform clamped`，`2=non-uniform clamped`，`3=quasi-uniform`。
- `control_point_method`：控制点后处理方式，`0=直接使用 OSQP 控制点`，`1=插值求控制点`，`2=逼近求控制点`。

本功能包的 6 个变量本身就是控制点几何参数，想严格保持起终点位置和航向时，建议 `basis_mode` 使用 `1/2/3`，`control_point_method` 保持 `0`。

## 文件结构

```text
six_param_bspline_osqp_generator/
  CMakeLists.txt
  package.xml
  include/six_param_bspline_osqp_generator/six_param_bspline_osqp_generator.hpp
  src/six_param_bspline_osqp_generator.cpp
  src/six_param_bspline_osqp_generator_demo.cpp
  params/six_param_bspline_osqp_generator_demo.yaml
  launch/six_param_bspline_osqp_generator_demo.launch.py
  scripts/plot_six_param_bspline_result.py
```

## 主要接口

```cpp
six_param_bspline_osqp_generator::SixParamBsplineOsqpGeneratorConfig config;
config.max_curvature = 0.5;

six_param_bspline_osqp_generator::Pose2d start;
start.x = 0.0;
start.y = 0.0;
start.yaw = 0.0;

six_param_bspline_osqp_generator::Pose2d goal;
goal.x = 6.0;
goal.y = 2.0;
goal.yaw = 0.0;

six_param_bspline_osqp_generator::SixParamBsplineOsqpGenerator generator(config);
six_param_bspline_osqp_generator::SixParamBsplineOsqpResult result;
const bool ok = generator.generate(start, goal, &result);
```

`result.control_points` 保存 6 个控制点，`result.sampled_points` 保存按弧长近似等间距采样后的轨迹点，`result.maximum_abs_curvature` 保存最终曲率校验结果。

## 编译

```bash
cd /home/zg/pathplan/path_planner
source /opt/ros/humble/setup.bash
colcon build --packages-up-to six_param_bspline_osqp_generator
source install/setup.bash
```

## 运行 demo

```bash
cd /home/zg/pathplan/path_planner
source install/setup.bash
ros2 launch six_param_bspline_osqp_generator six_param_bspline_osqp_generator_demo.launch.py
```

默认配置文件：

```text
src/six_param_bspline_osqp_generator/params/six_param_bspline_osqp_generator_demo.yaml
```

默认 CSV 输出：

```text
/tmp/six_param_bspline_osqp_generator/demo.csv
```

## 可视化

保存图片：

```bash
ros2 run six_param_bspline_osqp_generator plot_six_param_bspline_result.py \
  /tmp/six_param_bspline_osqp_generator/demo.csv \
  --max-curvature 0.5 \
  --output /tmp/six_param_bspline_osqp_generator/demo.png
```

弹窗显示：

```bash
ros2 run six_param_bspline_osqp_generator plot_six_param_bspline_result.py \
  /tmp/six_param_bspline_osqp_generator/demo.csv \
  --max-curvature 0.5
```

可视化窗口包含三部分：轨迹与控制点、航向角随弧长变化、曲率随弧长变化。曲率图会画出 `max_curvature` 上下限。

## 循环测试快照

循环测试脚本会按编号生成多组起终点测试，输出对应 CSV 和 PNG 快照。PNG 中会标注起点、终点航向箭头。
如果某个 case 因为最大曲率或线性化约束不可行而生成失败，脚本也会保存同编号的失败 PNG 和 `.log`，方便直接看是哪组位姿触发的。

```bash
cd /home/zg/pathplan/path_planner
source install/setup.bash
ros2 run six_param_bspline_osqp_generator run_six_param_bspline_loop_test.py \
  --output-dir /tmp/six_param_bspline_osqp_generator/loop_snapshots \
  --case-count 10 \
  --max-curvature 0.5
```

输出示例：

```text
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_000.csv
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_000.png
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_001.csv
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_001.png
```

失败 case 的输出示例：

```text
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_076.png
/tmp/six_param_bspline_osqp_generator/loop_snapshots/case_076.log
```

如果要复用指定 YAML 参数：

```bash
ros2 run six_param_bspline_osqp_generator run_six_param_bspline_loop_test.py \
  --params-file /home/zg/pathplan/path_planner/src/six_param_bspline_osqp_generator/params/six_param_bspline_osqp_generator_demo.yaml \
  --output-dir /tmp/six_param_bspline_osqp_generator/loop_snapshots
```
