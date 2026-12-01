# hermite_quintic_bspline_osqp_generator

根据起点和终点位姿生成一条由三次 Hermite 曲线初始化、控制点数量可配置的
五次 clamped B-spline；优化后的 B-spline 轨迹按弧长步长采样输出。最终控制点由
OSQP 求解，并显式约束起终点位置/航向、位置走廊、最大曲率及最大曲率变化率。

参考实现：`../four_control_point_bspline_osqp_generator`。

## 生成流程

1. 起点、终点位姿分别为 `S=(xs, ys, theta_s)`、`E=(xe, ye, theta_e)`。
2. 使用三次 Hermite 曲线拟合起终点位置和航向：
   `H(t) = h00*S + h10*D_s + h01*E + h11*D_e`，
   其中 `D_s = tangent_scale * |E-S| * T_s`，`D_e = tangent_scale * |E-S| * T_e`。
3. 按 `hermite.control_point_count` 在 Hermite 曲线参数 `t=0...1` 上等参数采样
   控制点，包含起点和终点，最少为 6 个。
4. 将 `N` 个 Hermite 采样点作为 `N` 个 B-spline 控制点初值，优化变量为
   `x = [P0x,P0y,P1x,P1y,...,P(N-1)x,P(N-1)y]`，共 `2N` 维。
5. 优化后的 B-spline 按 `output.sample_step` [m] 做等弧长采样，生成最终轨迹点。
   采样区间数取 `ceil(曲线长度 / sample_step)`，因此实际相邻采样点间距不会大于
   配置步长。
6. 使用 OSQP 最小化：
   - `weight_first_difference = 1.0`
   - `weight_second_difference = 100.0`
   - `weight_third_difference = 10.0`
   - 可选参考项和一阶正则。
7. 线性约束：
   - 起点/终点位置硬约束；
   - 起点/终点航向硬约束（控制点切向平行 + 正控制柄长度）；
   - 起点/终点曲率目标硬约束（`constraints.endpoint_curvature.*`，默认均为
     `0.0`）；
   - Hermite 采样点附近的逐点位置走廊约束；
   - 可选全局 `x/y` 工作空间约束；
   - 最大曲率 `|kappa| <= max_curvature`；
   - 最大曲率变化率 `|d kappa / ds| <= max_curvature_rate`。
8. 曲率与曲率变化率是非线性量，采用序列线性化。曲率变化率使用精确解析式：

   ```text
   q = |C'(u)|^2
   kappa = (v x a) / q^(3/2)
   d kappa / ds = [(v x j) q - 3 (v x a)(v . a)] / q^3
   ```

   其中 `v=C'(u)`、`a=C''(u)`、`j=C'''(u)`。每轮在当前控制点处计算该式及其
   对控制点的解析梯度，再作为线性上下界约束交给 OSQP；每轮求解后重新采样校验，
   超过 `constraint_satisfaction_tolerance` 时继续迭代；最终仍不满足则返回失败。

## 控制点与航向

控制点数量由 YAML 参数 `hermite.control_point_count` 配置，默认值为 `6`，
最小值为 `6`。Hermite 曲线在该数量下等参数采样，采样点同时作为 B-spline 控制点
初值。`N` 个控制点的 clamped 五次 B-spline 节点向量按均匀节点生成。例如 `N=6`
时为：

```text
[0,0,0,0,0,0,1,1,1,1,1,1]
```

当 `N=8` 时为：

```text
[0,0,0,0,0,0,1/3,2/3,1,1,1,1,1,1]
```

起终点航向硬约束采用：

```text
(P1 - P0) // T_start
(P1 - P0) dot T_start >= endpoint_handle_min
(P(N-1) - P(N-2)) // T_goal
(P(N-1) - P(N-2)) dot T_goal >= endpoint_handle_min
```

其中 `T_start/T_goal` 由 `Pose2d.yaw` 和 `forward` 得到。`forward=false` 时
航向切向取反。

起终点曲率为硬约束时，对 `N` 个控制点的 clamped 五次 B-spline 增加：

```text
n_start . (P2 - P1) = 0
n_goal  . (P(N-2) - P(N-3)) = 0
```

其中 `n_start/n_goal` 分别是起终点航向的法向量。它等价于首段
`P0,P1,P2` 共线、末段 `P(N-3),P(N-2),P(N-1)` 共线，因此
`kappa(0)=kappa(1)=0`。五次 B-spline 在内部节点处具有 C4 连续性。

## 编译

```bash
cd /home/zg/local_path_planner
source /opt/ros/humble/setup.bash
colcon build --packages-up-to hermite_quintic_bspline_osqp_generator
source install/setup.bash
```

## 运行 demo

推荐通过 launch 文件运行，它会自动加载安装目录中的 YAML 参数：

```bash
ros2 launch hermite_quintic_bspline_osqp_generator \
  hermite_quintic_bspline_osqp_generator_demo.launch.py
```

默认 CSV：

```text
/tmp/hermite_quintic_bspline_osqp_generator/demo.csv
```

如果直接使用 `ros2 run ... <可执行文件>`，YAML **不会自动加载**，程序会使用代码里的
默认参数。此时必须显式传入参数文件：

```bash
ros2 run hermite_quintic_bspline_osqp_generator \
  hermite_quintic_bspline_osqp_generator_demo \
  --ros-args \
  --params-file \
  src/hermite_quintic_bspline_osqp_generator/params/hermite_quintic_bspline_osqp_generator_demo.yaml
```

修改 YAML 后，launch 使用的是 `install/` 下的副本。因此需要重新编译并重新
source 环境：

```bash
colcon build --packages-select hermite_quintic_bspline_osqp_generator
source install/setup.bash
```

也可以在命令行临时覆盖已加载的参数，例如：

```bash
ros2 run hermite_quintic_bspline_osqp_generator \
  hermite_quintic_bspline_osqp_generator_demo \
  --ros-args \
  --params-file \
  install/hermite_quintic_bspline_osqp_generator/share/hermite_quintic_bspline_osqp_generator/params/hermite_quintic_bspline_osqp_generator_demo.yaml \
  -p goal.x:=6.0 \
  -p goal.y:=2.0 \
  -p goal.yaw_deg:=0.0
```

## 离线可视化

可视化脚本强制使用 Matplotlib 的 `Agg` 后端，不需要 `DISPLAY`、X11 或图形桌面，
可以直接在终端/SSH/CI 环境中生成 PNG。脚本会显式加载 Noto CJK、文泉驿等中文字体，
并强制坐标轴使用普通十进制刻度，避免出现只有网格线、没有刻度数字或中文方框的问题。

```bash
ros2 run hermite_quintic_bspline_osqp_generator \
  plot_hermite_quintic_bspline_osqp_generator.py \
  /tmp/hermite_quintic_bspline_osqp_generator/demo.csv \
  --dpi 180
```

不指定 `--max-curvature` 和 `--max-curvature-rate` 时，脚本直接从生成器写入 CSV 的
`max_curvature_limit`、`max_curvature_rate_limit` 读取实际 YAML 限制，不再使用旧版
代码里写死的 `0.5 / 2.0`。如果显式传入这两个参数，它们只覆盖图中的限制线，不会
改变已经生成的轨迹，也不会重新运行优化器。

不指定 `--output` 时，图片默认写到当前工作空间源码功能包的：

```text
src/hermite_quintic_bspline_osqp_generator/output/<csv文件名>_2x2.png
```

也可以显式指定输出目录或完整路径：

```bash
ros2 run hermite_quintic_bspline_osqp_generator \
  plot_hermite_quintic_bspline_osqp_generator.py \
  /tmp/hermite_quintic_bspline_osqp_generator/demo.csv \
  --output-dir \
  src/hermite_quintic_bspline_osqp_generator/output \
  --dpi 180
```

```bash
ros2 run hermite_quintic_bspline_osqp_generator \
  plot_hermite_quintic_bspline_osqp_generator.py \
  /tmp/hermite_quintic_bspline_osqp_generator/demo.csv \
  --output src/hermite_quintic_bspline_osqp_generator/output/demo_2x2.png \
  --dpi 180
```

脚本生成 2x2 图：

1. 左上：优化后的 B-spline、`N` 个 Hermite 采样点、`N` 个 B-spline 控制点及
   控制多边形、起终点航向箭头；同时显示控制点/采样点坐标、起终点坐标和航向角、
   弦长、轨迹长度，以及包围盒尺寸 `Delta x`、`Delta y` 的数字标注；
2. 右上：航向角随弧长的变化，并标出起终点对应的弧长和航向角；
3. 左下：曲率 `kappa(s)`、`+/-max_curvature` 限制线、最大绝对曲率及 CSV 记录值；
4. 右下：曲率变化率 `d kappa/ds`、`+/-max_curvature_rate` 限制线、最大绝对值及
   CSV 记录值。默认使用普通线性纵轴，便于直接读取数字；需要观察接近零的细节时可加
   `--curvature-rate-log` 改用 `symlog`。

常用选项：

- `--dpi 180`：输出图片分辨率；
- `--hide-coordinates`：隐藏控制点和 Hermite 采样点的坐标，只保留 `P0~P(N-1)`、
  `H0~H(N-1)` 编号；
- `--curvature-rate-log`：仅对曲率变化率子图启用 `symlog` 纵轴。

`--max-curvature` 和 `--max-curvature-rate` 是可选覆盖项。正常情况下不要传入，
让脚本读取 CSV 中与本次优化一致的实际限制值；只有分析旧 CSV 或临时对比不同限制线时
才显式覆盖。

## tangent_scale 参数

`tangent_scale` 只控制三次 Hermite 初始化曲线在起点和终点处的切向长度，
不改变航向方向。设起终点弦长为：

```text
L = ||E - S||
```

则 Hermite 端点导数为：

```text
D_s = tangent_scale * L * T_start
D_e = tangent_scale * L * T_goal
```

其中 `T_start`、`T_goal` 是由 `Pose2d.yaw` 和 `forward` 得到的单位切向量。
`tangent_scale: 0.5` 表示起点和终点的 Hermite 切向长度都取起终点弦长的一半。

- 数值越大：初始化曲线更容易沿起终点航向“拉出去”，适合较大的转向，但可能
  产生过冲、S 弯或自交；
- 数值越小：曲线更接近起终点之间的直线弦，但在急转弯时往往需要更大的曲率；
- 该参数只影响 Hermite 初值及位置走廊的参考点，最终起终点位置/航向仍由 OSQP
  硬约束保证；
- 常用范围约为 `0.3 ~ 1.0`，默认 `0.5` 是平滑性和转弯能力之间的折中。

如果优化结果不满足曲率约束，可以先把 `tangent_scale` 调小，或适当增大
`position_corridor_margin`/迭代次数。

## C++ 接口

```cpp
#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"

using namespace hermite_quintic_bspline_osqp_generator;

GeneratorConfig config;
config.weights.first_difference = 1.0;
config.weights.second_difference = 100.0;
config.weights.third_difference = 10.0;
config.hermite.control_point_count = 6;
config.output_sample_step = 0.05;
config.constraints.max_curvature = 0.5;
config.constraints.max_curvature_rate = 1.0;
config.constraints.enforce_start_curvature = true;
config.constraints.start_curvature_target = 0.0;
config.constraints.enforce_goal_curvature = true;
config.constraints.goal_curvature_target = 0.0;
config.constraints.position_corridor_margin = 0.5;

Pose2d start;
start.x = 0.0;
start.y = 0.0;
start.yaw = 0.0;

Pose2d goal;
goal.x = 6.0;
goal.y = 2.0;
goal.yaw = 0.0;

HermiteQuinticBsplineOsqpGenerator generator(config);
GeneratorResult result;
if (!generator.generate(start, goal, &result)) {
  // result.error_message
}
```

结果字段：

- `result.hermite_samples`：`N` 个三次 Hermite 采样点；
- `result.control_points`：`N` 个优化后的 B-spline 控制点；
- `result.knot_vector`：clamped 五次 B-spline 节点向量；
- `result.sampled_path`：优化后的 B-spline 按 `output.sample_step` 做等弧长采样后
  的结果，含曲率和曲率变化率；
- `result.maximum_abs_curvature`；
- `result.maximum_abs_curvature_rate`；
- `result.start_curvature` / `result.goal_curvature`：解析计算的端点曲率；
- `result.start_curvature_target` / `result.goal_curvature_target`：配置的端点曲率目标；
- `result.start_curvature_constraint_satisfied` /
  `result.goal_curvature_constraint_satisfied`：两端曲率硬约束是否满足；
- `result.endpoint_curvature_constraint_satisfied`：两端曲率硬约束整体是否满足；
- `result.endpoint_zero_curvature_satisfied`：兼容旧接口的别名；
- `result.endpoint_constraints_satisfied`。

## 约束说明

位置约束当前实现为“Hermite 采样点周围的轴对齐走廊”：

```text
H_x(u) - margin <= B_x(u) <= H_x(u) + margin
H_y(u) - margin <= B_y(u) <= H_y(u) + margin
```

如果已经拿到占据栅格或局部地图，建议在 `addPositionConstraints()` 中替换为
每个采样点的实际可通行区间；当前包不直接依赖 `nav_msgs`/地图消息，以避免把
地图接口和曲线生成器耦合在一起。

曲率变化率使用精确导数：

```text
q = |C'(u)|^2
d kappa / ds = [(v x j) q - 3 (v x a)(v . a)] / q^3
```

该非线性约束通过一阶解析线性化进入 OSQP，最终结果使用更密的采样点重新校验。
`d kappa / ds` 的解析梯度为：

```text
dc   = dv x j + v x dj
dk   = dv x a + v x da
ddot = dv . a + v . da
dq   = 2 v . dv

dr = dc/q^2
   - 2 c dq/q^3
   - 3 (dk dot + k ddot)/q^3
   + 9 k dot dq/q^4
```

其中 `c=v x j`、`k=v x a`、`dot=v . a`。

端点曲率目标通过 YAML 配置：

```yaml
constraints:
  endpoint_curvature:
    start:
      enforce: true
      target: 0.0   # [1/m]
    goal:
      enforce: true
      target: 0.0   # [1/m]
```

`target: 0.0` 使用 clamped B-spline 首末 Bezier 控制点共线的精确线性等式。
非零 `target` 使用上述曲率解析梯度做 SCP 线性化等式约束。`enforce: false`
可单独释放起点或终点曲率约束。
