# control_point_gennerator

该功能包用于测试 Hermite 初值 + 四变量穷举控制点生成方法。它不依赖 OSQP，也不依赖其他功能包；包内自带 `bspline_curve.cpp`，用配置选择 B-spline 的节点向量和控制点生成方式。

核心思路是：

1. 用起点 `S/yaw_s` 和终点 `E/yaw_e` 生成一条 Cubic Hermite 粗曲线。
2. 在 Hermite 上采样 `H0~H5`，其中 `H0=S`、`H5=E`。
3. 将 `H1` 投影到起点航向 `Ts` 得到 `ds`，将 `H4` 投影到终点航向 `Te` 得到 `de`。
4. `P1=S+ds*Ts`、`P4=E-de*Te` 固定，不再搜索。
5. 枚举 `dt2/dn2/dt3/dn3` 生成 `P2/P3`。
6. 对候选控制点检查弦长顺序、法向偏移、控制点几何和最大曲率等约束。
7. 对可行候选统计路径长度和平滑代价，归一化后综合评分择优。

## 控制点来源

最终仍输出 6 个参数：

```text
x = [ds, de, dt2, dn2, dt3, dn3]
```

但当前算法只搜索 4 个变量：

```text
search = [dt2, dn2, dt3, dn3]
```

`ds/de` 由 Hermite 曲线投影得到，用来固定 `P1/P4`，不参与网格搜索。

6 个几何参考点为：

```text
P0 = S
P1 = S + ds * Ts              # 固定
P2 = S + dt2 * Tc + dn2 * Nc
P3 = E - dt3 * Tc + dn3 * Nc
P4 = E - de * Te              # 固定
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

默认 `control_point_method=0` 时，这 6 个点直接作为三次 B-spline 控制点。使用 clamped 类节点向量时，曲线硬通过起点和终点，且首末控制边方向约束起终点航向。

## Hermite 投影

当前唯一搜索方式是：先用 Hermite 固定 `P1/P4`，再只放开 `P2/P3` 的弦线坐标和法向偏移。配置块仍命名为 `normal_relax`，用于放置 Hermite 预处理参数。

Hermite 的端点切向量为：

```text
Ms = ls * Ts
Me = le * Te
```

其中 `ls/le` 由 `hermite_tangent_length_ratio * |E-S|` 给出，并受 `ds_min/ds_max`、`de_min/de_max` 限制。构造 `H(t)` 后，在 `t1/t2/t3/t4` 上采样：

```text
H0 = S
H1 = H(t1)
H2 = H(t2)
H3 = H(t3)
H4 = H(t4)
H5 = E
```

`ds/de` 由 `H1/H4` 投影得到：

```text
ds = dot(H1 - S, Ts)
de = dot(E - H4, Te)

P1 = S + ds * Ts
P4 = E - de * Te
```

`H2/H3` 只作为 `dt2/dn2/dt3/dn3` 的参考初值；真正搜索时枚举这四个变量：

```text
P2 = S + dt2 * Tc + dn2 * Nc
P3 = E - dt3 * Tc + dn3 * Nc
```

默认：

```yaml
normal_relax:
  hermite_t1: 0.2
  hermite_t2: 0.4
  hermite_t3: 0.6
  hermite_t4: 0.8
  hermite_tangent_length_ratio: 0.25
```

这里 `t1/t2/t3/t4` 是 Hermite 曲线参数，不是弦长。

## Normal Relax 搜索

网格搜索只生成 `dt2/dt3/dn2/dn3` 候选值。每个变量默认按候选点数量生成离散值，`count` 表示候选点个数，包含上下界：

```yaml
grid:
  use_count: true
  dt2_count: 9
  dt3_count: 9
  dn_count: 9
  include_reference_value: false
```

过滤前最多生成：

```text
dt2_count * dt3_count * dn_count * dn_count
= 9 * 9 * 9 * 9
= 6561
```

如果希望使用离散间距，可以设置 `use_count=false`：

```yaml
grid:
  use_count: false
  dt2_step: 0.25
  dt3_step: 0.25
  dn_step: 0.25
```

`include_reference_value=true` 时，会额外把参考初值插入候选集合，因此实际候选数可能比 `count` 乘积更大。

`dt2_min/dt3_min` 是基础下界，不一定是最终搜索下界。为了保证控制点顺序，当 `enforce_chord_progression=true` 时，代码会先把下界动态抬高：

```text
dt2_lower = max(dt2_min, proj(P1) + chord_progress_margin)
dt3_lower = max(dt3_min, de * dot(Te,Tc) + chord_progress_margin)
```

其中：

```text
proj(P1) = dot(P1 - S, Tc) = ds * dot(Ts,Tc)
P3_proj = L - dt3
P4_proj = L - de * dot(Te,Tc)
```

这样可以在生成轨迹前就保证 `P2` 的弦线坐标大于 `P1`，并保证 `P3` 的弦线坐标小于 `P4`。如果起终点航向都和弦线方向一致，那么它就近似等价于：

```text
dt2 > ds
dt3 > de
```

搜索流程：

1. 用 Hermite 计算 `H1~H4`，投影得到固定的 `ds/de` 和参考的 `dt2/dn2/dt3/dn3`。
2. 根据起终点距离和变量边界生成 `dt2/dt3/dn` 候选集合。
3. 过滤法向为 0 的候选，默认只要 `dn2` 或 `dn3` 为 0 就筛掉。
4. 过滤间隔约束 `dt2 + dt3 <= min(L - order_margin, chord_sum_max_ratio * L)`。
5. 过滤中点约束 `dt2 < L / 2` 和 `dt3 < L / 2`，保证 `P2` 位于弦线前半段、`P3` 位于弦线后半段。
6. 过滤内点顺序约束 `dt2 < L - dt3`。
7. 过滤弦长递增约束，要求控制点投影到起终点弦线后的坐标严格递增。
8. 过滤端点航向约束，要求 `P1-P0` 对齐起点航向、`P5-P4` 对齐终点航向。
9. 用候选变量生成 6 个几何参考点。
10. 通过包内 `bspline_curve.cpp` 按配置生成最终 B-spline 控制点、节点向量和采样轨迹。
11. 对最终采样轨迹首末航向做复核。
12. 计算最大曲率，严格过滤 `|kappa| > max_curvature` 的候选。
13. 对剩余候选统计路径长度 `L` 和平滑代价 `S`，归一化后计算综合评分 `J`，选择 `J` 最小值。

相关配置：

```yaml
constraints:
  enforce_chord_progression: true
  chord_progress_margin: 0.01
  enforce_midpoint_split: true
  midpoint_split_margin: 0.01
  enforce_dt2_less_than_dt3: true
  dt2_dt3_margin: 0.01
  enforce_direct_control_points_for_heading: true
  enforce_endpoint_heading: true
  endpoint_heading_tolerance_deg: 1.0
  endpoint_tangent_min_length: 0.05
  enforce_sampled_endpoint_heading: true
  sampled_endpoint_heading_tolerance_deg: 1.0
  reject_zero_normal_offsets: true
  zero_normal_offset_epsilon: 0.000000001
```

其中 `chord_progress_margin` 是相邻控制点弦长投影的最小递增量；`midpoint_split_margin` 用于实现严格中点约束，代码实际检查 `dt2 <= L / 2 - margin` 和 `dt3 <= L / 2 - margin`。
`dt2_dt3_margin` 用于实现严格 `P2` 在 `P3` 之前。因为 `dt3` 是从终点往回量，代码实际检查 `dt2 + margin <= L - dt3`。
起终点航向硬约束依赖 `P1-P0` 和 `P5-P4` 两条控制边，因此 `enforce_direct_control_points_for_heading=true` 时会要求 `cubic_bspline_progressive.control_point_method=0`。如果要测试插值或逼近控制点方式，需要先关闭该硬约束，然后通过采样首末航向复核结果。
`reject_zero_normal_offsets=true` 时，`|dn2| <= zero_normal_offset_epsilon` 或 `|dn3| <= zero_normal_offset_epsilon` 的候选会在生成轨迹前被筛掉。

候选先经过端点航向、弦长顺序、最大曲率等约束过滤；通过约束后再按归一化代价函数选择最优。先对所有可行候选统计：

```text
L = 采样轨迹弧长
S = weight_first_difference  * 一阶差分平方和
  + weight_second_difference * 二阶差分平方和
  + weight_third_difference  * 三阶差分平方和
```

然后归一化：

```text
L_norm = (L - L_min) / (L_max - L_min)
S_norm = (S - S_min) / (S_max - S_min)
J      = weight_length * L_norm + weight_smooth * S_norm
```

相关权重：

- `weight_length`：归一化路径长度权重，默认 `0.6`。
- `weight_smooth`：归一化平滑代价权重，默认 `0.4`。
- `weight_first_difference`：平滑项内部的一阶差分权重。
- `weight_second_difference`：平滑项内部的二阶差分权重。
- `weight_third_difference`：平滑项内部的三阶差分权重。

## B-spline 后端配置

包内自带 `bspline_curve.hpp/.cpp`，不依赖其他功能包：

```yaml
cubic_bspline_progressive:
  enabled: true
  param_mode: 1
  basis_mode: 3
  control_point_method: 0
```

含义：

- `enabled`：是否使用独立 `BsplineCurve` 后端。
- `param_mode`：参数化方式，`0=均匀`，`1=向心`，`2=弦长`。
- `basis_mode`：节点/基函数模式，`0=uniform open`，`1=uniform clamped`，`2=non-uniform clamped`，`3=quasi-uniform`。
- `control_point_method`：`0=直接使用穷举得到的 6 个点`，`1=插值求控制点`，`2=逼近求控制点`。

严格保持起终点位置和航向时，建议 `basis_mode` 使用 `1/2/3`，`control_point_method` 保持 `0`。

## 编译

```bash
cd /home/zg/pathplan/path_planner
source /opt/ros/humble/setup.bash
colcon build --packages-up-to control_point_gennerator
source install/setup.bash
```

## 运行 test

```bash
cd /home/zg/pathplan/path_planner
source install/setup.bash
ros2 launch control_point_gennerator control_point_gennerator_test.launch.py
```

运行成功后会把最后一次最优结果保存到：

```text
/tmp/control_point_gennerator/latest.csv
```

CSV 中包含起点/终点、6 个变量、最终控制点，以及采样轨迹的 `x/y/yaw/yaw_deg/curvature/arc_length`。

离线绘图：

```bash
cd /home/zg/pathplan/path_planner
python3 src/control_point_gennerator/scripts/plot_control_point_gennerator_result.py \
  /tmp/control_point_gennerator/latest.csv \
  --output /tmp/control_point_gennerator/latest.png
```

安装后也可以通过 `ros2 run` 调用：

```bash
ros2 run control_point_gennerator plot_control_point_gennerator_result.py \
  /tmp/control_point_gennerator/latest.csv \
  --output /tmp/control_point_gennerator/latest.png
```
