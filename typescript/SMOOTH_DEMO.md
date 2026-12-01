> 1.2.0 默认五次、曲率和变化率均严格小于 5.0，Hermite 局部优先。详见 integration/UPDATE_1_2.md。以下旧版本参数为历史记录。

# 三次/五次样条曲率变化率优化演示

入口：`web/index.html`。默认模式是“变化率约束优化”，原网格搜索与 JSON 直接控制点功能仍可使用。

## 1.1.0 配置更新

默认五次、最大绝对曲率严格小于 5.0 m⁻¹、最大绝对变化率严格小于 2.0 m⁻²；界面可切换三次/五次，两种阈值均可配置。返回结果 degree 为实际次数。原网格搜索和 JSON 直接控制点功能仍为原三次实现，次数选择器仅作用于变化率优化模式。

## 使用

在地图按住鼠标并拖动，分别设置起点位置/航向、终点位置/航向。拖动端点圆点移动位置，拖动箭头尖端改变航向；中键平移，滚轮缩放。也可展开“精确输入”设置坐标与角度，再点击“应用并优化”。短路径建议关闭网格捕捉。

- 最大 `|dκ/ds|` 默认严格低于 **2.0 m⁻²**，只有上限，允许零及正负变化率；验证使用小幅数值裕度。
- **不限制路径长度**。已移除长度输入、长度拒绝条件、长度超限罚项及参数空间的固定上界。长度仅作为结果指标，不参与优化目标；路径可根据姿态和曲率约束延长。有限搜索预算仍不保证任意姿态都找到解。
- 初始控制点数可选 6/8/10/12；默认 8。直接搜索失败后自动从至少 10 点开始，尝试 12、16 点（不减少用户设置的点数）。结果中的 control_points.length 是实际点数。
- 输出步长只影响输出采样密度，不改变优化目标与区间验证；最大变化率的采样估计与验证上界分开显示。
- “1 m 直线”和“2 m 小弯”是可直接尝试的预设。

页面显示等比例地图、曲率曲线、分节点区间的解析变化率图、采样表、变化率数值区间上界。变化率图在节点处不连接两侧值：允许变化率跳变，但曲率保持连续。失败会清空旧轨迹，不绘制未经验证的候选。

## 实现

`src/smooth-generator.ts` 导出 `generateSmoothPath(start, goal, options)`。可配置三次或五次、均匀夹持、内部单节点、直接控制点。两端各三个控制点沿给定航向共线，且控制柄长度为正，使两端位置/航向精确匹配并具有零曲率，可接直线。内部简单节点：三次为 C²，五次为 C⁴；五次正则曲线的内部节点变化率连续。

为改善数值条件，在弦长归一化的局部坐标系内优化。每个 B-spline 节点区间通过节点插入转换为同次数 Bézier 多项式；使用确定性多起点 Nelder–Mead 搜索端点柄长与内部控制点。目标包含超限罚项、变化率能量与变化率峰值，不含长度项。按初值顺序，每 25 次局部迭代独立验证当前最好候选，第一个通过且可输出的候选即返回，不再比较长度。搜索没有全局最优/全局可行性保证。

首先尝试三个近弦线初值，每个使用 iterations 次迭代。失败后使用两种绕行方向、四档空间尺度的环形控制点初值，每个使用 3000 次迭代，并逐级增加控制点。尺度参考 1/κ_max 和 1/√rate_max；这只是初值选择依据，不是可行性证明或路径长度上限。最坏情况尝试 27 个初值，可能需要更长等待。

expandSearch 默认开启；设为 false 只执行直接搜索，适合拖动预览。网页松开鼠标后执行完整搜索，绕行成功后自动缩放地图。search_stage 标识 direct/detour，search_attempts 表示已尝试初值数，initial_control_point_count 记录初始点数。当前方案允许绕行及自交，不检查障碍物或空间边界。

令 v=C′(t)、a=C″(t)、j=C‴(t)、q=v·v，则：

```text
κ = (v×a) / q^(3/2)
dκ/ds = [(v×j)q − 3(v×a)(v·a)] / q³
```

公式对每段局部参数 t 成立，最终变化率针对物理弧长 s。不是用相邻表格行做有限差分。

搜索后独立验证每个闭节点区间及其左右极限：用 Bézier 导数控制多边形的凸包建立速度、加速度区间界；用区间运算给出曲率和变化率保守上界，必要时二分；速度平方下界必须为正。全部区间通过才返回 `verified`。弧长上下界仅用于报告结果，不作为拒绝条件。

实现使用 IEEE-754 双精度和保守误差填充，是数值区间验证，不是精确算术的形式化证明。不通过或在深度/工作预算内无法确认，均拒绝候选，不把密集采样通过等同于验证通过。

## 前端调用

```ts
import { generateSmoothPath } from './src/index';
const result = generateSmoothPath(
  { x: 0, y: 0, yaw: 0 },
  { x: 2, y: 0.005, yaw: 0 },
  { degree: 5, maxRate: 2.0, maxCurvature: 5.0,
    sampleStep: 0.01, controlPointCount: 8, iterations: 650 }
);
if (result.status === 'verified') {
  // result.sampled_points: x/y/yaw/curvature/curvature_rate/arc_length/u
  // result.rate_segments: 每段独立数组，含接点左右单侧值
  // result.rate_bound: 验证用变化率上界
  // result.maximum_abs_rate: 密集采样估计，不能代替 rate_bound
  // result.length_upper_bound: 弧长上界
} else {
  console.warn(result.status, result.error_message);
}
```

当前 `status` 返回 `verified`、`invalid` 或 `not_found`；类型保留 `infeasible` 供兼容，但不再因长度返回该状态。搜索/验证未成功为 `not_found`，不表示数学上无解。`maxLength` 已从 API 移除，前端调用应删除此配置。缺省按车辆前进处理；API 支持 `forward=false` 反转运动切向，UI 使用前进模式。

网页通过 `web/smooth-worker.js` 在 Worker 中运行并取消过期任务，避免拖动期间阻塞；后台搜索超过 5 秒自动终止，支持“停止搜索”。file:// 或 Worker 不可用时显示错误，不退回主线程阻塞界面。此时间预算仅属于网页，直接调用同步库 API 仍使用迭代预算。超过 50001 个输出点时明确报错并建议增加步长，不静默降低输出精度。推荐本地 HTTP 启动：

```powershell
cd typescript
npm run build:web
python -m http.server 8000 --bind 127.0.0.1 --directory web
```

库交付构建：`npm run build:library`。数值测试：`node tests/smooth-generator.cjs`；页面真实鼠标测试：`node tests/smooth-demo.cjs`，需要 Playwright，可通过 `PLAYWRIGHT_MODULE`、`BROWSER_EXE`、`DEMO_URL` 指定本机环境。测试使用真实本地求解器，无 mock。

这是新增 TypeScript 演示优化器，尚未移植到 ROS/C++；不包含障碍物检测。
