# 前端集成：路径优化/样条生成库

新增变化率约束三次样条 API `generateSmoothPath()`，默认要求最大 `|dκ/ds|<2.0 m⁻²`。手动绘制演示、参数、独立验证和完整调用示例见 [SMOOTH_DEMO.md](SMOOTH_DEMO.md)。原 `generatePath()` 保留原网格搜索行为。

`src/index.ts` 是纯 TypeScript 核心入口，不依赖 DOM、SVG、ROS 或前端框架。它提供控制点网格搜索、B-spline 构造和路径采样。页面中的交互、绘图和表格属于 `web/` 演示层，不必复制到业务前端。

## 产物构建

需要 Node.js 和 npm。在 `typescript/` 目录执行：

```bash
npm install
npm run build:library
```

产物位于 `dist/`：

- `control-point-gen.esm.js`：浏览器 ES module bundle。
- `control-point-gen.iife.js`：传统 `<script>` bundle，挂载全局对象 `ControlPointGen`。
- `index.js` 及 `*.d.ts`：CommonJS 与 TypeScript 声明文件，适用于 TS/Node 打包链。

仓库当前 `package.json` 是内部工程配置（`private: true`），这些构建文件是可直接集成的交付产物；如需发布到 npm，需要由项目维护者决定包名、版本和发布权限。

## API

```ts
generatePath(start: Pose, goal: Pose, config?: GeneratorConfig): GeneratorResult
defaultConfig(): GeneratorConfig
toXYArray(samples): [number, number][]
```

`Pose` 中 `x/y` 单位为米，`yaw` 单位为弧度；角度正方向遵循平面坐标系的逆时针约定。`forward` 可省略，缺省为前进；设为 `false` 时按倒车语义反转姿态方向。

重要配置：

- `max_curvature`：曲率上限，单位 `1/m`。
- `sample_step`：近似弧长采样间距，单位 `m`。
- `grid`、`bounds`：控制点参数搜索范围和密度；候选规模约为 `ds_count × de_count × dn_count²`。
- `cubic_bspline_basis_mode`：0 开放、1 均匀夹持、2 非均匀夹持、3 准均匀；保持端点位置约束建议使用 1/2/3。
- `cubic_bspline_param_mode`：0 均匀、1 向心、2 弦长参数化。
- `cubic_bspline_control_point_method`：0 直接、1 插值、2 逼近；端点航向硬约束要求 0。

建议以 `defaultConfig()` 为起点，并创建副本修改，避免改动共享的默认对象：

```ts
const config = {
  ...defaultConfig(),
  bounds: { ...defaultConfig().bounds, ds_max: 3, de_max: 3 },
  grid: { ...defaultConfig().grid, ds_count: 11, de_count: 11, dn_count: 11 },
  max_curvature: 0.5,
  sample_step: 0.01,
};
const result = generatePath(
  { x: 0, y: 0, yaw: 0 },
  { x: 5, y: 3, yaw: Math.PI / 2 },
  config,
);
if (result.error_message) {
  console.warn(result.error_message);
} else {
  const points = result.sampled_points; // x/y/yaw/curvature/arc_length/u
  drawPolyline(points.map(({ x, y }) => ({ x, y })));
}
```

`drawPolyline` 是宿主前端自己的绘图函数。Canvas、SVG、WebGL 或地图库均可消费同一组采样点。

## 浏览器 ES module

将 `dist/control-point-gen.esm.js` 放入应用可访问目录：

```ts
import { defaultConfig, generatePath } from "./vendor/control-point-gen.esm.js";
```

也可以把 TypeScript `src/index.ts` 作为本地模块直接纳入 Vite、Webpack、Rollup 等构建系统。

## 浏览器 `<script>`

```html
<script src="./vendor/control-point-gen.iife.js"></script>
<script>
  const cfg = ControlPointGen.defaultConfig();
  const result = ControlPointGen.generatePath(
    { x: 0, y: 0, yaw: 0 },
    { x: 5, y: 3, yaw: Math.PI / 2 },
    cfg,
  );
</script>
```

## 返回结果

成功时检查 `error_message === ""`。主要字段：

- `sampled_points`：路径采样点，含 `x/y/yaw/curvature/arc_length/u`。
- `control_points`、`knot_vector`：最终曲线定义，可用于诊断或复现。
- `variables`：搜索得到的控制点几何参数。
- `best_path_length`、`maximum_abs_curvature`、`best_cost`：路径指标。
- `evaluated_candidate_count`、`feasible_candidate_count`：搜索统计。
- `curvature_constraint_satisfied`：按离散曲率检查得到的状态。

失败时 `error_message` 提供原因，`sampled_points` 通常为空。生成器是同步 CPU 计算；高密度网格可能阻塞 UI。建议将密集计算放入 Web Worker，或降低网格密度/启用候选上限。不要在鼠标每帧拖动时使用最高密度配置。

## 当前算法边界

此库复用当前 TypeScript 移植算法的行为，不代表额外验证或修正 C++ 版本。曲率峰值通过离散参数采样估计；采样弧长是折线近似。`control_point_method=2` 当前有已知的控制点数与节点矢量尺寸问题，集成时不要依赖该模式。需要严格满足安全约束时，宿主应用应对输出再做独立校验。
