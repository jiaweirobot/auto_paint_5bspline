# TypeScript 算法库调用说明（2.3.0）

这是运行在前端浏览器里的本地算法库，不是 HTTP 算法服务。前端直接 import 后调用即可；无需额外启动服务、复制 dist 到同源静态目录、配置 public 资源或填写 workerUrl。Worker 和 WASM 已内嵌并随前端构建打包。

## 方式一：安装后导入（推荐）
```sh
npm install ./smooth-bspline-planner-2.3.0.tgz
```
```ts
import { generateSpline, type SplinePose } from 'smooth-bspline-planner';

const start: SplinePose = { x: 0, y: 0, yaw: 0 };
const goal: SplinePose = { x: 2, y: 0.005, yaw: 0 };

try {
  const result = await generateSpline(start, goal);
  if (result.success) {
    console.log(result.controlPoints); // 完整控制点，包含起终点
    console.log(result.degree);        // 固定为5
  } else {
    console.log(result.error);
  }
} catch (error) {
  console.error(error);
}
```

## 方式二：直接引用 TypeScript 源码
把交付包整个 src 文件夹放入前端工程，例如 src/lib/spline，再正常 import：
```ts
import { generateSpline } from './lib/spline/planner';
const result = await generateSpline(
  { x: 0, y: 0, yaw: 0 },
  { x: 2, y: 0.005, yaw: 0 }
);
```
不要只复制 planner.ts，它引用 client.ts、embedded-worker.ts 及类型文件。embedded-worker.ts 是已生成并随包附带的内嵌求解器字符串，不需要消费者配置 raw-loader、Worker loader 或 WASM 路径。常规 TypeScript 前端打包即可。

## 输入与返回
函数：generateSpline(start, goal, options?) → Promise<SplineSuccess | SplineFailure>。

start 和 goal 均必须提供数值型 x、y、yaw；坐标单位米，yaw 单位弧度，从 X 正轴逆时针为正。0合法，缺字段/null/字符串/NaN/Infinity均会报TypeError，不默认补航向。角度转弧度：yaw=角度×Math.PI/180。可选 forward=false 将行驶切向反向，默认 true。

成功：{success:true,status:'verified',degree:5,controlPoints:[{x,y},…],curvatureBound,curvatureRateBound}。全部控制点按曲线顺序返回，不抽样、不省略首尾。不返回 knots。
失败：{success:false,status:'not_found',degree:5,controlPoints:[],error:'原因'}。不返回未通过校验的候选。失败不证明数学上无解。参数错误抛TypeError，取消抛AbortError，超时抛TimeoutError，Worker环境异常抛Error；调用方使用try/catch。

默认：五次均匀夹持样条、10控制点、|κ|<5 m⁻¹、|dκ/ds|<5 m⁻²、两端零曲率、走廊半宽0.5m、10轮SCP、每轮4000次OSQP迭代、5秒超时。原库结果经过额外连续区间数值校验；不是精确算术形式化证明，走廊采样不替代连续碰撞检测。

## 可选参数与取消
```ts
const controller = new AbortController();
const pending = generateSpline(start, goal, {
  controlPointCount: 12, maxCurvature: 5, maxRate: 5,
  timeoutMs: 5000, signal: controller.signal
});
// 组件卸载或新请求替代时：controller.abort();
const result = await pending;
```
其他参数：iterations（SCP轮数）、sampleStep、hermiteTangentScale、hermiteCorridorMargin、nativeConfig。nativeConfig可配置原库全部参数；显式值优先。不支持三次 degree 选项。

## 节点约定
固定五次、均匀夹持、内部简单节点，所以仅凭控制点数量N与次数p=5即可重建节点，无需返回knots。总长N+6；两端各重复6次；内部节点j/(N−5)，j=1…N−6。
```ts
function makeKnots(n: number, p = 5): number[] {
  if (p !== 5 || !Number.isInteger(n) || n < 6) throw new RangeError('Invalid spline');
  return Array.from({length:n+p+1}, (_, i) =>
    i <= p ? 0 : i >= n ? 1 : (i-p)/(n-p));
}
```
控制点折线不是曲线。如未来改为非均匀节点，必须重新扩展接口。

## 运行环境与实现边界
算法在浏览器Worker中本地执行，不访问后端、不上传起终点、不下载额外算法文件。前端应用按自身已有方式启动/构建/部署即可，库不额外要求HTTP算法服务。需要浏览器支持WebAssembly、Worker、Blob URL；不能在SSR服务端或Node中直接执行，应在客户端生命周期/事件中调用。

若应用设置了严格CSP，必须允许blob: Worker及WASM编译；这是浏览器执行权限，不是HTTP接口要求。workerUrl仅保留给有特殊CSP需求且主动选择外置Worker的高级用户，默认不需要。

TypeScript调用层与类型在src/planner.ts；原C++/OSQP算法以WASM保留，打包在embedded-worker.ts中。这不是把原求解器改写成纯TypeScript数学实现。普通集成无须编译C++或安装OSQP。修改底层后执行npm run build重新生成内嵌Worker；dist的JS和声明文件由源码生成。
