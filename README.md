# auto_paint_5bspline

根据起点、终点的坐标和航向角生成平面 B 样条路径，并计算和约束曲率及其弧长变化率。仓库包含 C++ 算法、浏览器 TypeScript 封装、交互演示和算法验证报告。

当前前端交付版本为 **smooth-bspline-planner 2.3.0**：使用三次 Hermite 曲线初始化，由 C++ / OSQP 优化生成**五次均匀夹持 B 样条（Clamped B-Spline）**。三次指初始化曲线，最终输出的样条次数为五次。

## 快速体验

已提交构建产物，运行独立演示只需要 Python 3。在仓库根目录执行：

```bash
python typescript/release/smooth-bspline-planner/serve.py --port 8001
```

打开 <http://localhost:8001/control-points-example.html>，手动输入起终点坐标和航向角，查看曲线、控制点、曲率和曲率变化率。页面坐标单位为米，航向角输入单位为度，调用算法时转换成弧度。

`serve.py` 只提供演示页面静态文件。算法在浏览器本地执行，不调用 HTTP 算法接口；业务前端集成无需额外启动此服务。

## 前端 TypeScript 集成

在你的前端项目中安装本仓库的交付目录（替换为实际相对路径）：

```bash
npm install /path/to/auto_paint_5bspline/typescript/release/smooth-bspline-planner
```

在浏览器事件或客户端生命周期内调用：

```ts
import { generateSpline } from 'smooth-bspline-planner';

async function createPath() {
  try {
    const result = await generateSpline(
      { x: 0, y: 0, yaw: 0 },
      { x: 2, y: 0.005, yaw: 0 },
      { maxCurvature: 5, maxRate: 5, timeoutMs: 5000 },
    );

    if (!result.success) {
      console.warn(result.error);
      return;
    }

    console.log(result.controlPoints); // 完整有序控制点，含首尾点
    console.log(result.degree);        // 5
    console.log(result.curvatureBound, result.curvatureRateBound);
  } catch (error) {
    console.error('输入、取消、超时或运行环境异常：', error);
  }
}
```

- 起终点都必须提供有限数值 `x`、`y`、`yaw`；坐标单位为米，`yaw` 为弧度，从 X 正轴逆时针为正。角度转弧度：`degrees * Math.PI / 180`。
- 默认 10 个控制点、五次样条，两端零曲率，曲率与弧长曲率变化率上限均为 5。
- 可配置控制点数量、约束、求解预算等；当前公共接口不提供三次样条切换。
- Worker 和 C++/OSQP 的 WebAssembly 已内嵌。需要支持 Worker、Blob URL 和 WebAssembly 的浏览器；不要在 Node.js 或 SSR 服务端直接求解。严格 CSP 需允许对应执行能力。
- 可将交付包的整个 `src/` 目录复制进前端工程并引用 `planner.ts`，不要只复制单个文件。
- `success: false` 表示本次预算内未得到通过校验的结果，不证明数学上无解。可用 `AbortSignal` 取消计算。

完整接口和配置见 [FRONTEND_API.md](typescript/release/smooth-bspline-planner/FRONTEND_API.md)。

## 样条与曲率定义

曲线由有序控制点、次数和节点序列共同决定。控制多边形不是样条曲线，内部控制点通常不在曲线上。

当前约定固定为五次、均匀夹持节点，因此接口不返回 `knots`。给定控制点数量 N 和次数 p=5，可重建 N+p+1 个节点：两端各重复 6 次，内部节点为 j/(N−5)，j=1,…,N−6。10 个控制点对应：

```text
[0, 0, 0, 0, 0, 0, 0.2, 0.4, 0.6, 0.8, 1, 1, 1, 1, 1, 1]
```

设 C(u)=(x(u),y(u))，u 为参数、s 为弧长。记 v=C′、a=C″、j=C‴，q=v·v，c=vₓaᵧ−vᵧaₓ，则在 q>0 处：

```text
ds/du = √q
κ = c / q^(3/2)
dκ/ds = (vₓjᵧ − vᵧjₓ)/q² − 3c(v·a)/q³
```

曲率 κ 单位为 m⁻¹，弧长曲率变化率 dκ/ds 单位为 m⁻²；后者与参数导数 dκ/du 不同。图表保留正负号，约束比较绝对值。两端零曲率不代表两端曲率变化率也为零。

## 约束与验证结果

原生 C++ 求解器默认具有 2% 约束接受容差，验收阈值为 `limit * 1.02 + 0.0001`。因此原生 `success=true` 不等于严格满足配置上限。前端封装额外进行连续区间数值校验，仅返回通过校验的结果；这种数值校验不是精确算术形式化证明。

同一起点 `(0,0,0°)`、终点 `(1,1,90°)` 的原生运行结果如下。曲率上限均为 5，其他测试参数相同，仅变化率上限不同：

| 求解变化率上限 m⁻² | 长度约 m | 最大绝对曲率 m⁻¹ | 最大绝对变化率 m⁻² |
|---:|---:|---:|---:|
| 5 | 1.690262 | 1.595871 | 5.002310 |
| 4 | 1.713322 | 1.981388 | 4.014757 |

表中最大值采用 20001 点加密采样；采样峰值不是连续最大值的严格证明。上限 4 的案例在原生输出的 173 个弧长采样点上得到最大变化率 4.014491，与开发人员截图基本一致。约束改变会改变控制点及曲线，不应把不同求解结果的指标差异直接归因于曲率公式。

- [上限 5 的完整报告、控制点与公式复核](algorithm_review/cpp_case_0_0_to_1_1/REPORT.md)
- [开发人员截图对比与上限 4 的复现](algorithm_review/cpp_case_rate4/COMPARISON.md)
- [上限 5 的离线图表页面](algorithm_review/cpp_case_0_0_to_1_1/overview.html)（下载后在浏览器打开）

## 目录结构

| 目录 / 文件 | 用途 |
|---|---|
| `typescript/release/smooth-bspline-planner/` | 当前前端交付包，含源码、构建产物、API 文档及演示 |
| `typescript/native/` | 当前 C++ 核心、WASM 绑定、CMake 与原生测试驱动 |
| `typescript/src/` | 工程算法及适配代码，含历史接口 |
| `typescript/web/` | 工程演示页面 |
| `typescript/tests/` | 数学、移植和接口等测试 |
| `algorithm_review/` | 原库对比、依赖源码、复现脚本及数值结果 |
| `control_point_gennerator/` | 早期 ROS 2 三次样条网格搜索包 |
| `six_param_bspline_osqp_generator/` | 早期 ROS 2 六参数三次样条 OSQP 包 |
| `BSPLINE_FORMULA.md` | 样条基础与实现方案说明 |

早期三次样条包、旧版文档与当前五次交付包并存。前端集成以交付包的 [README](typescript/release/smooth-bspline-planner/README.md) 和 [FRONTEND_API.md](typescript/release/smooth-bspline-planner/FRONTEND_API.md) 为准。

## 构建与测试

### TypeScript 工程

需要 Node.js 和 npm。在仓库根目录执行：

```bash
cd typescript
npm ci
npm run build
npm run test:port
npm run test:planner
```

重建交付包自身的 TypeScript/浏览器产物：

```bash
cd typescript/release/smooth-bspline-planner
npm install
npm run build
```

以上命令分别从仓库根目录开始。普通前端使用已有交付产物无需编译 C++；修改底层 C++ 后还需要重新编译 WASM，步骤见 [UPDATE_2_0.md](typescript/release/smooth-bspline-planner/UPDATE_2_0.md)。

### 原生 C++ 复现

需要 CMake、C++17 编译器；Windows 可使用 Visual Studio C++ 工具。仓库已包含 CMake 默认路径所需的 Eigen 和 OSQP 源码。在根目录执行：

```bash
cmake -S typescript/native -B algorithm_review/native_build
cmake --build algorithm_review/native_build --config Release --target native_probe
```

Windows 多配置构建的运行示例：

```powershell
New-Item -ItemType Directory -Force algorithm_review/local_run | Out-Null
algorithm_review/native_build/Release/native_probe.exe 0 0 0 1 1 1.5707963267948966 10 algorithm_review/local_run/curve 4
```

参数顺序为起点 x/y/yaw、终点 x/y/yaw、控制点数、输出文件前缀、可选变化率上限（默认 5）。测试驱动曲率上限为 5；输出 JSON 摘要及 `_controls.csv`、`_arc.csv`、`_dense.csv`。Linux 单配置构建的可执行文件通常位于 `algorithm_review/native_build/native_probe`。

ROS 2 历史包的构建和运行方式见各包 README；它们需要 ROS 2 Humble 环境，不是浏览器集成的前置条件。

## 第三方依赖

项目使用 Eigen、OSQP/QDLDL 和 Emscripten 等组件。第三方许可见 [THIRD_PARTY_NOTICES.md](typescript/release/smooth-bspline-planner/THIRD_PARTY_NOTICES.md) 及依赖目录中的许可证。仓库未包含本机工具链、`node_modules` 和编译缓存。
