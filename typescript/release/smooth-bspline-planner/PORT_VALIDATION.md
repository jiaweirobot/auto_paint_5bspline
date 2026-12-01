# 2.0 移植验证记录

日期：2026-11-23。环境：Windows/MSVC 19.51，Emscripten 3.1.74，OSQP 0.6.3（double、32位索引、QDLDL），真实 Chrome 无头测试。

## 执行结果
- TypeScript 严格编译、ESM/IIFE/Worker 发布包构建通过。
- 6组姿态：原 ZIP 的原始 C++ 编译为 native executable，与实际浏览器 WASM 对照。6组原库 success 状态一致；本次控制点最大坐标差约 4.5e−16 m。该有限测试不是全域等价证明，OSQP 计时自适应可能导致平台迭代差异。
- 原库4组生成测试场景（6控制点、7控制点、非零端点曲率、释放端点曲率）在WASM中通过。
- 独立 de Boor 与 Bézier 提取对照、三/五次基函数、曲率变化率有限差分和区间界检查通过。
- 原生接口：非法参数、工作区空交集、OSQP迭代耗尽、采样步长变化、端点曲率配置检查通过。
- 页面真实操作：鼠标起终点及航向、控制点数/走廊配置、采样行距、图表、表格、JSON控制点导入、失败后恢复。
- 独立包：ESM模块Worker、IIFE入口、示例绘图通过；取消、预取消、超时及缺失Worker通过故障注入测试。
- 所有实际算法测试使用真实编译后的C++/OSQP，没有mock求解器。仅超时/加载错误测试使用故障Worker。

## 6组对照样例
|场景|原C++ / WASM|前端严格验收|说明|
|---|---|---|---|
|1m直线|成功/成功|通过|κ=0，变化率=0|
|2m小弯|成功/成功|通过|采样最大变化率约0.03714|
|0.87m斜接|失败/失败|未找到|一轮OSQP达到4000次预算|
|1m×1m直角接|成功/成功|拒绝|变化率约5.001529，超过5|
|0.1m反向共线|成功/成功|拒绝|正则性无法通过，不能用原库零值统计当作安全|
|平移后2m小弯|成功/成功|通过|保持数值结果|

这些案例用于移植一致性和防误报验证，不能解释为成功率提升统计，也不宣称全部姿态可解。

## 复验
仓库 typescript 目录：npm run build:library、npm run build:web、node scripts/package-smooth.cjs、npm run test:port。测试需先启动 web 目录8000服务和 release/smooth-bspline-planner 的8001服务，并安装/配置 Playwright与Chrome。

详细测试：tests/osqp-port.cjs、osqp-demo.cjs、spline-math.cjs、smooth-package.cjs、smooth-worker-guards.cjs。原始数值证据 tests/osqp-port-evidence.json。旧1.2搜索测试保留为历史，不纳入2.0脚本。

## 2.1 JS 简化接口验证
真实浏览器 tests/planner-api.cjs 通过：两参数调用自动定位 Worker、起终点六个必填数值及非法类型检查、全部控制点与底层结果逐项相同、degree=5、节点向量一致、12控制点配置、失败不泄漏未验证候选、取消和超时、示例按钮操作。旧独立包接口回归通过。

## 2.2 TypeScript 简化接口
入口迁移为 src/planner.ts，声明由编译器生成。成功和失败返回均移除 knots；测试根据控制点数量和 degree 重建均匀夹持节点，与原核心逐项一致。保留原C++/OSQP WASM后端。

## 2.3 零额外静态资源集成验证
新增tests/embedded-worker.cjs：在真实Chrome中将前端TypeScript消费者直接打包，页面加载后拦截全部网络请求，再调用算法。验证全部求解成功、求解期间0网络请求、不提供workerUrl、不复制public资源、并发请求、取消/超时以及Blob URL数量创建/释放平衡。原必填字段、控制点完整性、失败隔离测试也通过。

这里0网络指算法执行期间，不是网页应用初次加载自身JS也不需要加载。浏览器环境和CSP要求详见当前FRONTEND_API.md。
