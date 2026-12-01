# 2.0：原 C++ 算法完整移植

更新日期：2026-11-23。此次使用提供的 `hermite_quintic_bspline_osqp_generator.zip` 内两个 C++ 核心源文件，通过 Emscripten 编译成 WebAssembly，并静态链接 OSQP 0.6.3、QDLDL。不是把 Nelder–Mead 改名为 OSQP，也不是六参数优化。原 ZIP 保持不变。

## 实际求解流程
1. 根据起终点航向构造三次 Hermite 参考曲线。按等参数采样产生 N 个初始控制点。
2. 建立五次均匀夹持 B 样条，未知量为全部控制点的世界坐标，共 2N 个。
3. 构造二次目标和端点位置、航向、柄长、零曲率、走廊及可选工作区的线性约束。
4. 先解仅含基础线性约束的 QP。
5. 在当前解上计算曲率及弧长曲率变化率的解析梯度，构造线性化约束，用当前坐标热启动新的 OSQP 工作区。
6. 按原库采样标准检查，最多执行配置的 SCP 轮数。任何一轮 QP 失败则返回失败。
7. 原库成功后，前端适配层再次进行独立连续区间数值校验。仅该校验通过才返回 `status: verified`。

## 与 1.2 的接口差异
- `generateSmoothPath` 现在返回 Promise，必须 `await`。仍建议用 `solveSmoothPath` Worker 客户端。
- 固定五次；三次模式和 `hermiteSeed:false` 会返回 invalid。没有自动绕行、多起点或自动增加控制点。历史网格演示仍独立保留。
- `iterations` 现在表示 SCP 最大轮数，默认 10，不再表示 Nelder–Mead 迭代次数。
- 默认控制点 10，曲率上限 5 m⁻¹、变化率上限 5 m⁻²、走廊半宽 0.5 m。用户可通过 nativeConfig 配置原库全部参数。
- `nativeConfig` 中同名设置优先于旧扁平参数；最终值返回在 `effective_config`。
- `native_result` 保留原始结果，`native_result.qp_trace` 包含每轮 OSQP 状态、迭代数、目标值及残差。`solver_iterations` 按原库语义只表示最后一次 QP。

## 刻意保留与安全差异
- 原库原样保留：QP 目标、解析梯度、暖启动、SCP 迭代顺序、采样及其容差判断。原算法仅保证有限次局部求解，失败不证明无解。
- 修正空区间处理：走廊与工作区交集为空时返回错误；不交换上下界伪造可行区间。
- 输出保护：最多 50001 个点；超过预算不输出路线。此为内存预算，不是几何长度约束。
- 适配层检查有限数值、正上限、整数预算、权重、配置类型及端点输入。
- 原核心在速度平方极小时返回零曲率的行为未更改，但独立校验拒绝不能确认正则性的曲线，不能借零速规避上限。
- 原核心允许 2% 采样容差及 1e-4 绝对余量，因此 native_result.success 不等价于严格低于 5。应用只能把 status=verified 当作可用。
- 连续校验是带保守浮点裕量的数值区间估计，不是精确算术形式化证明。走廊/工作区仍按原库采样约束，不作为连续障碍物安全保证。

## 复现编译
源文件在 native/core，桥接在 native/bindings.cpp。依赖：Eigen 3.3.7、OSQP v0.6.3、QDLDL commit 7d16b70a10a152682204d745d814b6eb63dc5cd2、Emscripten 3.1.74、CMake、Ninja。
激活 emsdk 环境后执行 native/build-wasm.ps1，传入 Emsdk、OsqpSource、EigenSource。再执行 npm run build。发布物已包含内嵌 WASM 的 JS 文件，前端集成不需要 C++ 编译器，也不依赖在线 CDN。
