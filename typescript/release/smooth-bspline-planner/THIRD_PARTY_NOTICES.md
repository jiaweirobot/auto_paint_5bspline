# 第三方组件与来源

- 原始算法：用户提供 hermite_quintic_bspline_osqp_generator.zip；SHA256 b667ffb32993694481131a4c19ef39969fdee7d6262944fe637251f6f4625f0a。上游自身授权以提供方为准，本交付不替上游授予许可。
- OSQP 0.6.3：https://github.com/osqp/osqp，Apache-2.0。
- QDLDL commit 7d16b70a10a152682204d745d814b6eb63dc5cd2：https://github.com/osqp/qdldl，Apache-2.0。
- Eigen 3.3.7：https://github.com/eigenteam/eigen-git-mirror，MPL-2.0；仅使用 Eigen Core 模板。
- Emscripten 3.1.74：https://github.com/emscripten-core/emscripten，MIT / University of Illinois/NCSA；生成物含运行时。
- OSQP 内置 AMD/SuiteSparse 代码保留其源文件版权和 BSD 声明。

许可证全文随 native/licenses 交付。原始 ZIP 未修改；native/core 的调整记录在 UPDATE_2_0.md，构建版本与测试结果在 PORT_VALIDATION.md。
