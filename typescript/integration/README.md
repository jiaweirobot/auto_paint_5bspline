# 前端 TypeScript 样条算法库 2.3.0

直接在前端 import 调用，无需额外HTTP服务，无需把dist复制到同源静态目录。算法、Worker与WASM一起随包内嵌。

```ts
import { generateSpline } from 'smooth-bspline-planner';
const result = await generateSpline(
  { x: 0, y: 0, yaw: 0 },
  { x: 2, y: 0.005, yaw: 0 }
);
if (result.success) console.log(result.controlPoints, result.degree);
```

安装本地tgz：npm install ./smooth-bspline-planner-2.3.0.tgz。也可把整个src文件夹复制到前端工程，然后import其中planner.ts。控制点和次数返回约定、参数、错误处理见 [FRONTEND_API.md](FRONTEND_API.md)。

起终点x/y/yaw都必填，单位米/弧度；返回完整控制点、次数5，不返回knots。默认曲率与弧长变化率上限均为5。真实C++/OSQP核心在浏览器Worker中运行，保持取消/超时，不请求网络。严格CSP需允许blob: Worker和WASM编译。只在浏览器端调用，不能在SSR或Node求解。

## 工程文件
- src/planner.ts：TypeScript公共接口。
- src/client.ts：Worker生命周期、超时、取消。
- src/solver-worker.ts：内部求解Worker入口。
- src/embedded-worker.ts：构建时生成的完整Worker/WASM字符串，已随包提供。
- src/osqp-generator.ts、native/core：原算法适配与C++源代码。
- dist：源码编译产物，npm自动引用，无须额外部署。

源码重新构建：npm install，然后npm run build；不修改C++时不需要Emscripten。C++重编方式见UPDATE_2_0.md。技术原理见TECHNICAL_DESIGN.md，测试见PORT_VALIDATION.md。

example.html和control-points-example.html是独立演示页，serve.py只用于单独浏览这些演示，并不是算法库使用条件。旧solveSmoothPath低层接口仍接受外置workerUrl，普通前端用generateSpline即可。
