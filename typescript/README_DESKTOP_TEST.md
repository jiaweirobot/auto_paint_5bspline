# B 样条桌面测试程序

本目录中的 `web/index.html` 是一个无需 ROS 运行环境的本地桌面测试界面。它调用 `src/bspline-curve.ts` 和 `src/grid-generator.ts` 的 TypeScript 移植逻辑，参数定义与两个 ROS 2 C++ 包保持一致。

## 启动

```powershell
cd typescript
npm run build:web
python -m http.server 8000 --directory web
```

然后打开 <http://localhost:8000>。也可以直接双击 `web/index.html`，但通过本地 HTTP 服务启动更稳定。

## 手动设置起终点和航向

1. 点击地图放置起点 S；按住鼠标拖动，拖动方向就是起点航向角。
2. 再点击并拖动设置终点 E，拖动方向就是终点航向角。
3. 松开鼠标后程序自动生成路径；也可使用“直线、直角弯、S 形、掉头、斜向”等预设。
4. 高级参数可以切换 `basis_mode`、`param_mode` 和 `control_point_method`，结果区会显示控制点、路径长度、最大曲率和采样数据。

当前页面默认使用 `basis_mode=3 (quasi_uniform)`、`param_mode=1 (centripetal)`、`control_point_method=0 (direct)`，与 ROS 示例的端点约束安全配置一致。

## 注意

这是当前算法的可视化测试工具，不会修改 ROS C++ 源码，也不会替代 ROS 节点。`control_point_method=2` 保留了当前 C++ 实现的行为，可能因控制点数与节点矢量不一致而无法产生采样结果。
