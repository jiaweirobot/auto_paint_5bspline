/**
 * 演示/自检脚本：运行若干起终点用例，打印生成结果，验证曲率与端点约束。
 * 编译运行：npm run demo
 */
import { generatePath, defaultConfig, GeneratorResult, Pose } from "./index";

function deg(rad: number): number {
  return (rad * 180) / Math.PI;
}

function report(name: string, start: Pose, goal: Pose, result: GeneratorResult): void {
  console.log(`\n===== ${name} =====`);
  console.log(`  start=(${start.x}, ${start.y}, ${deg(start.yaw)}°)  goal=(${goal.x}, ${goal.y}, ${deg(goal.yaw)}°)`);
  if (result.error_message) {
    console.log(`  FAILED: ${result.error_message}`);
    return;
  }
  console.log(
    `  variables [ds,dn1,de,dn2] = [${result.variables
      .map((v) => v.toFixed(4))
      .join(", ")}]`,
  );
  console.log(
    `  control_points = ${result.control_points
      .map((p) => `(${p.x.toFixed(2)},${p.y.toFixed(2)})`)
      .join(" ")}`,
  );
  console.log(
    `  sampled=${result.sampled_points.length}  max_curvature=${result.maximum_abs_curvature.toFixed(4)}` +
      `  path_length=${result.best_path_length.toFixed(3)}  cost=${result.best_cost.toFixed(4)}`,
  );
  console.log(
    `  evaluated=${result.evaluated_candidate_count}  feasible=${result.feasible_candidate_count}` +
      `  curvature_ok=${result.curvature_constraint_satisfied}`,
  );
  const first = result.sampled_points[0];
  const last = result.sampled_points[result.sampled_points.length - 1];
  console.log(
    `  endpoints: first=(${first.x.toFixed(3)},${first.y.toFixed(3)},${deg(first.yaw).toFixed(1)}°)` +
      `  last=(${last.x.toFixed(3)},${last.y.toFixed(3)},${deg(last.yaw).toFixed(1)}°)`,
  );
}

function main(): void {
  const config = defaultConfig();

  // 1) 直线：起点 (0,0,0°) → 终点 (10,0,0°)
  report(
    "straight",
    { x: 0, y: 0, yaw: 0 },
    { x: 10, y: 0, yaw: 0 },
    generatePath({ x: 0, y: 0, yaw: 0 }, { x: 10, y: 0, yaw: 0 }, config),
  );

  // 2) 直角弯：起点 (0,0,0°) → 终点 (10,10,90°)
  report(
    "right-turn",
    { x: 0, y: 0, yaw: 0 },
    { x: 10, y: 10, yaw: Math.PI / 2 },
    generatePath({ x: 0, y: 0, yaw: 0 }, { x: 10, y: 10, yaw: Math.PI / 2 }, config),
  );

  // 3) U 型掉头：起点 (0,0,0°) → 终点 (5,0,180°)
  report(
    "u-turn",
    { x: 0, y: 0, yaw: 0 },
    { x: 5, y: 0, yaw: Math.PI },
    generatePath({ x: 0, y: 0, yaw: 0 }, { x: 5, y: 0, yaw: Math.PI }, config),
  );

  // 4) 起点终点过近（应报错）
  report(
    "too-close",
    { x: 0, y: 0, yaw: 0 },
    { x: 0.0001, y: 0, yaw: 0 },
    generatePath({ x: 0, y: 0, yaw: 0 }, { x: 0.0001, y: 0, yaw: 0 }, config),
  );
}

main();
