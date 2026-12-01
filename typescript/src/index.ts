/**
 * 公共入口：导出类型、B 样条核心与网格搜索生成器，并提供便捷函数。
 */
export * from "./types";
export * from "./vec2";
export * from "./bspline-curve";
export {splineSpans,uniformSplineKnots,verifySplineSpans,cubicSpans,uniformCubicKnots,verifyCubicSpans,verifyReferenceCorridor} from "./smooth-generator";
export type {SmoothOptions,SmoothResult,SmoothSample} from "./smooth-generator";
export * from "./osqp-generator";
export { ControlPointGennerator } from "./grid-generator";

import { defaultConfig, GeneratorConfig, GeneratorResult, Pose } from "./types";
import { ControlPointGennerator } from "./grid-generator";

/**
 * 便捷函数：给定起终点姿态，生成满足曲率约束的 B 样条路径采样点。
 * @param start 起点姿态
 * @param goal  终点姿态
 * @param config 可选配置（缺省使用 defaultConfig()）
 * @returns 生成结果；成功时 error_message 为空，sampled_points 为采样路径
 */
export function generatePath(
  start: Pose,
  goal: Pose,
  config: GeneratorConfig = defaultConfig(),
): GeneratorResult {
  return new ControlPointGennerator(config).generate(start, goal);
}

/** 把采样点转成便于绘制的 [x, y][] 数组。 */
export function toXYArray(samples: { x: number; y: number }[]): [number, number][] {
  return samples.map((s) => [s.x, s.y] as [number, number]);
}
