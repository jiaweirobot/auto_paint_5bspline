/**
 * 网格搜索生成器（4 控制点版本）。
 * 控制点 P0=S、P3=E 固定，P1 = S + ds·Ts + dn1·Ns，P2 = E − de·Te + dn2·Ne，
 * 网格枚举 [ds, dn1, de, dn2]，依次经过弦向推进、端点航向、曲率过滤，
 * 最后按归一化长度+平滑度代价排序。
 */
import {
  BsplineBasisMode,
  BsplineControlPointMethod,
  BsplineParamMode,
  BsplineCurvePoint,
  BsplineSample,
  defaultConfig,
  GeneratorConfig,
  GeneratorResult,
  Pose,
  Vec2,
} from "./types";
import { add, clamp, degToRad, dot, headingVector, norm, normal, normalized, scale, squaredNorm, sub, yawVector } from "./vec2";
import {
  BsplineCurve,
  bsplineBasisModeFromInt,
  bsplineControlPointMethodFromInt,
  bsplineParamModeFromInt,
} from "./bspline-curve";

const kVariableCount = 4;
const kCubicDegree = 3;

const kDs = 0;
const kDn1 = 1;
const kDe = 2;
const kDn2 = 3;
interface GeometryFrame {
  start: Vec2;
  goal: Vec2;
  chordTangent: Vec2;
  startHeading: Vec2;
  goalHeading: Vec2;
  length: number;
}

interface CandidateEvaluation {
  valid: boolean;
  cost: number;
  maximumAbsCurvature: number;
  pathLengthValue: number;
  smoothnessCostValue: number;
  normalizedPathLength: number;
  normalizedSmoothnessCost: number;
  controlPoints: Vec2[];
  knotVector: number[];
  sampledPoints: BsplineSample[];
}

interface EvaluatedCandidate {
  variables: number[];
  evaluation: CandidateEvaluation;
}

// ---- 几何辅助 ----

function buildFrame(start: Pose, goal: Pose): { frame: GeometryFrame; error: string } {
  const frame: GeometryFrame = {
    start: { x: start.x, y: start.y },
    goal: { x: goal.x, y: goal.y },
    chordTangent: { x: 1, y: 0 },
    startHeading: headingVector(start.yaw, start.forward !== false),
    goalHeading: headingVector(goal.yaw, goal.forward !== false),
    length: 0,
  };
  frame.length = norm(sub(frame.goal, frame.start));
  if (frame.length <= 1e-6) {
    return { frame, error: "start and goal are too close" };
  }
  frame.chordTangent = normalized(sub(frame.goal, frame.start));
  return { frame, error: "" };
}

function makeControlPointsFromVariables(frame: GeometryFrame, variables: number[]): Vec2[] {
  const startNormal = normal(frame.startHeading);
  const goalNormal = normal(frame.goalHeading);
  return [
    frame.start,
    add(
      frame.start,
      add(scale(frame.startHeading, variables[kDs]), scale(startNormal, variables[kDn1])),
    ),
    add(
      frame.goal,
      add(scale(frame.goalHeading, -variables[kDe]), scale(goalNormal, variables[kDn2])),
    ),
    frame.goal,
  ];
}

/** 网格中心：沿两端航向取 frame 长度的比例，法向取 0（即完全沿航向的初值）。 */
function referenceVariables(frame: GeometryFrame, config: GeneratorConfig): number[] {
  const ratio = config.reference.tangent_length_ratio;
  const reference = new Array(kVariableCount).fill(0);
  reference[kDs] = clamp(frame.length * ratio, config.bounds.ds_min, config.bounds.ds_max);
  reference[kDe] = clamp(frame.length * ratio, config.bounds.de_min, config.bounds.de_max);
  return reference;
}

// ---- 网格取值 ----

function appendUniqueValue(
  value: number,
  lower: number,
  upper: number,
  values: number[],
): void {
  if (value < lower - 1e-9 || value > upper + 1e-9) {
    return;
  }
  const clamped = clamp(value, lower, upper);
  for (const existing of values) {
    if (Math.abs(existing - clamped) <= 1e-9) {
      return;
    }
  }
  values.push(clamped);
}

function makeGridValues(
  lower: number,
  upper: number,
  step: number,
  count: number,
  useCount: boolean,
  includeReferenceValue: boolean,
  reference: number,
): number[] {
  if (upper < lower) {
    return [];
  }

  const values: number[] = [];
  if (useCount) {
    if (count <= 1) {
      appendUniqueValue(reference, lower, upper, values);
    } else {
      const interval = (upper - lower) / (count - 1);
      for (let index = 0; index < count; ++index) {
        appendUniqueValue(lower + interval * index, lower, upper, values);
      }
    }
  } else {
    const effectiveStep = step > 1e-9 ? step : Math.max(upper - lower, 1.0);
    for (let value = lower; value <= upper + 1e-9; value += effectiveStep) {
      appendUniqueValue(value, lower, upper, values);
    }
    appendUniqueValue(upper, lower, upper, values);
  }

  if (includeReferenceValue) {
    appendUniqueValue(reference, lower, upper, values);
  }
  values.sort((a, b) => a - b);
  return values;
}

// ---- B 样条曲线与采样封装 ----

function makeConfiguredBsplineCurve(config: GeneratorConfig): BsplineCurve {
  return new BsplineCurve(
    config.sample_step,
    kCubicDegree,
    bsplineParamModeFromInt(config.cubic_bspline_param_mode),
    bsplineBasisModeFromInt(config.cubic_bspline_basis_mode),
    bsplineControlPointMethodFromInt(config.cubic_bspline_control_point_method),
  );
}

function makeCurveControlPoints(config: GeneratorConfig, referencePoints: Vec2[]): Vec2[] {
  if (!config.cubic_bspline_enabled || config.cubic_bspline_control_point_method === 0) {
    return referencePoints;
  }
  const curve = makeConfiguredBsplineCurve(config);
  const controlPoints = curve.makeControlPoints(referencePoints);
  return controlPoints.length === 0 ? referencePoints : controlPoints;
}

function toGeneratorSample(point: BsplineCurvePoint): BsplineSample {
  return {
    u: point.u,
    x: point.x,
    y: point.y,
    yaw: point.yaw,
    curvature: point.curvature,
    arc_length: point.arc_length,
  };
}

function toGeneratorSamples(points: BsplineCurvePoint[]): BsplineSample[] {
  return points.map(toGeneratorSample);
}

// ---- 约束检查 ----

function headingMatches(edge: Vec2, expectedHeading: Vec2, toleranceRad: number, minLength: number): boolean {
  const length = norm(edge);
  if (length < minLength) {
    return false;
  }
  return dot({ x: edge.x / length, y: edge.y / length }, expectedHeading) >= Math.cos(toleranceRad);
}

function hasEndpointControlHeading(
  controlPoints: Vec2[],
  frame: GeometryFrame,
  toleranceRad: number,
  minLength: number,
): boolean {
  if (controlPoints.length < 2) {
    return false;
  }
  return (
    headingMatches(sub(controlPoints[1], controlPoints[0]), frame.startHeading, toleranceRad, minLength) &&
    headingMatches(
      sub(controlPoints[controlPoints.length - 1], controlPoints[controlPoints.length - 2]),
      frame.goalHeading,
      toleranceRad,
      minLength,
    )
  );
}

function hasSampledEndpointHeading(
  samples: BsplineSample[],
  frame: GeometryFrame,
  toleranceRad: number,
): boolean {
  if (samples.length < 2) {
    return false;
  }
  return (
    dot(yawVector(samples[0].yaw), frame.startHeading) >= Math.cos(toleranceRad) &&
    dot(yawVector(samples[samples.length - 1].yaw), frame.goalHeading) >= Math.cos(toleranceRad)
  );
}

function hasChordProgression(
  controlPoints: Vec2[],
  frame: GeometryFrame,
  minProgress: number,
): boolean {
  const tolerance = 1e-9;
  let previous = 0.0;
  for (let index = 0; index < controlPoints.length; ++index) {
    const projection = dot(sub(controlPoints[index], frame.start), frame.chordTangent);
    if (projection < -tolerance || projection > frame.length + tolerance) {
      return false;
    }
    if (index > 0 && projection < previous + minProgress - tolerance) {
      return false;
    }
    previous = projection;
  }
  return true;
}

function smoothnessCost(controlPoints: Vec2[], config: GeneratorConfig): number {
  let cost = 0.0;
  const w = config.weights;
  for (let index = 0; index + 1 < controlPoints.length; ++index) {
    cost += w.first_difference * squaredNorm(sub(controlPoints[index + 1], controlPoints[index]));
  }
  for (let index = 1; index + 1 < controlPoints.length; ++index) {
    const second = sub(
      add(controlPoints[index - 1], controlPoints[index + 1]),
      scale(controlPoints[index], 2.0),
    );
    cost += w.second_difference * squaredNorm(second);
  }
  for (let index = 0; index + 3 < controlPoints.length; ++index) {
    const third = add(
      add(
        add(scale(controlPoints[index], -1.0), scale(controlPoints[index + 1], 3.0)),
        scale(controlPoints[index + 2], -3.0),
      ),
      controlPoints[index + 3],
    );
    cost += w.third_difference * squaredNorm(third);
  }
  return cost;
}

function pathLength(samples: BsplineSample[]): number {
  if (samples.length === 0) {
    return 0.0;
  }
  return samples[samples.length - 1].arc_length;
}

function normalizedCostValue(value: number, minimum: number, maximum: number): number {
  const range = maximum - minimum;
  if (range <= 1e-12) {
    return 0.0;
  }
  return (value - minimum) / range;
}

function evaluateCandidate(
  config: GeneratorConfig,
  frame: GeometryFrame,
  variables: number[],
): CandidateEvaluation {
  const evaluation: CandidateEvaluation = {
    valid: false,
    cost: Infinity,
    maximumAbsCurvature: 0.0,
    pathLengthValue: 0.0,
    smoothnessCostValue: 0.0,
    normalizedPathLength: 0.0,
    normalizedSmoothnessCost: 0.0,
    controlPoints: [],
    knotVector: [],
    sampledPoints: [],
  };

  const referencePoints = makeControlPointsFromVariables(frame, variables);
  if (config.enforce_chord_progression && !hasChordProgression(referencePoints, frame, config.chord_progress_margin)) {
    return evaluation;
  }

  evaluation.controlPoints = makeCurveControlPoints(config, referencePoints);
  if (
    config.enforce_endpoint_heading &&
    !hasEndpointControlHeading(
      evaluation.controlPoints,
      frame,
      degToRad(config.endpoint_heading_tolerance_deg),
      config.endpoint_tangent_min_length,
    )
  ) {
    return evaluation;
  }

  const curve = config.cubic_bspline_enabled
    ? makeConfiguredBsplineCurve(config)
    : new BsplineCurve(
        config.sample_step,
        kCubicDegree,
        BsplineParamMode.Centripetal,
        BsplineBasisMode.UniformClamped,
        BsplineControlPointMethod.Direct,
      );
  const knotReferencePoints =
    config.cubic_bspline_enabled && config.cubic_bspline_control_point_method !== 0
      ? referencePoints
      : evaluation.controlPoints;
  evaluation.knotVector = curve.makeKnotVector(knotReferencePoints);
  if (evaluation.knotVector.length === 0) {
    return evaluation;
  }

  // 先做曲率过滤（41 个采样点），超限的候选直接淘汰，省掉昂贵的弧长采样。
  evaluation.maximumAbsCurvature = curve.maximumAbsCurvature(
    evaluation.controlPoints,
    evaluation.knotVector,
    config.curvature_sample_count,
  );
  if (config.max_curvature > 0.0 && evaluation.maximumAbsCurvature > config.max_curvature + 1e-9) {
    return evaluation;
  }

  evaluation.sampledPoints = toGeneratorSamples(
    curve.sampleByArcLength(evaluation.controlPoints, evaluation.knotVector),
  );
  if (evaluation.sampledPoints.length < 2) {
    return evaluation;
  }

  if (
    config.enforce_sampled_endpoint_heading &&
    !hasSampledEndpointHeading(
      evaluation.sampledPoints,
      frame,
      degToRad(config.sampled_endpoint_heading_tolerance_deg),
    )
  ) {
    return evaluation;
  }

  evaluation.pathLengthValue = pathLength(evaluation.sampledPoints);
  evaluation.smoothnessCostValue = smoothnessCost(evaluation.controlPoints, config);
  evaluation.valid = true;
  return evaluation;
}

// ---- 生成器 ----

export class ControlPointGennerator {
  private configValue: GeneratorConfig;

  constructor(config: GeneratorConfig = defaultConfig()) {
    this.configValue = config;
  }

  setConfig(config: GeneratorConfig): void {
    this.configValue = config;
  }

  config(): GeneratorConfig {
    return this.configValue;
  }

  generate(start: Pose, goal: Pose): GeneratorResult {
    const config = this.configValue;
    const result: GeneratorResult = emptyResult();

    const built = buildFrame(start, goal);
    const frame = built.frame;
    if (built.error) {
      result.error_message = built.error;
      return result;
    }

    if (config.enforce_direct_control_points_for_heading && config.cubic_bspline_control_point_method !== 0) {
      result.error_message =
        "endpoint heading hard constraint requires cubic_bspline_progressive.control_point_method=0";
      return result;
    }

    // 诊断：起点航向与弦向夹角 ≥ 90° 时，P1 无法沿弦向前进，直接给出原因。
    if (dot(frame.startHeading, frame.chordTangent) <= 0) {
      result.error_message = "起点航向背向目标（夹角 ≥ 90°）：请把起点方向转向目标方向";
      return result;
    }
    // 终点同理：终点航向必须与弦向同向，否则 P2 会越过终点。
    if (dot(frame.goalHeading, frame.chordTangent) <= 0) {
      result.error_message = "终点航向背向来向（夹角 ≥ 90°）：请把终点方向转向来向";
      return result;
    }

    const reference = referenceVariables(frame, config);
    const dsGrid = makeGridValues(
      config.bounds.ds_min,
      config.bounds.ds_max,
      config.grid.ds_step,
      config.grid.ds_count,
      config.grid.use_count,
      config.grid.include_reference_value,
      reference[kDs],
    );
    const deGrid = makeGridValues(
      config.bounds.de_min,
      config.bounds.de_max,
      config.grid.de_step,
      config.grid.de_count,
      config.grid.use_count,
      config.grid.include_reference_value,
      reference[kDe],
    );
    const dnGrid = makeGridValues(
      -config.bounds.normal_offset_max,
      config.bounds.normal_offset_max,
      config.grid.dn_step,
      config.grid.dn_count,
      config.grid.use_count,
      config.grid.include_reference_value,
      0.0,
    );
    if (dsGrid.length === 0 || deGrid.length === 0 || dnGrid.length === 0) {
      result.error_message = "grid value set is empty, check ds/de bounds and normal_offset_max";
      return result;
    }

    const validCandidates: EvaluatedCandidate[] = [];
    const maxCandidateCount = Math.max(1, config.grid.max_candidate_count);
    let reachedCandidateLimit = false;

    const shouldStopSearch = (): boolean =>
      reachedCandidateLimit || (config.grid.stop_on_first_feasible && validCandidates.length > 0);

    search: for (const ds of dsGrid) {
      for (const de of deGrid) {
        for (const dn1 of dnGrid) {
          for (const dn2 of dnGrid) {
            if (shouldStopSearch()) {
              break search;
            }
            if (result.evaluated_candidate_count >= maxCandidateCount) {
              reachedCandidateLimit = true;
              break search;
            }
            ++result.evaluated_candidate_count;
            const variables = [ds, dn1, de, dn2];
            const evaluation = evaluateCandidate(config, frame, variables);
            if (!evaluation.valid) {
              continue;
            }
            ++result.feasible_candidate_count;
            validCandidates.push({ variables, evaluation });
          }
        }
      }
    }

    if (validCandidates.length === 0) {
      let message =
        `无可行路径：${result.evaluated_candidate_count} 个候选全部被约束过滤` +
        `（max_curvature=${config.max_curvature}）` +
        "——转弯过急：请增大 κ_max、拉长起终点距离，或减小起终点航向与弦向的夹角";
      if (reachedCandidateLimit) {
        message += `（已达候选上限 ${maxCandidateCount}）`;
      }
      result.error_message = message;
      return result;
    }

    let minPathLength = Infinity;
    let maxPathLength = -Infinity;
    let minSmoothnessCost = Infinity;
    let maxSmoothnessCost = -Infinity;
    for (const candidate of validCandidates) {
      minPathLength = Math.min(minPathLength, candidate.evaluation.pathLengthValue);
      maxPathLength = Math.max(maxPathLength, candidate.evaluation.pathLengthValue);
      minSmoothnessCost = Math.min(minSmoothnessCost, candidate.evaluation.smoothnessCostValue);
      maxSmoothnessCost = Math.max(maxSmoothnessCost, candidate.evaluation.smoothnessCostValue);
    }

    let bestCandidateIndex = 0;
    for (let index = 0; index < validCandidates.length; ++index) {
      const candidate = validCandidates[index];
      candidate.evaluation.normalizedPathLength = normalizedCostValue(
        candidate.evaluation.pathLengthValue,
        minPathLength,
        maxPathLength,
      );
      candidate.evaluation.normalizedSmoothnessCost = normalizedCostValue(
        candidate.evaluation.smoothnessCostValue,
        minSmoothnessCost,
        maxSmoothnessCost,
      );
      candidate.evaluation.cost =
        config.weights.length * candidate.evaluation.normalizedPathLength +
        config.weights.smoothness * candidate.evaluation.normalizedSmoothnessCost;

      const best = validCandidates[bestCandidateIndex].evaluation;
      const betterCost = candidate.evaluation.cost < best.cost - 1e-12;
      const tieWithLowerCurvature =
        Math.abs(candidate.evaluation.cost - best.cost) <= 1e-12 &&
        candidate.evaluation.maximumAbsCurvature < best.maximumAbsCurvature;
      if (betterCost || tieWithLowerCurvature) {
        bestCandidateIndex = index;
      }
    }

    const bestCandidate = validCandidates[bestCandidateIndex];
    result.variables = bestCandidate.variables.slice();
    result.control_points = bestCandidate.evaluation.controlPoints;
    result.knot_vector = bestCandidate.evaluation.knotVector;
    result.sampled_points = bestCandidate.evaluation.sampledPoints;
    result.maximum_abs_curvature = bestCandidate.evaluation.maximumAbsCurvature;
    result.best_path_length = bestCandidate.evaluation.pathLengthValue;
    result.best_smoothness_cost = bestCandidate.evaluation.smoothnessCostValue;
    result.best_normalized_path_length = bestCandidate.evaluation.normalizedPathLength;
    result.best_normalized_smoothness_cost = bestCandidate.evaluation.normalizedSmoothnessCost;
    result.best_cost = bestCandidate.evaluation.cost;
    result.curvature_constraint_satisfied =
      config.max_curvature <= 0.0 || result.maximum_abs_curvature <= config.max_curvature + 1e-9;
    return result;
  }
}

function emptyResult(): GeneratorResult {
  return {
    variables: new Array(kVariableCount).fill(0),
    control_points: [],
    knot_vector: [],
    sampled_points: [],
    maximum_abs_curvature: 0.0,
    best_path_length: 0.0,
    best_smoothness_cost: 0.0,
    best_normalized_path_length: 0.0,
    best_normalized_smoothness_cost: 0.0,
    best_cost: 0.0,
    evaluated_candidate_count: 0,
    feasible_candidate_count: 0,
    curvature_constraint_satisfied: false,
    error_message: "",
  };
}
