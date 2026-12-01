/**
 * 类型定义：与 C++ 头文件 bspline_curve.hpp / control_point_gennerator.hpp 一一对应。
 * 本文件不依赖任何第三方库，Eigen::Vector2d 用普通 {x, y} 对象替代。
 */

export interface Vec2 {
  x: number;
  y: number;
}

/** 起点/终点姿态：坐标 + 航向角（弧度）。forward=false 表示倒车（航向取反）。 */
export interface Pose {
  x: number;
  y: number;
  yaw: number;
  forward?: boolean;
}

// ---- B 样条后端配置（对应 bspline_curve.hpp 的三个枚举） ----

export enum BsplineBasisMode {
  UniformOpen = 0,
  UniformClamped = 1,
  NonUniformClamped = 2,
  QuasiUniform = 3,
}

export enum BsplineParamMode {
  UniformSpaced = 0,
  Centripetal = 1,
  ChordLength = 2,
}

export enum BsplineControlPointMethod {
  Direct = 0,
  InterpolationControl = 1,
  ApproximationControl = 2,
}

/** 曲线某点处的状态：位置、一阶导、二阶导。 */
export interface BsplineCurveState {
  x: number;
  y: number;
  dx: number;
  dy: number;
  ddx: number;
  ddy: number;
}

/** 曲线采样点：参数、位置、航向、曲率、弧长。 */
export interface BsplineCurvePoint {
  u: number;
  x: number;
  y: number;
  yaw: number;
  curvature: number;
  arc_length: number;
}

// ---- 网格搜索生成器配置（对应 control_point_gennerator.hpp 的配置结构体） ----

export interface VariableBounds {
  ds_min: number;
  ds_max: number;
  de_min: number;
  de_max: number;
  normal_offset_max: number;
}

export interface ObjectiveWeights {
  length: number;
  smoothness: number;
  first_difference: number;
  second_difference: number;
  third_difference: number;
}

export interface GridSearchConfig {
  use_count: boolean;
  ds_count: number;
  de_count: number;
  dn_count: number;
  include_reference_value: boolean;
  ds_step: number;
  de_step: number;
  dn_step: number;
  max_candidate_count: number;
  stop_on_first_feasible: boolean;
}

/** 网格中心的取值：ds/de 取 frame 长度的比例，dn 取 0（即完全沿两端航向的初值）。 */
export interface ReferenceConfig {
  tangent_length_ratio: number;
}

export interface GeneratorConfig {
  bounds: VariableBounds;
  weights: ObjectiveWeights;
  grid: GridSearchConfig;
  reference: ReferenceConfig;
  max_curvature: number;
  curvature_sample_count: number;
  enforce_chord_progression: boolean;
  chord_progress_margin: number;
  enforce_direct_control_points_for_heading: boolean;
  enforce_endpoint_heading: boolean;
  endpoint_heading_tolerance_deg: number;
  endpoint_tangent_min_length: number;
  enforce_sampled_endpoint_heading: boolean;
  sampled_endpoint_heading_tolerance_deg: number;
  sample_step: number;
  cubic_bspline_enabled: boolean;
  cubic_bspline_param_mode: number;
  cubic_bspline_basis_mode: number;
  cubic_bspline_control_point_method: number;
}

export interface BsplineSample {
  u: number;
  x: number;
  y: number;
  yaw: number;
  curvature: number;
  arc_length: number;
}

/** generate() 的返回结果，与 ControlPointGenneratorResult 对应。 */
export interface GeneratorResult {
  /** 4 个几何参数 [ds, dn1, de, dn2]：P1 = S + ds·Ts + dn1·Ns，P2 = E − de·Te + dn2·Ne */
  variables: number[];
  control_points: Vec2[];
  knot_vector: number[];
  sampled_points: BsplineSample[];
  maximum_abs_curvature: number;
  best_path_length: number;
  best_smoothness_cost: number;
  best_normalized_path_length: number;
  best_normalized_smoothness_cost: number;
  best_cost: number;
  evaluated_candidate_count: number;
  feasible_candidate_count: number;
  curvature_constraint_satisfied: boolean;
  error_message: string;
}

/** 默认配置，与 hpp 中的字段初始化值一致。 */
export function defaultConfig(): GeneratorConfig {
  return {
    bounds: {
      ds_min: 0.2,
      ds_max: 2.0,
      de_min: 0.2,
      de_max: 2.0,
      normal_offset_max: 1.0,
    },
    weights: {
      length: 0.6,
      smoothness: 0.4,
      first_difference: 1.0,
      second_difference: 100.0,
      third_difference: 10.0,
    },
    grid: {
      use_count: true,
      ds_count: 9,
      de_count: 9,
      dn_count: 9,
      include_reference_value: false,
      ds_step: 0.25,
      de_step: 0.25,
      dn_step: 0.25,
      max_candidate_count: 5000000,
      stop_on_first_feasible: false,
    },
    reference: {
      tangent_length_ratio: 0.25,
    },
    max_curvature: 0.5,
    curvature_sample_count: 41,
    enforce_chord_progression: true,
    chord_progress_margin: 0.01,
    enforce_direct_control_points_for_heading: true,
    enforce_endpoint_heading: true,
    endpoint_heading_tolerance_deg: 1.0,
    endpoint_tangent_min_length: 0.05,
    enforce_sampled_endpoint_heading: true,
    sampled_endpoint_heading_tolerance_deg: 1.0,
    sample_step: 0.05,
    cubic_bspline_enabled: true,
    cubic_bspline_param_mode: 1,
    cubic_bspline_basis_mode: 3,
    cubic_bspline_control_point_method: 0,
  };
}
