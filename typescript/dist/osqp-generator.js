"use strict";
var __importDefault = (this && this.__importDefault) || function (mod) {
    return (mod && mod.__esModule) ? mod : { "default": mod };
};
Object.defineProperty(exports, "__esModule", { value: true });
exports.defaultSmoothOptions = exports.defaultHermiteConfig = void 0;
exports.initializeHermiteOsqp = initializeHermiteOsqp;
exports.generateSmoothPath = generateSmoothPath;
const hermite_osqp_1 = __importDefault(require("./vendor/hermite_osqp"));
const smooth_generator_1 = require("./smooth-generator");
const hermite_config_1 = require("./hermite-config");
var hermite_config_2 = require("./hermite-config");
Object.defineProperty(exports, "defaultHermiteConfig", { enumerable: true, get: function () { return hermite_config_2.defaultHermiteConfig; } });
let modulePromise;
function initializeHermiteOsqp() {
    if (!modulePromise)
        modulePromise = (0, hermite_osqp_1.default)().catch(e => { modulePromise = undefined; throw e; });
    return modulePromise;
}
const defaultSmoothOptions = () => ({ degree: 5, maxRate: 5, maxCurvature: 5, sampleStep: .01, controlPointCount: 10, iterations: 10, hermiteSeed: true, hermiteTangentScale: .5, hermiteCorridorMargin: .5 });
exports.defaultSmoothOptions = defaultSmoothOptions;
function invalidConfig(c) {
    const typed = (v, t) => typeof t === 'object' && t !== null ? !!v && typeof v === 'object' && !Array.isArray(v) && Object.keys(v).every(k => k in t) && Object.entries(t).every(([k, x]) => typed(v[k], x)) : typeof v === typeof t;
    if (!typed(c, (0, hermite_config_1.defaultHermiteConfig)()))
        return '配置字段或类型不合法；数值不能用布尔值或字符串代替。';
    const finite = (v) => typeof v === 'number' ? Number.isFinite(v) : typeof v === 'boolean' || !!v && typeof v === 'object' && Object.values(v).every(finite);
    if (!finite(c))
        return '配置必须为有限数值或布尔值。';
    const count = (v, lo, hi) => Number.isInteger(v) && v >= lo && v <= hi;
    const k = c.constraints, o = c.osqp;
    if (!count(c.hermite.control_point_count, 6, 64) || c.hermite.tangent_scale < 0)
        return '控制点数必须为 6～64 的整数，Hermite 切向比例必须非负。';
    if (Object.values(c.weights).some(v => v < 0) || c.weights.regularization <= 0)
        return '目标权重必须非负，正则项必须大于零。';
    if (k.max_curvature <= 0 || k.max_curvature_rate <= 0 || k.position_corridor_margin < 0 || k.endpoint_handle_min < 1e-6 || k.endpoint_handle_max < k.endpoint_handle_min || k.constraint_satisfaction_tolerance < 0)
        return '曲率及变化率上限必须为正，走廊和端点柄长配置无效。';
    if (!count(k.curvature_sample_count, 5, 2001) || !count(k.position_constraint_sample_count, 2, 2001) || !count(k.max_sequential_convexification_iterations, 0, 100))
        return '约束采样数或 SCP 迭代数超出预算。';
    if (!count(o.max_iter, 1, 100000) || o.time_limit < 0 || o.eps_abs <= 0 || o.eps_rel <= 0 || c.output_sample_step <= 1e-6)
        return 'OSQP 设置或输出采样步长无效。';
    const b = k.global_position_bounds;
    if (b.enabled && (b.x_min > b.x_max || b.y_min > b.y_max))
        return '全局工作区上下界相反。';
    return undefined;
}
/** Actual supplied C++ generator compiled with OSQP 0.6.3; no search fallback.
 * Always call from a Worker when responsiveness/cancellation matters. */
async function generateSmoothPath(start, goal, options = {}) {
    const o = { ...(0, exports.defaultSmoothOptions)(), ...options };
    const res = { degree: 5, smooth_mode: true, status: 'not_found', variables: [], control_points: [], knot_vector: [], sampled_points: [], maximum_abs_curvature: 0, best_path_length: 0, best_smoothness_cost: 0, best_normalized_path_length: 0, best_normalized_smoothness_cost: 0, best_cost: 0, evaluated_candidate_count: 0, feasible_candidate_count: 0, curvature_constraint_satisfied: false, error_message: '', maximum_abs_rate: 0, rate_bound: Infinity, curvature_bound: Infinity, length_upper_bound: Infinity, length_lower_bound: 0, verification: '未验证', rate_segments: [], search_stage: 'osqp', search_attempts: 1, backend: 'cpp-osqp-wasm' };
    const fail = (status, message) => { res.status = status; res.error_message = message; return res; };
    if (!start || !goal || ![start.x, start.y, start.yaw, goal.x, goal.y, goal.yaw].every(Number.isFinite))
        return fail('invalid', '起终点坐标与航向必须是有限数值。');
    if (o.degree !== 5 || o.hermiteSeed === false)
        return fail('invalid', '新库固定使用五次 B 样条和 Hermite 初始化；不支持关闭 Hermite 或三次优化。');
    if (o.nativeConfig !== undefined && (o.nativeConfig === null || typeof o.nativeConfig !== 'object' || Array.isArray(o.nativeConfig)))
        return fail('invalid', 'nativeConfig 必须为配置对象。');
    const defaults = (0, hermite_config_1.defaultHermiteConfig)(), p = o.nativeConfig ?? {};
    const c = { ...defaults, ...p,
        hermite: { ...defaults.hermite, tangent_scale: o.hermiteTangentScale, control_point_count: o.controlPointCount, ...p.hermite },
        weights: { ...defaults.weights, ...p.weights },
        constraints: { ...defaults.constraints, max_curvature: o.maxCurvature, max_curvature_rate: o.maxRate, position_corridor_margin: o.hermiteCorridorMargin, max_sequential_convexification_iterations: o.iterations, ...p.constraints, global_position_bounds: { ...defaults.constraints.global_position_bounds, ...p.constraints?.global_position_bounds } },
        osqp: { ...defaults.osqp, ...p.osqp }, output_sample_step: p.output_sample_step ?? o.sampleStep };
    const issue = invalidConfig(c);
    if (issue)
        return fail('invalid', issue);
    if ([start.forward, goal.forward].some(v => v !== undefined && typeof v !== 'boolean'))
        return fail('invalid', 'forward 必须为布尔值。');
    res.effective_config = c;
    res.initial_control_point_count = c.hermite.control_point_count;
    const native = (await initializeHermiteOsqp()).generate(start, goal, c);
    res.native_result = native;
    res.solver_iterations = native.solver_iterations;
    res.hermite_samples = native.hermite_samples;
    res.control_points = native.control_points;
    res.knot_vector = native.knot_vector;
    res.variables = native.control_points.flatMap(p => [p.x, p.y]);
    res.maximum_abs_curvature = native.maximum_abs_curvature;
    res.maximum_abs_rate = native.maximum_abs_curvature_rate;
    if (!native.success)
        return fail('not_found', native.error_message + '；原库本次求解未找到可行解，不代表全局无解。');
    if (native.sampled_path.length < 2)
        return fail('not_found', '候选输出为空或超过采样数量预算。');
    const check = (0, smooth_generator_1.verifySplineSpans)((0, smooth_generator_1.splineSpans)(native.control_points, 5), { maxCurvature: c.constraints.max_curvature, maxRate: c.constraints.max_curvature_rate });
    res.verification = check.reason;
    if (!check.ok)
        return fail('not_found', '原库采样验收通过，但连续区间严格校验未通过；不将该候选标记为可用路线。');
    res.sampled_points = native.sampled_path;
    res.rate_segments = [native.sampled_path];
    res.best_path_length = native.sampled_path[native.sampled_path.length - 1].arc_length;
    res.rate_bound = check.rate;
    res.curvature_bound = check.curvature;
    res.length_upper_bound = check.lengthUpper;
    res.length_lower_bound = check.lengthLower;
    res.status = 'verified';
    res.feasible_candidate_count = 1;
    res.curvature_constraint_satisfied = true;
    return res;
}
//# sourceMappingURL=osqp-generator.js.map