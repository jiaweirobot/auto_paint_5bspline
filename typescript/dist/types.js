"use strict";
/**
 * 类型定义：与 C++ 头文件 bspline_curve.hpp / control_point_gennerator.hpp 一一对应。
 * 本文件不依赖任何第三方库，Eigen::Vector2d 用普通 {x, y} 对象替代。
 */
Object.defineProperty(exports, "__esModule", { value: true });
exports.BsplineControlPointMethod = exports.BsplineParamMode = exports.BsplineBasisMode = void 0;
exports.defaultConfig = defaultConfig;
// ---- B 样条后端配置（对应 bspline_curve.hpp 的三个枚举） ----
var BsplineBasisMode;
(function (BsplineBasisMode) {
    BsplineBasisMode[BsplineBasisMode["UniformOpen"] = 0] = "UniformOpen";
    BsplineBasisMode[BsplineBasisMode["UniformClamped"] = 1] = "UniformClamped";
    BsplineBasisMode[BsplineBasisMode["NonUniformClamped"] = 2] = "NonUniformClamped";
    BsplineBasisMode[BsplineBasisMode["QuasiUniform"] = 3] = "QuasiUniform";
})(BsplineBasisMode || (exports.BsplineBasisMode = BsplineBasisMode = {}));
var BsplineParamMode;
(function (BsplineParamMode) {
    BsplineParamMode[BsplineParamMode["UniformSpaced"] = 0] = "UniformSpaced";
    BsplineParamMode[BsplineParamMode["Centripetal"] = 1] = "Centripetal";
    BsplineParamMode[BsplineParamMode["ChordLength"] = 2] = "ChordLength";
})(BsplineParamMode || (exports.BsplineParamMode = BsplineParamMode = {}));
var BsplineControlPointMethod;
(function (BsplineControlPointMethod) {
    BsplineControlPointMethod[BsplineControlPointMethod["Direct"] = 0] = "Direct";
    BsplineControlPointMethod[BsplineControlPointMethod["InterpolationControl"] = 1] = "InterpolationControl";
    BsplineControlPointMethod[BsplineControlPointMethod["ApproximationControl"] = 2] = "ApproximationControl";
})(BsplineControlPointMethod || (exports.BsplineControlPointMethod = BsplineControlPointMethod = {}));
/** 默认配置，与 hpp 中的字段初始化值一致。 */
function defaultConfig() {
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
//# sourceMappingURL=types.js.map