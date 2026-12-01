"use strict";
var __createBinding = (this && this.__createBinding) || (Object.create ? (function(o, m, k, k2) {
    if (k2 === undefined) k2 = k;
    var desc = Object.getOwnPropertyDescriptor(m, k);
    if (!desc || ("get" in desc ? !m.__esModule : desc.writable || desc.configurable)) {
      desc = { enumerable: true, get: function() { return m[k]; } };
    }
    Object.defineProperty(o, k2, desc);
}) : (function(o, m, k, k2) {
    if (k2 === undefined) k2 = k;
    o[k2] = m[k];
}));
var __exportStar = (this && this.__exportStar) || function(m, exports) {
    for (var p in m) if (p !== "default" && !Object.prototype.hasOwnProperty.call(exports, p)) __createBinding(exports, m, p);
};
Object.defineProperty(exports, "__esModule", { value: true });
exports.ControlPointGennerator = exports.verifyReferenceCorridor = exports.verifyCubicSpans = exports.uniformCubicKnots = exports.cubicSpans = exports.verifySplineSpans = exports.uniformSplineKnots = exports.splineSpans = void 0;
exports.generatePath = generatePath;
exports.toXYArray = toXYArray;
/**
 * 公共入口：导出类型、B 样条核心与网格搜索生成器，并提供便捷函数。
 */
__exportStar(require("./types"), exports);
__exportStar(require("./vec2"), exports);
__exportStar(require("./bspline-curve"), exports);
var smooth_generator_1 = require("./smooth-generator");
Object.defineProperty(exports, "splineSpans", { enumerable: true, get: function () { return smooth_generator_1.splineSpans; } });
Object.defineProperty(exports, "uniformSplineKnots", { enumerable: true, get: function () { return smooth_generator_1.uniformSplineKnots; } });
Object.defineProperty(exports, "verifySplineSpans", { enumerable: true, get: function () { return smooth_generator_1.verifySplineSpans; } });
Object.defineProperty(exports, "cubicSpans", { enumerable: true, get: function () { return smooth_generator_1.cubicSpans; } });
Object.defineProperty(exports, "uniformCubicKnots", { enumerable: true, get: function () { return smooth_generator_1.uniformCubicKnots; } });
Object.defineProperty(exports, "verifyCubicSpans", { enumerable: true, get: function () { return smooth_generator_1.verifyCubicSpans; } });
Object.defineProperty(exports, "verifyReferenceCorridor", { enumerable: true, get: function () { return smooth_generator_1.verifyReferenceCorridor; } });
__exportStar(require("./osqp-generator"), exports);
var grid_generator_1 = require("./grid-generator");
Object.defineProperty(exports, "ControlPointGennerator", { enumerable: true, get: function () { return grid_generator_1.ControlPointGennerator; } });
const types_1 = require("./types");
const grid_generator_2 = require("./grid-generator");
/**
 * 便捷函数：给定起终点姿态，生成满足曲率约束的 B 样条路径采样点。
 * @param start 起点姿态
 * @param goal  终点姿态
 * @param config 可选配置（缺省使用 defaultConfig()）
 * @returns 生成结果；成功时 error_message 为空，sampled_points 为采样路径
 */
function generatePath(start, goal, config = (0, types_1.defaultConfig)()) {
    return new grid_generator_2.ControlPointGennerator(config).generate(start, goal);
}
/** 把采样点转成便于绘制的 [x, y][] 数组。 */
function toXYArray(samples) {
    return samples.map((s) => [s.x, s.y]);
}
//# sourceMappingURL=index.js.map