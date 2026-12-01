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
exports.verifyReferenceCorridor = exports.verifyCubicSpans = exports.uniformCubicKnots = exports.cubicSpans = exports.verifySplineSpans = exports.uniformSplineKnots = exports.splineSpans = void 0;
var smooth_generator_1 = require("./smooth-generator");
Object.defineProperty(exports, "splineSpans", { enumerable: true, get: function () { return smooth_generator_1.splineSpans; } });
Object.defineProperty(exports, "uniformSplineKnots", { enumerable: true, get: function () { return smooth_generator_1.uniformSplineKnots; } });
Object.defineProperty(exports, "verifySplineSpans", { enumerable: true, get: function () { return smooth_generator_1.verifySplineSpans; } });
Object.defineProperty(exports, "cubicSpans", { enumerable: true, get: function () { return smooth_generator_1.cubicSpans; } });
Object.defineProperty(exports, "uniformCubicKnots", { enumerable: true, get: function () { return smooth_generator_1.uniformCubicKnots; } });
Object.defineProperty(exports, "verifyCubicSpans", { enumerable: true, get: function () { return smooth_generator_1.verifyCubicSpans; } });
Object.defineProperty(exports, "verifyReferenceCorridor", { enumerable: true, get: function () { return smooth_generator_1.verifyReferenceCorridor; } });
__exportStar(require("./osqp-generator"), exports);
__exportStar(require("./planner"), exports);
