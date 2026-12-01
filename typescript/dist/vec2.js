"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.ZERO = void 0;
exports.vec = vec;
exports.add = add;
exports.sub = sub;
exports.scale = scale;
exports.dot = dot;
exports.squaredNorm = squaredNorm;
exports.norm = norm;
exports.normalized = normalized;
exports.normal = normal;
exports.headingVector = headingVector;
exports.yawVector = yawVector;
exports.clamp = clamp;
exports.degToRad = degToRad;
exports.ZERO = { x: 0, y: 0 };
function vec(x, y) {
    return { x, y };
}
function add(a, b) {
    return { x: a.x + b.x, y: a.y + b.y };
}
function sub(a, b) {
    return { x: a.x - b.x, y: a.y - b.y };
}
function scale(a, s) {
    return { x: a.x * s, y: a.y * s };
}
function dot(a, b) {
    return a.x * b.x + a.y * b.y;
}
/** 二阶范数的平方：Eigen 的 squaredNorm()。 */
function squaredNorm(a) {
    return a.x * a.x + a.y * a.y;
}
function norm(a) {
    return Math.hypot(a.x, a.y);
}
function normalized(a) {
    const n = norm(a);
    if (n <= 1e-12) {
        return { x: 0, y: 0 };
    }
    return { x: a.x / n, y: a.y / n };
}
/** 法向量（逆时针旋转 90°）：(-y, x)，对应 C++ normalVector()。 */
function normal(tangent) {
    return { x: -tangent.y, y: tangent.x };
}
/** 由航向角构造单位向量，forward=false 时反向。对应 headingVector()。 */
function headingVector(yaw, forward) {
    const direction = forward ? 1.0 : -1.0;
    return { x: direction * Math.cos(yaw), y: direction * Math.sin(yaw) };
}
/** 由航向角构造单位向量（恒为正向）。对应 yawVector()。 */
function yawVector(yaw) {
    return { x: Math.cos(yaw), y: Math.sin(yaw) };
}
function clamp(value, lower, upper) {
    return Math.min(Math.max(value, lower), upper);
}
function degToRad(degrees) {
    return (degrees * Math.PI) / 180.0;
}
//# sourceMappingURL=vec2.js.map