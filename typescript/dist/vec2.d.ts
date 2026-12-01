/**
 * 2D 向量运算辅助函数：替代 Eigen::Vector2d 的常用运算。
 * 所有函数都是纯函数，不修改入参。
 */
import type { Vec2 } from "./types";
export declare const ZERO: Vec2;
export declare function vec(x: number, y: number): Vec2;
export declare function add(a: Vec2, b: Vec2): Vec2;
export declare function sub(a: Vec2, b: Vec2): Vec2;
export declare function scale(a: Vec2, s: number): Vec2;
export declare function dot(a: Vec2, b: Vec2): number;
/** 二阶范数的平方：Eigen 的 squaredNorm()。 */
export declare function squaredNorm(a: Vec2): number;
export declare function norm(a: Vec2): number;
export declare function normalized(a: Vec2): Vec2;
/** 法向量（逆时针旋转 90°）：(-y, x)，对应 C++ normalVector()。 */
export declare function normal(tangent: Vec2): Vec2;
/** 由航向角构造单位向量，forward=false 时反向。对应 headingVector()。 */
export declare function headingVector(yaw: number, forward: boolean): Vec2;
/** 由航向角构造单位向量（恒为正向）。对应 yawVector()。 */
export declare function yawVector(yaw: number): Vec2;
export declare function clamp(value: number, lower: number, upper: number): number;
export declare function degToRad(degrees: number): number;
