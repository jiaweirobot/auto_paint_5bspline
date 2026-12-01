/**
 * 2D 向量运算辅助函数：替代 Eigen::Vector2d 的常用运算。
 * 所有函数都是纯函数，不修改入参。
 */
import type { Vec2 } from "./types";

export const ZERO: Vec2 = { x: 0, y: 0 };

export function vec(x: number, y: number): Vec2 {
  return { x, y };
}

export function add(a: Vec2, b: Vec2): Vec2 {
  return { x: a.x + b.x, y: a.y + b.y };
}

export function sub(a: Vec2, b: Vec2): Vec2 {
  return { x: a.x - b.x, y: a.y - b.y };
}

export function scale(a: Vec2, s: number): Vec2 {
  return { x: a.x * s, y: a.y * s };
}

export function dot(a: Vec2, b: Vec2): number {
  return a.x * b.x + a.y * b.y;
}

/** 二阶范数的平方：Eigen 的 squaredNorm()。 */
export function squaredNorm(a: Vec2): number {
  return a.x * a.x + a.y * a.y;
}

export function norm(a: Vec2): number {
  return Math.hypot(a.x, a.y);
}

export function normalized(a: Vec2): Vec2 {
  const n = norm(a);
  if (n <= 1e-12) {
    return { x: 0, y: 0 };
  }
  return { x: a.x / n, y: a.y / n };
}

/** 法向量（逆时针旋转 90°）：(-y, x)，对应 C++ normalVector()。 */
export function normal(tangent: Vec2): Vec2 {
  return { x: -tangent.y, y: tangent.x };
}

/** 由航向角构造单位向量，forward=false 时反向。对应 headingVector()。 */
export function headingVector(yaw: number, forward: boolean): Vec2 {
  const direction = forward ? 1.0 : -1.0;
  return { x: direction * Math.cos(yaw), y: direction * Math.sin(yaw) };
}

/** 由航向角构造单位向量（恒为正向）。对应 yawVector()。 */
export function yawVector(yaw: number): Vec2 {
  return { x: Math.cos(yaw), y: Math.sin(yaw) };
}

export function clamp(value: number, lower: number, upper: number): number {
  return Math.min(Math.max(value, lower), upper);
}

export function degToRad(degrees: number): number {
  return (degrees * Math.PI) / 180.0;
}
