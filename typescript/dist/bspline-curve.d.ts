/**
 * 三次 B 样条曲线核心：直接迁移自 bspline_curve.cpp。
 * 包含 Cox-de Boor 基函数递归、四种节点向量模式、三种参数化模式、
 * 插值/逼近控制点反算、弧长采样与最大曲率评估。
 */
import { BsplineBasisMode, BsplineControlPointMethod, BsplineParamMode, BsplineCurvePoint, BsplineCurveState, Vec2 } from "./types";
export declare function bsplineBasisModeFromInt(mode: number): BsplineBasisMode;
export declare function bsplineParamModeFromInt(mode: number): BsplineParamMode;
export declare function bsplineControlPointMethodFromInt(method: number): BsplineControlPointMethod;
export declare function toString(mode: BsplineBasisMode): string;
export declare class BsplineCurve {
    private sampleStepValue;
    private degreeValue;
    private paramModeValue;
    private basisModeValue;
    private controlPointMethodValue;
    constructor(sampleStep?: number, degree?: number, paramMode?: BsplineParamMode, basisMode?: BsplineBasisMode, controlPointMethod?: BsplineControlPointMethod);
    setSampleStep(sampleStep: number): void;
    setDegree(degree: number): void;
    setParamMode(paramMode: BsplineParamMode): void;
    setBasisMode(basisMode: BsplineBasisMode): void;
    setControlPointMethod(controlPointMethod: BsplineControlPointMethod): void;
    sampleStep(): number;
    degree(): number;
    paramMode(): BsplineParamMode;
    basisMode(): BsplineBasisMode;
    controlPointMethod(): BsplineControlPointMethod;
    makeKnotVector(referencePoints: Vec2[]): number[];
    paramSelection(points: Vec2[]): number[];
    interpolationControlPoints(points: Vec2[], parameters: number[], knotVector: number[]): Vec2[];
    approximationControlPoints(points: Vec2[], parameters: number[], knotVector: number[]): Vec2[];
    makeControlPoints(referencePoints: Vec2[]): Vec2[];
    /**
     * 表驱动的 Cox-de Boor 求值：一次性算出 degree 阶全部基函数及其一、二阶导数。
     * 与递归版 basis 逐项等价，但把 O(n·3^degree) 次重复递归降为 O(n·degree) 次算术
     * 运算，是 evaluateState 的热路径。
     */
    private evaluateBasisTable;
    /** Cox-de Boor 基函数递归。 */
    private basis;
    evaluateState(controlPoints: Vec2[], knotVector: number[], parameter: number): BsplineCurveState;
    evaluate(controlPoints: Vec2[], knotVector: number[], parameter: number, arcLength?: number): BsplineCurvePoint;
    sampleByArcLength(controlPoints: Vec2[], knotVector: number[]): BsplineCurvePoint[];
    maximumAbsCurvature(controlPoints: Vec2[], knotVector: number[], sampleCount?: number): number;
}
