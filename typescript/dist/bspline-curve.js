"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.BsplineCurve = void 0;
exports.bsplineBasisModeFromInt = bsplineBasisModeFromInt;
exports.bsplineParamModeFromInt = bsplineParamModeFromInt;
exports.bsplineControlPointMethodFromInt = bsplineControlPointMethodFromInt;
exports.toString = toString;
/**
 * 三次 B 样条曲线核心：直接迁移自 bspline_curve.cpp。
 * 包含 Cox-de Boor 基函数递归、四种节点向量模式、三种参数化模式、
 * 插值/逼近控制点反算、弧长采样与最大曲率评估。
 */
const types_1 = require("./types");
const vec2_1 = require("./vec2");
const linear_solve_1 = require("./linear-solve");
const kBasisEpsilon = 1e-9;
// ---- 枚举映射（对应 .cpp 里的 free function） ----
function bsplineBasisModeFromInt(mode) {
    switch (mode) {
        case 0:
            return types_1.BsplineBasisMode.UniformOpen;
        case 1:
            return types_1.BsplineBasisMode.UniformClamped;
        case 2:
            return types_1.BsplineBasisMode.NonUniformClamped;
        case 3:
            return types_1.BsplineBasisMode.QuasiUniform;
        default:
            return types_1.BsplineBasisMode.QuasiUniform;
    }
}
function bsplineParamModeFromInt(mode) {
    switch (mode) {
        case 0:
            return types_1.BsplineParamMode.UniformSpaced;
        case 2:
            return types_1.BsplineParamMode.ChordLength;
        case 1:
        default:
            return types_1.BsplineParamMode.Centripetal;
    }
}
function bsplineControlPointMethodFromInt(method) {
    switch (method) {
        case 1:
            return types_1.BsplineControlPointMethod.InterpolationControl;
        case 2:
            return types_1.BsplineControlPointMethod.ApproximationControl;
        case 0:
        default:
            return types_1.BsplineControlPointMethod.Direct;
    }
}
function toString(mode) {
    switch (mode) {
        case types_1.BsplineBasisMode.UniformOpen:
            return "uniform_open";
        case types_1.BsplineBasisMode.UniformClamped:
            return "uniform_clamped";
        case types_1.BsplineBasisMode.NonUniformClamped:
            return "non_uniform_clamped";
        case types_1.BsplineBasisMode.QuasiUniform:
            return "quasi_uniform";
    }
    return "uniform_clamped";
}
// ---- 内部辅助函数（对应 .cpp 匿名命名空间） ----
function isClampedMode(mode) {
    return mode !== types_1.BsplineBasisMode.UniformOpen;
}
function parameterStart(_pointCount, degree, knots, mode) {
    if (!isClampedMode(mode)) {
        return degree;
    }
    return knots[degree];
}
function parameterEnd(pointCount, knots, mode) {
    if (!isClampedMode(mode)) {
        return pointCount;
    }
    return knots[pointCount];
}
function toSplineParameter(normalizedParameter, pointCount, degree, knots, mode) {
    const start = parameterStart(pointCount, degree, knots, mode);
    const end = parameterEnd(pointCount, knots, mode);
    return start + normalizedParameter * (end - start);
}
function curvatureFromState(state) {
    const speedSquare = state.dx * state.dx + state.dy * state.dy;
    if (speedSquare <= 1e-12) {
        return 0.0;
    }
    return ((state.dx * state.ddy - state.dy * state.ddx) /
        Math.pow(speedSquare, 1.5));
}
function makeUniformOpenKnots(pointCount, degree) {
    if (degree <= 0 || pointCount <= degree) {
        return [];
    }
    const knots = new Array(pointCount + degree + 1).fill(0);
    for (let index = 0; index < knots.length; ++index) {
        knots[index] = index;
    }
    return knots;
}
function makeUniformClampedKnots(pointCount, degree) {
    if (degree <= 0 || pointCount <= degree) {
        return [];
    }
    const spanCount = Math.max(1, pointCount - degree);
    const knots = new Array(pointCount + degree + 1).fill(0);
    for (let index = 0; index < knots.length; ++index) {
        if (index <= degree) {
            knots[index] = 0.0;
        }
        else if (index < pointCount) {
            knots[index] = (index - degree) / spanCount;
        }
        else {
            knots[index] = 1.0;
        }
    }
    return knots;
}
function makeQuasiUniformKnots(pointCount, degree) {
    if (degree <= 0 || pointCount <= degree) {
        return [];
    }
    const piecewise = pointCount - degree;
    const knots = new Array(pointCount + degree + 1).fill(0);
    if (piecewise === 1) {
        for (let index = degree + 1; index < knots.length; ++index) {
            knots[index] = 1.0;
        }
        return knots;
    }
    for (let flag = 1; flag < piecewise; ++flag) {
        const index = degree + flag;
        knots[index] = knots[index - 1] + 1.0 / piecewise;
    }
    for (let index = pointCount; index < knots.length; ++index) {
        knots[index] = 1.0;
    }
    return knots;
}
function makeNonUniformClampedKnots(referencePoints, degree) {
    const pointCount = referencePoints.length;
    if (degree <= 0 || pointCount <= degree) {
        return [];
    }
    const knots = new Array(pointCount + degree + 1).fill(0);
    const parameters = new Array(pointCount).fill(0);
    for (let index = 1; index < pointCount; ++index) {
        parameters[index] =
            parameters[index - 1] + (0, vec2_1.norm)((0, vec2_1.sub)(referencePoints[index], referencePoints[index - 1]));
    }
    const totalLength = parameters[parameters.length - 1];
    if (totalLength <= 1e-9) {
        return makeUniformClampedKnots(pointCount, degree);
    }
    for (let index = 0; index < parameters.length; ++index) {
        parameters[index] /= totalLength;
    }
    for (let index = pointCount; index < knots.length; ++index) {
        knots[index] = 1.0;
    }
    for (let index = degree + 1; index < pointCount; ++index) {
        let sum = 0.0;
        for (let j = index - degree; j < index; ++j) {
            sum += parameters[j];
        }
        knots[index] = sum / degree;
    }
    return knots;
}
/** 比 x 略小的下一个可表示浮点数：替代 C++ 的 std::nextafter(x, -inf)。 */
function nextDown(x) {
    if (Number.isNaN(x) || x === -Infinity) {
        return x;
    }
    if (x === Infinity) {
        return Number.MAX_VALUE;
    }
    if (x === 0) {
        return -Number.MIN_VALUE;
    }
    const buffer = new ArrayBuffer(8);
    const f64 = new Float64Array(buffer);
    const u64 = new BigUint64Array(buffer);
    f64[0] = x;
    if (x > 0) {
        u64[0] -= 1n;
    }
    else {
        u64[0] += 1n;
    }
    return f64[0];
}
// ---- BsplineCurve 类 ----
class BsplineCurve {
    constructor(sampleStep = 0.05, degree = 3, paramMode = types_1.BsplineParamMode.Centripetal, basisMode = types_1.BsplineBasisMode.QuasiUniform, controlPointMethod = types_1.BsplineControlPointMethod.Direct) {
        this.sampleStepValue = sampleStep;
        this.degreeValue = degree;
        this.paramModeValue = paramMode;
        this.basisModeValue = basisMode;
        this.controlPointMethodValue = controlPointMethod;
    }
    setSampleStep(sampleStep) {
        this.sampleStepValue = sampleStep;
    }
    setDegree(degree) {
        this.degreeValue = degree;
    }
    setParamMode(paramMode) {
        this.paramModeValue = paramMode;
    }
    setBasisMode(basisMode) {
        this.basisModeValue = basisMode;
    }
    setControlPointMethod(controlPointMethod) {
        this.controlPointMethodValue = controlPointMethod;
    }
    sampleStep() {
        return this.sampleStepValue;
    }
    degree() {
        return this.degreeValue;
    }
    paramMode() {
        return this.paramModeValue;
    }
    basisMode() {
        return this.basisModeValue;
    }
    controlPointMethod() {
        return this.controlPointMethodValue;
    }
    makeKnotVector(referencePoints) {
        const pointCount = referencePoints.length;
        switch (this.basisModeValue) {
            case types_1.BsplineBasisMode.UniformOpen:
                return makeUniformOpenKnots(pointCount, this.degreeValue);
            case types_1.BsplineBasisMode.NonUniformClamped:
                return makeNonUniformClampedKnots(referencePoints, this.degreeValue);
            case types_1.BsplineBasisMode.QuasiUniform:
                return makeQuasiUniformKnots(pointCount, this.degreeValue);
            case types_1.BsplineBasisMode.UniformClamped:
            default:
                return makeUniformClampedKnots(pointCount, this.degreeValue);
        }
    }
    paramSelection(points) {
        const pointCount = points.length;
        const parameters = new Array(pointCount).fill(0);
        if (pointCount < 2) {
            return parameters;
        }
        if (this.paramModeValue === types_1.BsplineParamMode.UniformSpaced) {
            for (let index = 0; index < pointCount; ++index) {
                parameters[index] = index / (pointCount - 1);
            }
            return parameters;
        }
        const cumulativeDistances = new Array(pointCount - 1).fill(0);
        let distanceSum = 0.0;
        for (let index = 0; index + 1 < pointCount; ++index) {
            const distance = (0, vec2_1.norm)((0, vec2_1.sub)(points[index + 1], points[index]));
            const segmentDistance = this.paramModeValue === types_1.BsplineParamMode.ChordLength ? distance : Math.sqrt(distance);
            distanceSum += segmentDistance;
            cumulativeDistances[index] = distanceSum;
        }
        if (distanceSum <= 1e-9) {
            for (let index = 1; index < pointCount; ++index) {
                parameters[index] = index / (pointCount - 1);
            }
            return parameters;
        }
        for (let index = 1; index < pointCount; ++index) {
            parameters[index] = cumulativeDistances[index - 1] / distanceSum;
        }
        return parameters;
    }
    interpolationControlPoints(points, parameters, knotVector) {
        const pointCount = points.length;
        if (pointCount === 0 || parameters.length !== pointCount) {
            return [];
        }
        const basisMatrix = [];
        const dataMatrix = [];
        for (let row = 0; row < pointCount; ++row) {
            basisMatrix.push(new Array(pointCount).fill(0));
            for (let column = 0; column < pointCount; ++column) {
                basisMatrix[row][column] = this.basis(column, this.degreeValue, toSplineParameter(parameters[row], pointCount, this.degreeValue, knotVector, this.basisModeValue), knotVector);
            }
            dataMatrix.push([points[row].x, points[row].y]);
        }
        // 与 C++ 一致：右下角元素强制置 1，保证系统可解
        basisMatrix[pointCount - 1][pointCount - 1] = 1.0;
        const controlMatrix = (0, linear_solve_1.solveLinearSystem)(basisMatrix, dataMatrix);
        if (controlMatrix === null) {
            return [];
        }
        const controlPoints = new Array(pointCount);
        for (let index = 0; index < pointCount; ++index) {
            controlPoints[index] = { x: controlMatrix[index][0], y: controlMatrix[index][1] };
        }
        return controlPoints;
    }
    approximationControlPoints(points, parameters, knotVector) {
        const pointCount = points.length;
        if (pointCount <= 2 || parameters.length !== pointCount) {
            return points;
        }
        const controlPointCount = pointCount - 1;
        if (controlPointCount <= 2) {
            return points;
        }
        const dataMatrix = [];
        for (let row = 0; row < pointCount; ++row) {
            dataMatrix.push([points[row].x, points[row].y]);
        }
        const basisMatrix = [];
        for (let row = 0; row < pointCount; ++row) {
            basisMatrix.push(new Array(controlPointCount).fill(0));
            for (let column = 0; column < controlPointCount; ++column) {
                basisMatrix[row][column] = this.basis(column, this.degreeValue, toSplineParameter(parameters[row], pointCount, this.degreeValue, knotVector, this.basisModeValue), knotVector);
            }
        }
        const reducedCols = controlPointCount - 2;
        const reducedBasisMatrix = [];
        const reducedTargets = [];
        for (let row = 1; row + 1 < pointCount; ++row) {
            reducedBasisMatrix.push(new Array(reducedCols).fill(0));
            for (let column = 1; column + 1 < controlPointCount; ++column) {
                reducedBasisMatrix[row - 1][column - 1] = basisMatrix[row][column];
            }
            reducedTargets.push([
                dataMatrix[row][0] -
                    basisMatrix[row][0] * dataMatrix[0][0] -
                    basisMatrix[row][controlPointCount - 1] * dataMatrix[pointCount - 1][0],
                dataMatrix[row][1] -
                    basisMatrix[row][0] * dataMatrix[0][1] -
                    basisMatrix[row][controlPointCount - 1] * dataMatrix[pointCount - 1][1],
            ]);
        }
        const interiorControlMatrix = (0, linear_solve_1.solveLinearSystem)(reducedBasisMatrix, reducedTargets);
        if (interiorControlMatrix === null) {
            return points;
        }
        const controlPoints = new Array(controlPointCount);
        controlPoints[0] = points[0];
        controlPoints[controlPointCount - 1] = points[pointCount - 1];
        for (let index = 1; index + 1 < controlPointCount; ++index) {
            controlPoints[index] = {
                x: interiorControlMatrix[index - 1][0],
                y: interiorControlMatrix[index - 1][1],
            };
        }
        return controlPoints;
    }
    makeControlPoints(referencePoints) {
        if (referencePoints.length <= this.degreeValue) {
            return [];
        }
        if (this.controlPointMethodValue === types_1.BsplineControlPointMethod.Direct) {
            return referencePoints;
        }
        const parameters = this.paramSelection(referencePoints);
        const knotVector = this.makeKnotVector(referencePoints);
        if (knotVector.length === 0) {
            return [];
        }
        if (this.controlPointMethodValue === types_1.BsplineControlPointMethod.ApproximationControl) {
            return this.approximationControlPoints(referencePoints, parameters, knotVector);
        }
        return this.interpolationControlPoints(referencePoints, parameters, knotVector);
    }
    /**
     * 表驱动的 Cox-de Boor 求值：一次性算出 degree 阶全部基函数及其一、二阶导数。
     * 与递归版 basis 逐项等价，但把 O(n·3^degree) 次重复递归降为 O(n·degree) 次算术
     * 运算，是 evaluateState 的热路径。
     */
    evaluateBasisTable(pointCount, degree, parameter, knots) {
        const basis = new Array(pointCount).fill(0);
        const first = new Array(pointCount).fill(0);
        const second = new Array(pointCount).fill(0);
        // 滚动数组：只保留上一阶的 N 与 D1。宽度 = pointCount + degree - d。
        let prevN = new Array(pointCount + degree).fill(0);
        let prevD1 = new Array(pointCount + degree).fill(0);
        // 第 0 阶：分段常数。
        for (let j = 0; j < pointCount + degree; ++j) {
            prevN[j] = knots[j] <= parameter && parameter < knots[j + 1] ? 1.0 : 0.0;
        }
        for (let d = 1; d <= degree; ++d) {
            const width = pointCount + degree - d;
            const curN = new Array(width).fill(0);
            const curD1 = new Array(width).fill(0);
            const curD2 = new Array(width).fill(0);
            for (let j = 0; j < width; ++j) {
                const den1 = knots[j + d] - knots[j];
                const den2 = knots[j + d + 1] - knots[j + 1];
                let left = 0.0;
                if (den1 > kBasisEpsilon) {
                    left = ((parameter - knots[j]) / den1) * prevN[j];
                }
                let right = 0.0;
                if (den2 > kBasisEpsilon) {
                    right = ((knots[j + d + 1] - parameter) / den2) * prevN[j + 1];
                }
                curN[j] = left + right;
                let dl = 0.0;
                if (den1 > kBasisEpsilon) {
                    dl = (d / den1) * prevN[j];
                }
                let dr = 0.0;
                if (den2 > kBasisEpsilon) {
                    dr = (d / den2) * prevN[j + 1];
                }
                curD1[j] = dl - dr;
                let ddl = 0.0;
                if (den1 > kBasisEpsilon) {
                    ddl = (d / den1) * prevD1[j];
                }
                let ddr = 0.0;
                if (den2 > kBasisEpsilon) {
                    ddr = (d / den2) * prevD1[j + 1];
                }
                curD2[j] = ddl - ddr;
            }
            prevN = curN;
            prevD1 = curD1;
            if (d === degree) {
                for (let j = 0; j < pointCount; ++j) {
                    second[j] = curD2[j];
                }
            }
        }
        for (let j = 0; j < pointCount; ++j) {
            basis[j] = prevN[j];
            first[j] = prevD1[j];
        }
        return { basis, first, second };
    }
    /** Cox-de Boor 基函数递归。 */
    basis(basisIndex, degree, parameter, knots) {
        if (basisIndex < 0 || basisIndex + degree + 1 >= knots.length) {
            return 0.0;
        }
        if (degree === 0) {
            return knots[basisIndex] <= parameter && parameter < knots[basisIndex + 1] ? 1.0 : 0.0;
        }
        let left = 0.0;
        const leftDenominator = knots[basisIndex + degree] - knots[basisIndex];
        if (leftDenominator > kBasisEpsilon) {
            left =
                ((parameter - knots[basisIndex]) / leftDenominator) *
                    this.basis(basisIndex, degree - 1, parameter, knots);
        }
        let right = 0.0;
        const rightDenominator = knots[basisIndex + degree + 1] - knots[basisIndex + 1];
        if (rightDenominator > kBasisEpsilon) {
            right =
                ((knots[basisIndex + degree + 1] - parameter) / rightDenominator) *
                    this.basis(basisIndex + 1, degree - 1, parameter, knots);
        }
        return left + right;
    }
    evaluateState(controlPoints, knotVector, parameter) {
        const state = { x: 0, y: 0, dx: 0, dy: 0, ddx: 0, ddy: 0 };
        const pointCount = controlPoints.length;
        if (this.degreeValue <= 0 ||
            pointCount <= this.degreeValue ||
            knotVector.length !== pointCount + this.degreeValue + 1) {
            return state;
        }
        const endParameter = parameterEnd(pointCount, knotVector, this.basisModeValue);
        let evalParameter = parameter;
        const atEnd = Math.abs(parameter - endParameter) <= kBasisEpsilon;
        if (atEnd) {
            evalParameter = nextDown(endParameter);
        }
        const table = this.evaluateBasisTable(pointCount, this.degreeValue, evalParameter, knotVector);
        for (let index = 0; index < pointCount; ++index) {
            const basisValue = table.basis[index];
            const first = table.first[index];
            const second = table.second[index];
            state.x += basisValue * controlPoints[index].x;
            state.y += basisValue * controlPoints[index].y;
            state.dx += first * controlPoints[index].x;
            state.dy += first * controlPoints[index].y;
            state.ddx += second * controlPoints[index].x;
            state.ddy += second * controlPoints[index].y;
        }
        if (atEnd && isClampedMode(this.basisModeValue)) {
            state.x = controlPoints[controlPoints.length - 1].x;
            state.y = controlPoints[controlPoints.length - 1].y;
        }
        return state;
    }
    evaluate(controlPoints, knotVector, parameter, arcLength = 0.0) {
        const state = this.evaluateState(controlPoints, knotVector, parameter);
        return {
            u: parameter,
            x: state.x,
            y: state.y,
            yaw: Math.atan2(state.dy, state.dx),
            curvature: curvatureFromState(state),
            arc_length: arcLength,
        };
    }
    sampleByArcLength(controlPoints, knotVector) {
        const sampledPoints = [];
        const pointCount = controlPoints.length;
        if (this.degreeValue <= 0 ||
            pointCount <= this.degreeValue ||
            knotVector.length !== pointCount + this.degreeValue + 1 ||
            this.sampleStepValue <= 1e-6) {
            return sampledPoints;
        }
        const startParameter = parameterStart(pointCount, this.degreeValue, knotVector, this.basisModeValue);
        const endParameter = parameterEnd(pointCount, knotVector, this.basisModeValue);
        if (endParameter <= startParameter) {
            return sampledPoints;
        }
        let controlPolygonLength = 0.0;
        for (let index = 1; index < controlPoints.length; ++index) {
            controlPolygonLength += (0, vec2_1.norm)((0, vec2_1.sub)(controlPoints[index], controlPoints[index - 1]));
        }
        const denseCount = Math.max(64, Math.ceil(Math.max(controlPolygonLength, this.sampleStepValue) / this.sampleStepValue) * 4);
        const denseParameters = [];
        const arcLengths = [];
        let previous = this.evaluateState(controlPoints, knotVector, startParameter);
        denseParameters.push(startParameter);
        arcLengths.push(0.0);
        for (let index = 1; index <= denseCount; ++index) {
            const ratio = index / denseCount;
            const parameter = startParameter + ratio * (endParameter - startParameter);
            const current = this.evaluateState(controlPoints, knotVector, parameter);
            const ds = Math.hypot(current.x - previous.x, current.y - previous.y);
            denseParameters.push(parameter);
            arcLengths.push(arcLengths[arcLengths.length - 1] + ds);
            previous = current;
        }
        const totalLength = arcLengths[arcLengths.length - 1];
        if (totalLength <= 1e-9) {
            return sampledPoints;
        }
        const intervalCount = Math.max(1, Math.round(totalLength / this.sampleStepValue));
        const sampleCount = intervalCount + 1;
        let denseSegment = 0;
        const ds = totalLength / intervalCount;
        for (let index = 0; index < sampleCount; ++index) {
            const targetS = index * ds;
            while (denseSegment + 1 < arcLengths.length &&
                arcLengths[denseSegment + 1] < targetS) {
                ++denseSegment;
            }
            let parameter = denseParameters[denseParameters.length - 1];
            if (denseSegment + 1 < arcLengths.length) {
                const s0 = arcLengths[denseSegment];
                const s1 = arcLengths[denseSegment + 1];
                const ratio = s1 > s0 ? (targetS - s0) / (s1 - s0) : 0.0;
                parameter =
                    denseParameters[denseSegment] +
                        ratio * (denseParameters[denseSegment + 1] - denseParameters[denseSegment]);
            }
            sampledPoints.push(this.evaluate(controlPoints, knotVector, parameter, targetS));
        }
        return sampledPoints;
    }
    maximumAbsCurvature(controlPoints, knotVector, sampleCount = 0) {
        const pointCount = controlPoints.length;
        if (this.degreeValue <= 0 ||
            pointCount <= this.degreeValue ||
            knotVector.length !== pointCount + this.degreeValue + 1) {
            return 0.0;
        }
        const spanCount = Math.max(1, pointCount - this.degreeValue);
        const evaluationCount = Math.max(Math.max(9, spanCount * 8 + 1), sampleCount);
        const startParameter = parameterStart(pointCount, this.degreeValue, knotVector, this.basisModeValue);
        const endParameter = parameterEnd(pointCount, knotVector, this.basisModeValue);
        let maximumCurvature = 0.0;
        for (let index = 0; index < evaluationCount; ++index) {
            const ratio = index / (evaluationCount - 1);
            const parameter = startParameter + ratio * (endParameter - startParameter);
            maximumCurvature = Math.max(maximumCurvature, Math.abs(curvatureFromState(this.evaluateState(controlPoints, knotVector, parameter))));
        }
        return maximumCurvature;
    }
}
exports.BsplineCurve = BsplineCurve;
//# sourceMappingURL=bspline-curve.js.map