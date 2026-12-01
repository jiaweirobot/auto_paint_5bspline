"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.verifyCubicSpans = void 0;
exports.uniformSplineKnots = uniformSplineKnots;
exports.uniformCubicKnots = uniformCubicKnots;
exports.cubicSpans = cubicSpans;
exports.splineSpans = splineSpans;
exports.verifyReferenceCorridor = verifyReferenceCorridor;
exports.verifySplineSpans = verifySplineSpans;
const add = (a, b) => ({ x: a.x + b.x, y: a.y + b.y });
const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y });
const mul = (a, t) => ({ x: a.x * t, y: a.y * t });
const dot = (a, b) => a.x * b.x + a.y * b.y;
const cross = (a, b) => a.x * b.y - a.y * b.x;
const norm = (a) => Math.hypot(a.x, a.y);
const mix = (a, b, t) => add(mul(a, 1 - t), mul(b, t));
function uniformSplineKnots(n, degree = 5) {
    if (!Number.isInteger(n) || n < degree + 1 || !(degree === 3 || degree === 5))
        throw new RangeError('Invalid spline degree or control point count');
    return Array.from({ length: n + degree + 1 }, (_, i) => i <= degree ? 0 : i >= n ? 1 : (i - degree) / (n - degree));
}
function uniformCubicKnots(n) { return uniformSplineKnots(n, 3); }
// Insert interior knots to multiplicity p: exact algebraic Bezier extraction.
function spanMatrices(n, p) {
    let knots = uniformSplineKnots(n, p);
    let rows = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => i === j ? 1 : 0));
    const interior = knots.slice(p + 1, n);
    for (const u of interior)
        for (let repeat = 1; repeat < p; repeat++) {
            const k = knots.findIndex(v => v > u) - 1, s = knots.filter(v => v === u).length;
            const next = Array(rows.length + 1);
            for (let i = 0; i <= k - p; i++)
                next[i] = rows[i];
            for (let i = k - s; i < rows.length; i++)
                next[i + 1] = rows[i];
            for (let i = k - p + 1; i <= k - s; i++) {
                const alpha = (u - knots[i]) / (knots[i + p] - knots[i]);
                next[i] = rows[i].map((v, j) => alpha * v + (1 - alpha) * rows[i - 1][j]);
            }
            knots.splice(k + 1, 0, u);
            rows = next;
        }
    return Array.from({ length: n - p }, (_, i) => rows.slice(i * p, i * p + p + 1));
}
function spansFrom(cp, m) {
    return m.map(rows => rows.map(row => row.reduce((p, b, i) => add(p, mul(cp[i], b)), { x: 0, y: 0 })));
}
function cubicSpans(cp) { return splineSpans(cp, 3); }
function splineSpans(cp, degree = 5) { return spansFrom(cp, spanMatrices(cp.length, degree)); }
function differences(cp) { return cp.slice(1).map((p, i) => mul(sub(p, cp[i]), cp.length - 1)); }
const derivatives = new WeakMap();
function derivativePolygons(cp) {
    let ds = derivatives.get(cp);
    if (!ds) {
        const d = differences(cp), dd = differences(d);
        ds = [cp, d, dd, differences(dd)];
        derivatives.set(cp, ds);
    }
    return ds;
}
function evaluateBezier(cp, t) {
    const n = cp.length - 1, u = 1 - t;
    let x = 0, y = 0, choose = 1;
    for (let i = 0; i <= n; i++) {
        const b = choose * u ** (n - i) * t ** i;
        x += b * cp[i].x;
        y += b * cp[i].y;
        choose = choose * (n - i) / (i + 1);
    }
    return { x, y };
}
function state(cp, t) {
    if (cp.length !== 4) {
        const ds = derivativePolygons(cp), p = evaluateBezier(cp, t), v = evaluateBezier(ds[1], t), a = evaluateBezier(ds[2], t), j = evaluateBezier(ds[3], t);
        const q = dot(v, v), c = cross(v, a);
        return { p, v, k: q > 1e-24 ? c / q ** 1.5 : Infinity, r: q > 1e-24 ? cross(v, j) / q ** 2 - 3 * c * dot(v, a) / q ** 3 : Infinity };
    }
    // Fixed cubic evaluation avoids allocating derivative arrays at every search sample.
    const u = 1 - t, p0 = cp[0], p1 = cp[1], p2 = cp[2], p3 = cp[3];
    const v = { x: 3 * (u * u * (p1.x - p0.x) + 2 * u * t * (p2.x - p1.x) + t * t * (p3.x - p2.x)), y: 3 * (u * u * (p1.y - p0.y) + 2 * u * t * (p2.y - p1.y) + t * t * (p3.y - p2.y)) };
    const a = { x: 6 * (u * (p2.x - 2 * p1.x + p0.x) + t * (p3.x - 2 * p2.x + p1.x)), y: 6 * (u * (p2.y - 2 * p1.y + p0.y) + t * (p3.y - 2 * p2.y + p1.y)) };
    const j = { x: 6 * (p3.x - 3 * p2.x + 3 * p1.x - p0.x), y: 6 * (p3.y - 3 * p2.y + 3 * p1.y - p0.y) };
    const p = { x: u * u * u * p0.x + 3 * u * u * t * p1.x + 3 * u * t * t * p2.x + t * t * t * p3.x, y: u * u * u * p0.y + 3 * u * u * t * p1.y + 3 * u * t * t * p2.y + t * t * t * p3.y };
    const q = dot(v, v), c = cross(v, a);
    return { p, v, k: q > 1e-24 ? c / Math.pow(q, 1.5) : Infinity,
        r: q > 1e-24 ? cross(v, j) / (q * q) - 3 * c * dot(v, a) / (q * q * q) : Infinity };
}
const pad = (lo, hi) => { const e = 32 * Number.EPSILON * Math.max(Math.abs(lo), Math.abs(hi)) + Number.MIN_VALUE; return [lo - e, hi + e]; };
const plus = (a, b) => pad(a[0] + b[0], a[1] + b[1]);
const minus = (a, b) => pad(a[0] - b[1], a[1] - b[0]);
const times = (a, b) => { const v = [a[0] * b[0], a[0] * b[1], a[1] * b[0], a[1] * b[1]]; return pad(Math.min(...v), Math.max(...v)); };
const square = (a) => pad(a[0] <= 0 && a[1] >= 0 ? 0 : Math.min(a[0] ** 2, a[1] ** 2), Math.max(a[0] ** 2, a[1] ** 2));
const absMax = (a) => Math.max(Math.abs(a[0]), Math.abs(a[1]));
function split(cp, t = .5) {
    let a = cp.slice();
    const l = [a[0]], r = [a[a.length - 1]];
    while (a.length > 1) {
        a = a.slice(0, -1).map((p, i) => mix(p, a[i + 1], t));
        l.push(a[0]);
        r.unshift(a[a.length - 1]);
    }
    return [l, r];
}
function restrict(cp, lo, hi) {
    const a = hi === 1 ? cp : split(cp, hi)[0];
    return lo === 0 ? a : split(a, lo / hi)[1];
}
/** Componentwise curve-to-reference bound at matching parameters, in metres. */
function verifyReferenceCorridor(curve, reference, margin) {
    let bound = 0, visits = 0;
    if (!Number.isFinite(margin) || margin < 0 || !curve.length || curve.length !== reference.length)
        return { ok: false, bound: Infinity };
    const walk = (cp, depth) => {
        if (++visits > 20000)
            return false;
        const b = Math.max(...cp.flatMap(p => [Math.abs(p.x), Math.abs(p.y)]));
        const padded = b * (1 + 64 * Number.EPSILON);
        if (padded <= margin) {
            bound = Math.max(bound, padded);
            return true;
        }
        if (depth >= 16)
            return false;
        for (const t of [0, .5, 1]) {
            const p = evaluateBezier(cp, t);
            if (Math.max(Math.abs(p.x), Math.abs(p.y)) > margin)
                return false;
        }
        return split(cp).every(part => walk(part, depth + 1));
    };
    const ok = curve.every((cp, i) => cp.length === reference[i].length && cp.every(p => Number.isFinite(p.x) && Number.isFinite(p.y)) && reference[i].every(p => Number.isFinite(p.x) && Number.isFinite(p.y)) && walk(cp.map((p, j) => sub(p, reference[i][j])), 0));
    return { ok, bound: ok ? bound : Infinity };
}
function bounds(cp, lo, hi) {
    const [, d, dd, j] = derivativePolygons(cp);
    const v = restrict(d, lo, hi), a = restrict(dd, lo, hi);
    const range = (p, key) => pad(Math.min(...p.map(x => x[key])), Math.max(...p.map(x => x[key])));
    const vx = range(v, 'x'), vy = range(v, 'y'), ax = range(a, 'x'), ay = range(a, 'y');
    const q = plus(square(vx), square(vy));
    if (q[0] <= 1e-22)
        return { rate: Infinity, curvature: Infinity, regular: false };
    const c = minus(times(vx, ay), times(vy, ax)), vj = minus(times(vx, range(restrict(j, lo, hi), 'y')), times(vy, range(restrict(j, lo, hi), 'x')));
    const va = plus(times(vx, ax), times(vy, ay));
    const numerator = minus(times(vj, q), times([3, 3], times(c, va)));
    return { rate: absMax(numerator) / (q[0] ** 3), curvature: absMax(c) / (q[0] ** 1.5), regular: true };
}
function verifySplineSpans(spans, o) {
    let rate = 0, curvature = 0, lengthUpper = 0, lengthLower = 0, visits = 0;
    const walk = (cp, lo, hi, depth) => {
        if (++visits > 100000)
            return false;
        const b = bounds(cp, lo, hi), part = restrict(cp, lo, hi);
        const lower = norm(sub(part[part.length - 1], part[0]));
        const upper = part.slice(1).reduce((s, p, i) => s + norm(sub(p, part[i])), 0);
        // The continuous length lies between chord and control-polygon length.
        if (b.regular && b.rate <= o.maxRate * (1 - 1e-10) && b.curvature <= o.maxCurvature * (1 - 1e-10) && upper - lower < 1e-7) {
            rate = Math.max(rate, b.rate);
            curvature = Math.max(curvature, b.curvature);
            lengthUpper += upper * (1 + 1e-12);
            lengthLower += lower * (1 - 1e-12);
            return true;
        }
        for (const t of [lo, (lo + hi) / 2, hi]) {
            const v = state(cp, t);
            if (!Number.isFinite(v.r) || Math.abs(v.r) > o.maxRate || Math.abs(v.k) > o.maxCurvature)
                return false;
        }
        if (depth >= 18)
            return false;
        const mid = (lo + hi) / 2;
        return walk(cp, lo, mid, depth + 1) && walk(cp, mid, hi, depth + 1);
    };
    const ok = spans.length > 0 && Number.isFinite(o.maxRate) && o.maxRate > 0 && Number.isFinite(o.maxCurvature) && o.maxCurvature > 0 && spans.every(cp => (cp.length === 4 || cp.length === 6) && cp.every(p => Number.isFinite(p.x) && Number.isFinite(p.y)) && walk(cp, 0, 1, 0));
    return { ok, rate: ok ? rate : Infinity, curvature: ok ? curvature : Infinity,
        lengthUpper: ok ? lengthUpper : Infinity, lengthLower,
        reason: !ok ? '连续区间验证未通过（超限或无法在细分预算内确认）' : '每个节点区间及节点两侧均通过数值区间界验证' };
}
exports.verifyCubicSpans = verifySplineSpans; // Compatibility alias.
//# sourceMappingURL=smooth-generator.js.map