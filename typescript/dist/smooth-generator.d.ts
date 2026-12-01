/** Shared cubic/quintic spline evaluation and continuous interval validation.
 * Generation is implemented by the native quintic OSQP module.
 * The interval verifier uses conservative floating-point padding, not a formal
 * exact-arithmetic proof. A failed search is not a proof of infeasibility. */
import { Vec2, GeneratorResult, BsplineSample } from './types';
import type { HermiteConfigPatch, HermiteGeneratorConfig } from './hermite-config';
import type { NativeResult } from './osqp-generator';
export interface SmoothOptions {
    nativeConfig?: HermiteConfigPatch;
    degree?: 3 | 5;
    maxRate: number;
    maxCurvature: number;
    sampleStep: number;
    controlPointCount: number;
    iterations: number;
    /** @deprecated Ignored by the native solver; no expanded search exists. */
    expandSearch?: boolean;
    /** Compatibility input: must be true for the native Hermite solver. */
    hermiteSeed?: boolean;
    hermiteTangentScale?: number;
    /** Sampled world-axis Hermite corridor half-width in metres. */
    hermiteCorridorMargin?: number;
}
export interface SmoothSample extends BsplineSample {
    curvature_rate: number;
    side?: string;
}
export interface SmoothResult extends GeneratorResult {
    degree?: 3 | 5;
    smooth_mode: true;
    status: 'verified' | 'not_found' | 'invalid' | 'infeasible';
    maximum_abs_rate: number;
    rate_bound: number;
    curvature_bound: number;
    length_upper_bound: number;
    length_lower_bound: number;
    verification: string;
    rate_segments: SmoothSample[][];
    sampled_points: SmoothSample[];
    backend?: 'cpp-osqp-wasm';
    solver_iterations?: number;
    native_result?: NativeResult;
    effective_config?: HermiteGeneratorConfig;
    hermite_samples?: Vec2[];
    search_stage?: 'osqp' | 'hermite' | 'direct' | 'detour';
    search_attempts?: number;
    hermite_corridor_bound?: number;
    initial_control_point_count?: number;
}
type V = Vec2;
export declare function uniformSplineKnots(n: number, degree?: 3 | 5): number[];
export declare function uniformCubicKnots(n: number): number[];
export declare function cubicSpans(cp: V[]): V[][];
export declare function splineSpans(cp: V[], degree?: 3 | 5): V[][];
/** Componentwise curve-to-reference bound at matching parameters, in metres. */
export declare function verifyReferenceCorridor(curve: V[][], reference: V[][], margin: number): {
    ok: boolean;
    bound: number;
};
export declare function verifySplineSpans(spans: V[][], o: Pick<SmoothOptions, 'maxRate' | 'maxCurvature'>): {
    ok: boolean;
    rate: number;
    curvature: number;
    lengthUpper: number;
    lengthLower: number;
    reason: string;
};
export declare const verifyCubicSpans: typeof verifySplineSpans;
export {};
