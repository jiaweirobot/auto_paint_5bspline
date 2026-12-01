import type { HermiteConfigPatch } from './hermite-config';
export interface SplinePose {
    x: number;
    y: number;
    yaw: number;
    forward?: boolean;
}
export interface SplineOptions {
    maxCurvature?: number;
    maxRate?: number;
    controlPointCount?: number;
    iterations?: number;
    sampleStep?: number;
    hermiteTangentScale?: number;
    hermiteCorridorMargin?: number;
    nativeConfig?: HermiteConfigPatch;
    workerUrl?: string | URL;
    timeoutMs?: number;
    signal?: AbortSignal;
}
export interface SplineSuccess {
    success: true;
    status: 'verified';
    degree: 5;
    controlPoints: {
        x: number;
        y: number;
    }[];
    curvatureBound: number;
    curvatureRateBound: number;
}
export interface SplineFailure {
    success: false;
    status: 'not_found';
    degree: 5;
    controlPoints: [];
    error: string;
}
/**
 * Generate a verified quintic B-spline in a dedicated Worker.
 * Missing/invalid input rejects; a completed unsuccessful solve returns success=false.
 * No rejected candidate control points are exposed as an executable path.
 */
export declare function generateSpline(start: SplinePose, goal: SplinePose, options?: SplineOptions): Promise<SplineSuccess | SplineFailure>;
