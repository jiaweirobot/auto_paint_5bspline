import createModule from './vendor/hermite_osqp';
import { Pose, Vec2 } from './types';
import { SmoothOptions, SmoothResult, SmoothSample } from './smooth-generator';
export { defaultHermiteConfig } from './hermite-config';
export type { HermiteGeneratorConfig, HermiteConfigPatch } from './hermite-config';
export interface NativeResult {
    qp_trace: {
        status: number;
        iterations: number;
        objective: number;
        primal_residual: number;
        dual_residual: number;
    }[];
    success: boolean;
    error_message: string;
    control_points: Vec2[];
    hermite_samples: Vec2[];
    knot_vector: number[];
    sampled_path: SmoothSample[];
    maximum_abs_curvature: number;
    maximum_abs_curvature_rate: number;
    solver_iterations: number;
    start_curvature: number;
    goal_curvature: number;
    endpoint_constraints_satisfied: boolean;
    endpoint_curvature_constraint_satisfied: boolean;
    curvature_constraint_satisfied: boolean;
    curvature_rate_constraint_satisfied: boolean;
}
export declare function initializeHermiteOsqp(): ReturnType<typeof createModule>;
export declare const defaultSmoothOptions: () => SmoothOptions;
/** Actual supplied C++ generator compiled with OSQP 0.6.3; no search fallback.
 * Always call from a Worker when responsiveness/cancellation matters. */
export declare function generateSmoothPath(start: Pose, goal: Pose, options?: Partial<SmoothOptions>): Promise<SmoothResult>;
