/** Names and semantics mirror GeneratorConfig in the supplied C++ library. */
export interface HermiteGeneratorConfig {
    hermite: {
        tangent_scale: number;
        control_point_count: number;
    };
    weights: {
        reference: number;
        first_difference: number;
        second_difference: number;
        third_difference: number;
        regularization: number;
    };
    constraints: {
        max_curvature: number;
        max_curvature_rate: number;
        enforce_start_curvature: boolean;
        start_curvature_target: number;
        enforce_goal_curvature: boolean;
        goal_curvature_target: number;
        curvature_sample_count: number;
        position_constraint_sample_count: number;
        max_sequential_convexification_iterations: number;
        constraint_satisfaction_tolerance: number;
        position_corridor_margin: number;
        endpoint_handle_min: number;
        endpoint_handle_max: number;
        global_position_bounds: {
            enabled: boolean;
            x_min: number;
            x_max: number;
            y_min: number;
            y_max: number;
        };
    };
    osqp: {
        max_iter: number;
        time_limit: number;
        verbose: boolean;
        scaled_termination: boolean;
        warm_start: boolean;
        eps_abs: number;
        eps_rel: number;
    };
    output_sample_step: number;
}
export type HermiteConfigPatch = {
    hermite?: Partial<HermiteGeneratorConfig['hermite']>;
    weights?: Partial<HermiteGeneratorConfig['weights']>;
    constraints?: Partial<Omit<HermiteGeneratorConfig['constraints'], 'global_position_bounds'>> & {
        global_position_bounds?: Partial<HermiteGeneratorConfig['constraints']['global_position_bounds']>;
    };
    osqp?: Partial<HermiteGeneratorConfig['osqp']>;
    output_sample_step?: number;
};
/** Application defaults: quintic, ten controls, limits 5 m^-1 and 5 m^-2. */
export declare function defaultHermiteConfig(): HermiteGeneratorConfig;
