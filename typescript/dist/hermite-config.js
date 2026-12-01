"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.defaultHermiteConfig = defaultHermiteConfig;
/** Application defaults: quintic, ten controls, limits 5 m^-1 and 5 m^-2. */
function defaultHermiteConfig() {
    return {
        hermite: { tangent_scale: .5, control_point_count: 10 },
        weights: { reference: 0, first_difference: 1, second_difference: 100, third_difference: 10, regularization: 1e-8 },
        constraints: { max_curvature: 5, max_curvature_rate: 5, enforce_start_curvature: true, start_curvature_target: 0, enforce_goal_curvature: true, goal_curvature_target: 0, curvature_sample_count: 81, position_constraint_sample_count: 41, max_sequential_convexification_iterations: 10, constraint_satisfaction_tolerance: .02, position_corridor_margin: .5, endpoint_handle_min: .001, endpoint_handle_max: 3, global_position_bounds: { enabled: false, x_min: -1e6, x_max: 1e6, y_min: -1e6, y_max: 1e6 } },
        osqp: { max_iter: 4000, time_limit: 0, verbose: false, scaled_termination: true, warm_start: true, eps_abs: 1e-6, eps_rel: 1e-6 }, output_sample_step: .01
    };
}
//# sourceMappingURL=hermite-config.js.map