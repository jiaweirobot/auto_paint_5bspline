#ifndef HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR_HPP_
#define HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR_HPP_

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

#include "hermite_quintic_bspline_osqp_generator/quintic_bspline.hpp"

namespace hermite_quintic_bspline_osqp_generator
{

constexpr int kDefaultControlPointCount = 6;
constexpr int kMinimumControlPointCount = 6;

struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool forward{true};

  Eigen::Vector2d position() const { return {x, y}; }
  Eigen::Vector2d tangent() const;
};

struct HermiteConfig
{
  // Endpoint Hermite derivative magnitude = tangent_scale * chord_length.
  double tangent_scale{0.5};
  // Number of Hermite seed samples and quintic B-spline control points.
  // Must be >= 6. The final B-spline output sampling step is configured
  // separately via GeneratorConfig::output_sample_step.
  int control_point_count{kDefaultControlPointCount};
};

struct ObjectiveWeights
{
  double reference{0.0};
  double first_difference{1.0};
  double second_difference{100.0};
  double third_difference{10.0};
  double regularization{1.0e-8};
};

struct PositionBounds
{
  bool enabled{false};
  double x_min{-1.0e6};
  double x_max{1.0e6};
  double y_min{-1.0e6};
  double y_max{1.0e6};
};

struct ConstraintConfig
{
  // Maximum absolute curvature [1/m].
  double max_curvature{0.5};
  // Maximum absolute derivative of curvature with respect to arc length [1/m^2].
  double max_curvature_rate{1.0};
  // Hard endpoint curvature targets [1/m]. A zero target is enforced by
  // exact linear B-spline endpoint constraints; a nonzero target is enforced
  // by an SCP linearized equality.
  bool enforce_start_curvature{true};
  double start_curvature_target{0.0};
  bool enforce_goal_curvature{true};
  double goal_curvature_target{0.0};
  int curvature_sample_count{81};
  int position_constraint_sample_count{41};
  int max_sequential_convexification_iterations{10};
  double constraint_satisfaction_tolerance{0.02};
  // Axis-aligned box around each Hermite sample for the corresponding control point.
  double position_corridor_margin{0.5};
  // Intersect the corridor with an optional global workspace.
  PositionBounds global_position_bounds;
  // Positive endpoint tangent-handle lengths. They keep the endpoint tangent well-defined.
  double endpoint_handle_min{1.0e-3};
  double endpoint_handle_max{3.0};
};

struct OsqpConfig
{
  int max_iter{4000};
  double time_limit{0.0};
  bool verbose{false};
  bool scaled_termination{true};
  bool warm_start{true};
  double eps_abs{1.0e-6};
  double eps_rel{1.0e-6};
};

struct GeneratorConfig
{
  HermiteConfig hermite;
  ObjectiveWeights weights;
  ConstraintConfig constraints;
  OsqpConfig osqp;
  double output_sample_step{0.05};
};

struct GeneratorResult
{
  std::vector<Eigen::Vector2d> hermite_samples;
  std::vector<Eigen::Vector2d> control_points;
  std::vector<double> knot_vector;
  std::vector<QuinticBsplineSample> sampled_path;
  double maximum_abs_curvature{0.0};
  double maximum_abs_curvature_rate{0.0};
  double max_curvature_limit{0.0};
  double max_curvature_rate_limit{0.0};
  double start_curvature{0.0};
  double goal_curvature{0.0};
  double start_curvature_target{0.0};
  double goal_curvature_target{0.0};
  bool curvature_constraint_satisfied{false};
  bool curvature_rate_constraint_satisfied{false};
  bool start_curvature_constraint_satisfied{false};
  bool goal_curvature_constraint_satisfied{false};
  bool endpoint_curvature_constraint_satisfied{false};
  // Backward-compatible alias for endpoint_curvature_constraint_satisfied.
  bool endpoint_zero_curvature_satisfied{false};
  bool endpoint_constraints_satisfied{false};
  int solver_iterations{0};
  bool success{false};
  std::string error_message;
};

class HermiteQuinticBsplineOsqpGenerator
{
public:
  explicit HermiteQuinticBsplineOsqpGenerator(
    const GeneratorConfig & config = {});

  void setConfig(const GeneratorConfig & config);
  const GeneratorConfig & config() const;

  bool generate(
    const Pose2d & start,
    const Pose2d & goal,
    GeneratorResult * result) const;

private:
  GeneratorConfig config_;
};

}  // namespace hermite_quintic_bspline_osqp_generator

#endif  // HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR_HPP_
