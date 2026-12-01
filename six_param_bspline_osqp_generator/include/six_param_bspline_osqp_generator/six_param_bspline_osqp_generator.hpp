#ifndef SIX_PARAM_BSPLINE_OSQP_GENERATOR__SIX_PARAM_BSPLINE_OSQP_GENERATOR_HPP_
#define SIX_PARAM_BSPLINE_OSQP_GENERATOR__SIX_PARAM_BSPLINE_OSQP_GENERATOR_HPP_

#include <Eigen/Dense>

#include <array>
#include <string>
#include <vector>

namespace six_param_bspline_osqp_generator
{

struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool forward{true};

  Eigen::Vector2d position() const { return {x, y}; }
};

struct VariableBounds
{
  double ds_min{0.2};
  double ds_max{2.0};
  double de_min{0.2};
  double de_max{2.0};
  double dt2_min{0.05};
  double dt2_max_ratio{0.5};
  double dt3_min{0.05};
  double dt3_max_ratio{0.5};
  double normal_offset_max{1.0};
};

struct ObjectiveWeights
{
  double reference{1.0};
  double first_difference{1.0};
  double second_difference{100.0};
  double third_difference{10.0};
  double normal_offset{1.0};
  double regularization{1e-8};
};

struct SixParamBsplineOsqpGeneratorConfig
{
  VariableBounds bounds;
  ObjectiveWeights weights;
  double max_curvature{0.5};
  int curvature_sample_count{41};
  int max_sequential_convexification_iterations{5};
  double sample_step{0.05};
  bool cubic_bspline_enabled{true};
  int cubic_bspline_param_mode{1};
  int cubic_bspline_basis_mode{3};
  int cubic_bspline_control_point_method{0};
  int osqp_max_iter{2000};
  double osqp_time_limit{0.0};
  bool osqp_verbose{false};
  bool osqp_scaled_termination{true};
  bool osqp_warm_start{true};
};

struct BsplineSample
{
  double u{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double curvature{0.0};
  double arc_length{0.0};
};

struct SixParamBsplineOsqpResult
{
  std::array<double, 6> variables{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<Eigen::Vector2d> control_points;
  std::vector<double> knot_vector;
  std::vector<BsplineSample> sampled_points;
  double maximum_abs_curvature{0.0};
  bool curvature_constraint_satisfied{false};
  std::string error_message;
};

class SixParamBsplineOsqpGenerator
{
public:
  explicit SixParamBsplineOsqpGenerator(
    const SixParamBsplineOsqpGeneratorConfig & config = {});

  void setConfig(const SixParamBsplineOsqpGeneratorConfig & config);
  const SixParamBsplineOsqpGeneratorConfig & config() const;

  bool generate(
    const Pose2d & start,
    const Pose2d & goal,
    SixParamBsplineOsqpResult * result) const;

private:
  SixParamBsplineOsqpGeneratorConfig config_;
};

}  // namespace six_param_bspline_osqp_generator

#endif  // SIX_PARAM_BSPLINE_OSQP_GENERATOR__SIX_PARAM_BSPLINE_OSQP_GENERATOR_HPP_
