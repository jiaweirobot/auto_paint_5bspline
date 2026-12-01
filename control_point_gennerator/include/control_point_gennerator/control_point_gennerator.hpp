#ifndef CONTROL_POINT_GENNERATOR__CONTROL_POINT_GENNERATOR_HPP_
#define CONTROL_POINT_GENNERATOR__CONTROL_POINT_GENNERATOR_HPP_

#include <Eigen/Dense>

#include <array>
#include <string>
#include <vector>

namespace control_point_gennerator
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
  double order_margin{0.05};
  double chord_sum_max_ratio{0.8};
};

struct ObjectiveWeights
{
  double length{0.6};
  double smoothness{0.4};
  double first_difference{1.0};
  double second_difference{100.0};
  double third_difference{10.0};
};

struct GridSearchConfig
{
  bool use_count{true};
  int dt2_count{9};
  int dt3_count{9};
  int dn_count{9};
  bool include_reference_value{false};
  double dt2_step{0.25};
  double dt3_step{0.25};
  double dn_step{0.25};
  int max_candidate_count{5000000};
  bool stop_on_first_feasible{false};
};

struct NormalRelaxSearchConfig
{
  double hermite_t1{1.0 / 5.0};
  double hermite_t2{2.0 / 5.0};
  double hermite_t3{3.0 / 5.0};
  double hermite_t4{4.0 / 5.0};
  double hermite_tangent_length_ratio{0.25};
};

struct ControlPointGenneratorConfig
{
  VariableBounds bounds;
  ObjectiveWeights weights;
  GridSearchConfig grid;
  NormalRelaxSearchConfig normal_relax;
  double max_curvature{0.5};
  int curvature_sample_count{41};
  bool enforce_chord_progression{true};
  double chord_progress_margin{0.01};
  bool enforce_midpoint_split{true};
  double midpoint_split_margin{0.01};
  bool enforce_dt2_less_than_dt3{true};
  double dt2_dt3_margin{0.01};
  bool enforce_direct_control_points_for_heading{true};
  bool enforce_endpoint_heading{true};
  double endpoint_heading_tolerance_deg{1.0};
  double endpoint_tangent_min_length{0.05};
  bool enforce_sampled_endpoint_heading{true};
  double sampled_endpoint_heading_tolerance_deg{1.0};
  bool reject_zero_normal_offsets{true};
  double zero_normal_offset_epsilon{1e-9};
  double sample_step{0.05};
  bool cubic_bspline_enabled{true};
  int cubic_bspline_param_mode{1};
  int cubic_bspline_basis_mode{3};
  int cubic_bspline_control_point_method{0};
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

struct ControlPointGenneratorResult
{
  std::array<double, 6> variables{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<Eigen::Vector2d> control_points;
  std::vector<double> knot_vector;
  std::vector<BsplineSample> sampled_points;
  double maximum_abs_curvature{0.0};
  double best_path_length{0.0};
  double best_smoothness_cost{0.0};
  double best_normalized_path_length{0.0};
  double best_normalized_smoothness_cost{0.0};
  double best_cost{0.0};
  int evaluated_candidate_count{0};
  int feasible_candidate_count{0};
  bool curvature_constraint_satisfied{false};
  std::string error_message;
};

class ControlPointGennerator
{
public:
  explicit ControlPointGennerator(
    const ControlPointGenneratorConfig & config = {});

  void setConfig(const ControlPointGenneratorConfig & config);
  const ControlPointGenneratorConfig & config() const;

  bool generate(
    const Pose2d & start,
    const Pose2d & goal,
    ControlPointGenneratorResult * result) const;

private:
  ControlPointGenneratorConfig config_;
};

}  // namespace control_point_gennerator

#endif  // CONTROL_POINT_GENNERATOR__CONTROL_POINT_GENNERATOR_HPP_
