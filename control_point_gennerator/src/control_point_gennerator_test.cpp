#include "control_point_gennerator/control_point_gennerator.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace
{

template<typename T>
T declareParameter(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  const T & default_value)
{
  return node->declare_parameter<T>(name, default_value);
}

double degToRad(double degrees)
{
  return degrees * M_PI / 180.0;
}

bool writeCsv(
  const std::string & output_path,
  const control_point_gennerator::Pose2d & start,
  const control_point_gennerator::Pose2d & goal,
  double max_curvature,
  const control_point_gennerator::ControlPointGenneratorResult & result)
{
  if (output_path.empty()) {
    return true;
  }

  const std::filesystem::path path(output_path);
  if (!path.parent_path().empty()) {
    std::error_code error_code;
    std::filesystem::create_directories(path.parent_path(), error_code);
    if (error_code) {
      return false;
    }
  }

  std::ofstream stream(output_path);
  if (!stream.is_open()) {
    return false;
  }

  stream << "type,index,name,value,x,y,u,yaw,yaw_deg,curvature,arc_length\n";
  stream << "pose,0,start,,"
         << start.x << ',' << start.y << ",,"
         << start.yaw << ',' << start.yaw * 180.0 / M_PI << ",,\n";
  stream << "pose,1,goal,,"
         << goal.x << ',' << goal.y << ",,"
         << goal.yaw << ',' << goal.yaw * 180.0 / M_PI << ",,\n";

  const std::array<std::string, 6> names{"ds", "de", "dt2", "dn2", "dt3", "dn3"};
  for (size_t index = 0U; index < names.size(); ++index) {
    stream << "variable," << index << ',' << names[index] << ','
           << result.variables[index] << ",,,,,,,\n";
  }

  const std::array<std::pair<std::string, double>, 8> stats{{
    {"max_curvature_limit", max_curvature},
    {"maximum_abs_curvature", result.maximum_abs_curvature},
    {"best_path_length", result.best_path_length},
    {"best_smoothness_cost", result.best_smoothness_cost},
    {"best_normalized_path_length", result.best_normalized_path_length},
    {"best_normalized_smoothness_cost", result.best_normalized_smoothness_cost},
    {"best_cost", result.best_cost},
    {"curvature_constraint_satisfied", result.curvature_constraint_satisfied ? 1.0 : 0.0},
  }};
  for (size_t index = 0U; index < stats.size(); ++index) {
    stream << "stat," << index << ',' << stats[index].first << ','
           << stats[index].second << ",,,,,,,\n";
  }
  stream << "stat," << stats.size() << ",evaluated_candidate_count,"
         << result.evaluated_candidate_count << ",,,,,,,\n";
  stream << "stat," << stats.size() + 1U << ",feasible_candidate_count,"
         << result.feasible_candidate_count << ",,,,,,,\n";

  for (size_t index = 0U; index < result.control_points.size(); ++index) {
    const auto & point = result.control_points[index];
    stream << "control_point," << index << ",,,"
           << point.x() << ',' << point.y() << ",,,,,\n";
  }

  for (size_t index = 0U; index < result.sampled_points.size(); ++index) {
    const auto & point = result.sampled_points[index];
    stream << "sample," << index << ",,,"
           << point.x << ',' << point.y << ','
           << point.u << ',' << point.yaw << ','
           << point.yaw * 180.0 / M_PI << ','
           << point.curvature << ',' << point.arc_length << '\n';
  }

  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>(
    "control_point_gennerator_test");

  control_point_gennerator::Pose2d start;
  start.x = declareParameter(node, "start.x", 0.0);
  start.y = declareParameter(node, "start.y", 0.0);
  start.yaw = degToRad(declareParameter(node, "start.yaw_deg", 0.0));
  start.forward = declareParameter(node, "start.forward", true);

  control_point_gennerator::Pose2d goal;
  goal.x = declareParameter(node, "goal.x", 6.0);
  goal.y = declareParameter(node, "goal.y", 2.0);
  goal.yaw = degToRad(declareParameter(node, "goal.yaw_deg", 0.0));
  goal.forward = declareParameter(node, "goal.forward", true);

  control_point_gennerator::ControlPointGenneratorConfig config;
  config.bounds.ds_min = declareParameter(node, "bounds.ds_min", 0.2);
  config.bounds.ds_max = declareParameter(node, "bounds.ds_max", 2.0);
  config.bounds.de_min = declareParameter(node, "bounds.de_min", 0.2);
  config.bounds.de_max = declareParameter(node, "bounds.de_max", 2.0);
  config.bounds.dt2_min = declareParameter(node, "bounds.dt2_min", 0.05);
  config.bounds.dt2_max_ratio = declareParameter(node, "bounds.dt2_max_ratio", 0.5);
  config.bounds.dt3_min = declareParameter(node, "bounds.dt3_min", 0.05);
  config.bounds.dt3_max_ratio = declareParameter(node, "bounds.dt3_max_ratio", 0.5);
  config.bounds.normal_offset_max =
    declareParameter(node, "bounds.normal_offset_max", 1.0);
  config.bounds.order_margin = declareParameter(node, "bounds.order_margin", 0.05);
  config.bounds.chord_sum_max_ratio =
    declareParameter(node, "bounds.chord_sum_max_ratio", 0.8);

  config.weights.length = declareParameter(node, "objective.weight_length", 0.6);
  config.weights.smoothness = declareParameter(node, "objective.weight_smooth", 0.4);
  config.weights.first_difference =
    declareParameter(node, "objective.weight_first_difference", 1.0);
  config.weights.second_difference =
    declareParameter(node, "objective.weight_second_difference", 100.0);
  config.weights.third_difference =
    declareParameter(node, "objective.weight_third_difference", 10.0);

  config.max_curvature = declareParameter(node, "constraints.max_curvature", 0.5);
  config.curvature_sample_count =
    declareParameter(node, "constraints.curvature_sample_count", 41);
  config.enforce_chord_progression =
    declareParameter(node, "constraints.enforce_chord_progression", true);
  config.chord_progress_margin =
    declareParameter(node, "constraints.chord_progress_margin", 0.01);
  config.enforce_midpoint_split =
    declareParameter(node, "constraints.enforce_midpoint_split", true);
  config.midpoint_split_margin =
    declareParameter(node, "constraints.midpoint_split_margin", 0.01);
  config.enforce_dt2_less_than_dt3 =
    declareParameter(node, "constraints.enforce_dt2_less_than_dt3", true);
  config.dt2_dt3_margin =
    declareParameter(node, "constraints.dt2_dt3_margin", 0.01);
  config.enforce_direct_control_points_for_heading =
    declareParameter(node, "constraints.enforce_direct_control_points_for_heading", true);
  config.enforce_endpoint_heading =
    declareParameter(node, "constraints.enforce_endpoint_heading", true);
  config.endpoint_heading_tolerance_deg =
    declareParameter(node, "constraints.endpoint_heading_tolerance_deg", 1.0);
  config.endpoint_tangent_min_length =
    declareParameter(node, "constraints.endpoint_tangent_min_length", 0.05);
  config.enforce_sampled_endpoint_heading =
    declareParameter(node, "constraints.enforce_sampled_endpoint_heading", true);
  config.sampled_endpoint_heading_tolerance_deg =
    declareParameter(node, "constraints.sampled_endpoint_heading_tolerance_deg", 1.0);
  config.reject_zero_normal_offsets =
    declareParameter(node, "constraints.reject_zero_normal_offsets", true);
  config.zero_normal_offset_epsilon =
    declareParameter(node, "constraints.zero_normal_offset_epsilon", 1e-9);
  config.grid.use_count = declareParameter(node, "grid.use_count", true);
  config.grid.dt2_count = declareParameter(node, "grid.dt2_count", 9);
  config.grid.dt3_count = declareParameter(node, "grid.dt3_count", 9);
  config.grid.dn_count = declareParameter(node, "grid.dn_count", 9);
  config.grid.include_reference_value =
    declareParameter(node, "grid.include_reference_value", false);
  config.grid.dt2_step = declareParameter(node, "grid.dt2_step", 0.25);
  config.grid.dt3_step = declareParameter(node, "grid.dt3_step", 0.25);
  config.grid.dn_step = declareParameter(node, "grid.dn_step", 0.25);
  config.grid.max_candidate_count =
    declareParameter(node, "grid.max_candidate_count", 5000000);
  config.grid.stop_on_first_feasible =
    declareParameter(node, "grid.stop_on_first_feasible", false);

  config.normal_relax.hermite_t1 =
    declareParameter(node, "normal_relax.hermite_t1", 1.0 / 5.0);
  config.normal_relax.hermite_t2 =
    declareParameter(node, "normal_relax.hermite_t2", 2.0 / 5.0);
  config.normal_relax.hermite_t3 =
    declareParameter(node, "normal_relax.hermite_t3", 3.0 / 5.0);
  config.normal_relax.hermite_t4 =
    declareParameter(node, "normal_relax.hermite_t4", 4.0 / 5.0);
  config.normal_relax.hermite_tangent_length_ratio =
    declareParameter(node, "normal_relax.hermite_tangent_length_ratio", 0.25);

  config.sample_step = declareParameter(node, "output.sample_step", 0.05);
  config.cubic_bspline_enabled =
    declareParameter(node, "cubic_bspline_progressive.enabled", true);
  config.cubic_bspline_param_mode =
    declareParameter(node, "cubic_bspline_progressive.param_mode", 1);
  config.cubic_bspline_basis_mode =
    declareParameter(node, "cubic_bspline_progressive.basis_mode", 3);
  config.cubic_bspline_control_point_method =
    declareParameter(node, "cubic_bspline_progressive.control_point_method", 0);
  const std::string output_csv_path =
    declareParameter<std::string>(node, "output.csv_path", "");

  control_point_gennerator::ControlPointGennerator generator(config);
  control_point_gennerator::ControlPointGenneratorResult result;
  RCLCPP_INFO(
    node->get_logger(),
    "normal_relax hermite_t1=%.6f hermite_t2=%.6f hermite_t3=%.6f "
    "hermite_t4=%.6f tangent_ratio=%.6f",
    config.normal_relax.hermite_t1,
    config.normal_relax.hermite_t2,
    config.normal_relax.hermite_t3,
    config.normal_relax.hermite_t4,
    config.normal_relax.hermite_tangent_length_ratio);
  // 产生控制点
  if (!generator.generate(start, goal, &result)) {
    RCLCPP_ERROR(node->get_logger(), "generation failed: %s", result.error_message.c_str());
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "variables ds=%.6f de=%.6f dt2=%.6f dn2=%.6f dt3=%.6f dn3=%.6f",
    result.variables[0],
    result.variables[1],
    result.variables[2],
    result.variables[3],
    result.variables[4],
    result.variables[5]);
  RCLCPP_INFO(
    node->get_logger(),
    "control_points=%zu samples=%zu max_abs_curvature=%.6f curvature_ok=%d",
    result.control_points.size(),
    result.sampled_points.size(),
    result.maximum_abs_curvature,
    result.curvature_constraint_satisfied);
  RCLCPP_INFO(
    node->get_logger(),
    "normal_relax evaluated=%d feasible=%d best_cost=%.6f "
    "L=%.6f S=%.6f L_norm=%.6f S_norm=%.6f",
    result.evaluated_candidate_count,
    result.feasible_candidate_count,
    result.best_cost,
    result.best_path_length,
    result.best_smoothness_cost,
    result.best_normalized_path_length,
    result.best_normalized_smoothness_cost);

  if (!writeCsv(output_csv_path, start, goal, config.max_curvature, result)) {
    RCLCPP_ERROR(node->get_logger(), "failed to write csv: %s", output_csv_path.c_str());
    rclcpp::shutdown();
    return 1;
  }
  if (!output_csv_path.empty()) {
    RCLCPP_INFO(node->get_logger(), "csv written to %s", output_csv_path.c_str());
  }

  rclcpp::shutdown();
  return 0;
}
