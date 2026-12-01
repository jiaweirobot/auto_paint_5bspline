#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace
{

double degToRad(double degrees)
{
  return degrees * M_PI / 180.0;
}

template<typename T>
T declareParameter(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  const T & default_value)
{
  return node->declare_parameter<T>(name, default_value);
}

bool writeCsv(
  const std::string & output_path,
  const hermite_quintic_bspline_osqp_generator::Pose2d & start,
  const hermite_quintic_bspline_osqp_generator::Pose2d & goal,
  const hermite_quintic_bspline_osqp_generator::GeneratorResult & result,
  const hermite_quintic_bspline_osqp_generator::GeneratorConfig & config)
{
  if (output_path.empty()) {
    return true;
  }
  const std::filesystem::path path(output_path);
  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream stream(output_path);
  if (!stream.is_open()) {
    return false;
  }

  stream << "type,index,name,value,x,y,u,yaw,curvature,curvature_rate,arc_length\n";
  stream << "pose,0,start,," << start.x << ',' << start.y << ",,"
         << start.yaw << ",,,\n";
  stream << "pose,1,goal,," << goal.x << ',' << goal.y << ",,"
         << goal.yaw << ",,,\n";
  for (std::size_t index = 0U; index < result.hermite_samples.size(); ++index) {
    const auto & point = result.hermite_samples[index];
    stream << "hermite," << index << ",,," << point.x() << ',' << point.y()
           << ",,,,,\n";
  }
  for (std::size_t index = 0U; index < result.control_points.size(); ++index) {
    const auto & point = result.control_points[index];
    stream << "control_point," << index << ",,," << point.x() << ','
           << point.y() << ",,,,,\n";
  }
  for (std::size_t index = 0U; index < result.sampled_path.size(); ++index) {
    const auto & point = result.sampled_path[index];
    stream << "sample," << index << ",,," << point.x << ',' << point.y << ','
           << point.u << ',' << point.yaw << ',' << point.curvature << ','
           << point.curvature_rate << ',' << point.arc_length << "\n";
  }
  stream << "metric,0,max_abs_curvature," << result.maximum_abs_curvature
         << ",,,,,\n";
  stream << "metric,1,max_abs_curvature_rate," << result.maximum_abs_curvature_rate
         << ",,,,,\n";
  stream << "metric,2,endpoint_constraints_satisfied,"
         << (result.endpoint_constraints_satisfied ? 1 : 0) << ",,,,,\n";
  stream << "metric,3,start_curvature," << result.start_curvature
         << ",,,,,\n";
  stream << "metric,4,goal_curvature," << result.goal_curvature
         << ",,,,,\n";
  stream << "metric,5,endpoint_zero_curvature_satisfied,"
         << (result.endpoint_zero_curvature_satisfied ? 1 : 0)
         << ",,,,,\n";
  stream << "metric,6,start_curvature_target,"
         << result.start_curvature_target << ",,,,,\n";
  stream << "metric,7,goal_curvature_target,"
         << result.goal_curvature_target << ",,,,,\n";
  stream << "metric,8,start_curvature_constraint_satisfied,"
         << (result.start_curvature_constraint_satisfied ? 1 : 0)
         << ",,,,,\n";
  stream << "metric,9,goal_curvature_constraint_satisfied,"
         << (result.goal_curvature_constraint_satisfied ? 1 : 0)
         << ",,,,,\n";
  stream << "metric,10,endpoint_curvature_constraint_satisfied,"
         << (result.endpoint_curvature_constraint_satisfied ? 1 : 0)
         << ",,,,,\n";
  stream << "metric,11,max_curvature_limit,"
         << result.max_curvature_limit << ",,,,,\n";
  stream << "metric,12,max_curvature_rate_limit,"
         << result.max_curvature_rate_limit << ",,,,,\n";
  stream << "metric,13,output_sample_step,"
         << config.output_sample_step << ",,,,,\n";
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>(
    "hermite_quintic_bspline_osqp_generator_demo");

  hermite_quintic_bspline_osqp_generator::Pose2d start;
  start.x = declareParameter(node, "start.x", 0.0);
  start.y = declareParameter(node, "start.y", 0.0);
  start.yaw = degToRad(declareParameter(node, "start.yaw_deg", 0.0));
  start.forward = declareParameter(node, "start.forward", true);

  hermite_quintic_bspline_osqp_generator::Pose2d goal;
  goal.x = declareParameter(node, "goal.x", 6.0);
  goal.y = declareParameter(node, "goal.y", 2.0);
  goal.yaw = degToRad(declareParameter(node, "goal.yaw_deg", 0.0));
  goal.forward = declareParameter(node, "goal.forward", true);

  hermite_quintic_bspline_osqp_generator::GeneratorConfig config;
  config.hermite.tangent_scale =
    declareParameter(node, "hermite.tangent_scale", 0.5);
  config.hermite.control_point_count =
    declareParameter(
      node, "hermite.control_point_count",
      hermite_quintic_bspline_osqp_generator::kDefaultControlPointCount);

  config.weights.reference =
    declareParameter(node, "objective.weight_reference", 0.0);
  config.weights.first_difference =
    declareParameter(node, "objective.weight_first_difference", 1.0);
  config.weights.second_difference =
    declareParameter(node, "objective.weight_second_difference", 100.0);
  config.weights.third_difference =
    declareParameter(node, "objective.weight_third_difference", 10.0);
  config.weights.regularization =
    declareParameter(node, "objective.regularization", 1.0e-8);

  config.constraints.max_curvature =
    declareParameter(node, "constraints.max_curvature", 0.5);
  config.constraints.max_curvature_rate =
    declareParameter(node, "constraints.max_curvature_rate", 1.0);
  config.constraints.enforce_start_curvature =
    declareParameter(
      node, "constraints.endpoint_curvature.start.enforce", true);
  config.constraints.start_curvature_target =
    declareParameter(
      node, "constraints.endpoint_curvature.start.target", 0.0);
  config.constraints.enforce_goal_curvature =
    declareParameter(
      node, "constraints.endpoint_curvature.goal.enforce", true);
  config.constraints.goal_curvature_target =
    declareParameter(
      node, "constraints.endpoint_curvature.goal.target", 0.0);
  config.constraints.curvature_sample_count =
    declareParameter(node, "constraints.curvature_sample_count", 81);
  config.constraints.position_constraint_sample_count =
    declareParameter(node, "constraints.position_constraint_sample_count", 41);
  config.constraints.position_corridor_margin =
    declareParameter(node, "constraints.position_corridor_margin", 0.5);
  config.constraints.max_sequential_convexification_iterations =
    declareParameter(
      node,
      "constraints.max_sequential_convexification_iterations",
      10);
  config.constraints.constraint_satisfaction_tolerance =
    declareParameter(
      node,
      "constraints.constraint_satisfaction_tolerance",
      0.02);
  config.constraints.endpoint_handle_min =
    declareParameter(node, "constraints.endpoint_handle_min", 1.0e-3);
  config.constraints.endpoint_handle_max =
    declareParameter(node, "constraints.endpoint_handle_max", 3.0);

  config.constraints.global_position_bounds.enabled =
    declareParameter(node, "constraints.position_bounds.enabled", false);
  config.constraints.global_position_bounds.x_min =
    declareParameter(node, "constraints.position_bounds.x_min", -1.0e6);
  config.constraints.global_position_bounds.x_max =
    declareParameter(node, "constraints.position_bounds.x_max", 1.0e6);
  config.constraints.global_position_bounds.y_min =
    declareParameter(node, "constraints.position_bounds.y_min", -1.0e6);
  config.constraints.global_position_bounds.y_max =
    declareParameter(node, "constraints.position_bounds.y_max", 1.0e6);

  config.osqp.max_iter = declareParameter(node, "osqp.max_iter", 4000);
  config.osqp.time_limit = declareParameter(node, "osqp.time_limit", 0.0);
  config.osqp.verbose = declareParameter(node, "osqp.verbose", false);
  config.osqp.scaled_termination =
    declareParameter(node, "osqp.scaled_termination", true);
  config.osqp.warm_start = declareParameter(node, "osqp.warm_start", true);
  config.osqp.eps_abs = declareParameter(node, "osqp.eps_abs", 1.0e-6);
  config.osqp.eps_rel = declareParameter(node, "osqp.eps_rel", 1.0e-6);
  config.output_sample_step =
    declareParameter(node, "output.sample_step", 0.05);
  const std::string output_csv_path =
    declareParameter<std::string>(node, "output.csv_path", "");

  hermite_quintic_bspline_osqp_generator::HermiteQuinticBsplineOsqpGenerator
    generator(config);
  hermite_quintic_bspline_osqp_generator::GeneratorResult result;
  if (!generator.generate(start, goal, &result)) {
    RCLCPP_ERROR(
      node->get_logger(), "generation failed: %s",
      result.error_message.c_str());
    if (!writeCsv(output_csv_path, start, goal, result, config)) {
      RCLCPP_ERROR(
        node->get_logger(), "failed to write failure csv: %s",
        output_csv_path.c_str());
    }
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "control_points=%zu samples=%zu output_sample_step=%.6f "
    "max_curvature=%.6f max_curvature_rate=%.6f "
    "start_curvature=%.6g (target=%.6g) "
    "goal_curvature=%.6g (target=%.6g)",
    result.control_points.size(),
    result.sampled_path.size(),
    config.output_sample_step,
    result.maximum_abs_curvature,
    result.maximum_abs_curvature_rate,
    result.start_curvature,
    result.start_curvature_target,
    result.goal_curvature,
    result.goal_curvature_target);
  if (!writeCsv(output_csv_path, start, goal, result, config)) {
    RCLCPP_ERROR(
      node->get_logger(), "failed to write csv: %s",
      output_csv_path.c_str());
    rclcpp::shutdown();
    return 1;
  }
  if (!output_csv_path.empty()) {
    RCLCPP_INFO(
      node->get_logger(), "csv written to %s", output_csv_path.c_str());
  }
  rclcpp::shutdown();
  return 0;
}
