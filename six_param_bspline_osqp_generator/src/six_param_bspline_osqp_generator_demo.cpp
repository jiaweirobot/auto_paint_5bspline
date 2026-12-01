#include "six_param_bspline_osqp_generator/six_param_bspline_osqp_generator.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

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
  const six_param_bspline_osqp_generator::Pose2d & start,
  const six_param_bspline_osqp_generator::Pose2d & goal,
  const six_param_bspline_osqp_generator::SixParamBsplineOsqpResult & result)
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

  stream << "type,index,name,value,x,y,u,yaw,curvature,arc_length\n";
  stream << "pose,0,start,,"
         << start.x << ',' << start.y << ",,"
         << start.yaw << ",,\n";
  stream << "pose,1,goal,,"
         << goal.x << ',' << goal.y << ",,"
         << goal.yaw << ",,\n";
  const std::array<std::string, 6> names{"ds", "de", "dt2", "dn2", "dt3", "dn3"};
  for (size_t index = 0U; index < names.size(); ++index) {
    stream << "variable," << index << ',' << names[index] << ','
           << result.variables[index] << ",,,,,,\n";
  }
  for (size_t index = 0U; index < result.control_points.size(); ++index) {
    const auto & point = result.control_points[index];
    stream << "control_point," << index << ",,,"
           << point.x() << ',' << point.y() << ",,,,\n";
  }
  for (size_t index = 0U; index < result.sampled_points.size(); ++index) {
    const auto & point = result.sampled_points[index];
    stream << "sample," << index << ",,,"
           << point.x << ',' << point.y << ','
           << point.u << ',' << point.yaw << ','
           << point.curvature << ',' << point.arc_length << '\n';
  }
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>(
    "six_param_bspline_osqp_generator_demo");

  six_param_bspline_osqp_generator::Pose2d start;
  start.x = declareParameter(node, "start.x", 0.0);
  start.y = declareParameter(node, "start.y", 0.0);
  start.yaw = degToRad(declareParameter(node, "start.yaw_deg", 0.0));
  start.forward = declareParameter(node, "start.forward", true);

  six_param_bspline_osqp_generator::Pose2d goal;
  goal.x = declareParameter(node, "goal.x", 6.0);
  goal.y = declareParameter(node, "goal.y", 2.0);
  goal.yaw = degToRad(declareParameter(node, "goal.yaw_deg", 0.0));
  goal.forward = declareParameter(node, "goal.forward", true);

  six_param_bspline_osqp_generator::SixParamBsplineOsqpGeneratorConfig config;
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

  config.weights.reference = declareParameter(node, "objective.weight_reference", 1.0);
  config.weights.first_difference =
    declareParameter(node, "objective.weight_first_difference", 1.0);
  config.weights.second_difference =
    declareParameter(node, "objective.weight_second_difference", 100.0);
  config.weights.third_difference =
    declareParameter(node, "objective.weight_third_difference", 10.0);
  config.weights.normal_offset =
    declareParameter(node, "objective.weight_normal_offset", 1.0);
  config.weights.regularization =
    declareParameter(node, "objective.regularization", 1e-8);

  config.max_curvature = declareParameter(node, "constraints.max_curvature", 0.5);
  config.curvature_sample_count =
    declareParameter(node, "constraints.curvature_sample_count", 41);
  config.max_sequential_convexification_iterations =
    declareParameter(node, "constraints.max_sequential_convexification_iterations", 5);
  config.sample_step = declareParameter(node, "output.sample_step", 0.05);
  config.cubic_bspline_enabled =
    declareParameter(node, "cubic_bspline_osqp.enabled", true);
  config.cubic_bspline_param_mode =
    declareParameter(node, "cubic_bspline_osqp.param_mode", 1);
  config.cubic_bspline_basis_mode =
    declareParameter(node, "cubic_bspline_osqp.basis_mode", 3);
  config.cubic_bspline_control_point_method =
    declareParameter(node, "cubic_bspline_osqp.control_point_method", 0);

  config.osqp_max_iter = declareParameter(node, "osqp.max_iter", 2000);
  config.osqp_time_limit = declareParameter(node, "osqp.time_limit", 0.0);
  config.osqp_verbose = declareParameter(node, "osqp.verbose", false);
  config.osqp_scaled_termination =
    declareParameter(node, "osqp.scaled_termination", true);
  config.osqp_warm_start = declareParameter(node, "osqp.warm_start", true);
  const std::string output_csv_path =
    declareParameter<std::string>(node, "output.csv_path", "");

  six_param_bspline_osqp_generator::SixParamBsplineOsqpGenerator generator(config);
  six_param_bspline_osqp_generator::SixParamBsplineOsqpResult result;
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

  if (!writeCsv(output_csv_path, start, goal, result)) {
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
