#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace
{

using hermite_quintic_bspline_osqp_generator::GeneratorConfig;
using hermite_quintic_bspline_osqp_generator::GeneratorResult;
using hermite_quintic_bspline_osqp_generator::HermiteQuinticBsplineOsqpGenerator;
using hermite_quintic_bspline_osqp_generator::Pose2d;

TEST(HermiteQuinticBsplineOsqpGenerator, GeneratesControlPointsWithHardEndpoints)
{
  GeneratorConfig config;
  config.hermite.control_point_count = 6;
  config.constraints.max_curvature = 2.0;
  config.constraints.max_curvature_rate = 20.0;
  config.constraints.position_corridor_margin = 1.0;

  Pose2d start;
  start.x = 0.0;
  start.y = 0.0;
  start.yaw = 0.0;

  Pose2d goal;
  goal.x = 6.0;
  goal.y = 2.0;
  goal.yaw = 0.0;

  HermiteQuinticBsplineOsqpGenerator generator(config);
  GeneratorResult result;
  ASSERT_TRUE(generator.generate(start, goal, &result)) << result.error_message;
  EXPECT_GE(result.hermite_samples.size(), 6U);
  EXPECT_EQ(result.hermite_samples.size(), result.control_points.size());
  EXPECT_TRUE(result.endpoint_constraints_satisfied);
  EXPECT_NEAR(result.control_points.front().x(), start.x, 1.0e-5);
  EXPECT_NEAR(result.control_points.front().y(), start.y, 1.0e-5);
  EXPECT_NEAR(result.control_points.back().x(), goal.x, 1.0e-5);
  EXPECT_NEAR(result.control_points.back().y(), goal.y, 1.0e-5);

  const auto start_handle = result.control_points[1] - result.control_points[0];
  const auto goal_handle =
    result.control_points[result.control_points.size() - 1U] -
    result.control_points[result.control_points.size() - 2U];
  EXPECT_NEAR(start_handle.y(), 0.0, 1.0e-5);
  EXPECT_NEAR(goal_handle.y(), 0.0, 1.0e-5);
  EXPECT_GT(start_handle.x(), 0.0);
  EXPECT_GT(goal_handle.x(), 0.0);
  EXPECT_NEAR(result.start_curvature, 0.0, 1.0e-5);
  EXPECT_NEAR(result.goal_curvature, 0.0, 1.0e-5);
  EXPECT_TRUE(result.endpoint_zero_curvature_satisfied);
  EXPECT_FALSE(result.sampled_path.empty());
  for (std::size_t index = 1U; index < result.sampled_path.size(); ++index) {
    const double spacing =
      result.sampled_path[index].arc_length -
      result.sampled_path[index - 1U].arc_length;
    EXPECT_LE(spacing, config.output_sample_step + 1.0e-6);
  }
}

TEST(HermiteQuinticBsplineOsqpGenerator, UsesConfiguredControlPointCount)
{
  GeneratorConfig config;
  config.hermite.control_point_count = 7;
  config.constraints.max_curvature = 3.0;
  config.constraints.max_curvature_rate = 20.0;
  config.constraints.position_corridor_margin = 0.5;

  Pose2d start;
  start.yaw = 0.0;
  Pose2d goal;
  goal.x = 1.6;
  goal.y = 1.6;
  goal.yaw = M_PI_2;

  HermiteQuinticBsplineOsqpGenerator generator(config);
  GeneratorResult result;
  ASSERT_TRUE(generator.generate(start, goal, &result)) << result.error_message;
  EXPECT_EQ(result.hermite_samples.size(), 7U);
  EXPECT_EQ(result.control_points.size(), 7U);
  EXPECT_EQ(result.control_points.size() + 6U, result.knot_vector.size());
  EXPECT_TRUE(result.endpoint_constraints_satisfied);
}

TEST(HermiteQuinticBsplineOsqpGenerator, UsesConfiguredEndpointCurvatureTargets)
{
  GeneratorConfig config;
  config.constraints.max_curvature = 0.5;
  config.constraints.max_curvature_rate = 2.0;
  config.constraints.position_corridor_margin = 0.5;
  config.constraints.enforce_start_curvature = true;
  config.constraints.start_curvature_target = 0.1;
  config.constraints.enforce_goal_curvature = true;
  config.constraints.goal_curvature_target = -0.1;
  config.constraints.max_sequential_convexification_iterations = 20;

  Pose2d start;
  start.yaw = 0.0;
  Pose2d goal;
  goal.x = 6.0;
  goal.y = 2.0;
  goal.yaw = 0.0;

  HermiteQuinticBsplineOsqpGenerator generator(config);
  GeneratorResult result;
  ASSERT_TRUE(generator.generate(start, goal, &result)) << result.error_message;
  EXPECT_NEAR(result.start_curvature_target, 0.1, 1.0e-12);
  EXPECT_NEAR(result.goal_curvature_target, -0.1, 1.0e-12);
  EXPECT_NEAR(result.start_curvature, 0.1, 1.0e-4);
  EXPECT_NEAR(result.goal_curvature, -0.1, 1.0e-4);
  EXPECT_TRUE(result.start_curvature_constraint_satisfied);
  EXPECT_TRUE(result.goal_curvature_constraint_satisfied);
  EXPECT_TRUE(result.endpoint_curvature_constraint_satisfied);
}

TEST(HermiteQuinticBsplineOsqpGenerator, CanReleaseEndpointCurvatureConstraints)
{
  GeneratorConfig config;
  config.constraints.max_curvature = 1.0;
  config.constraints.max_curvature_rate = 20.0;
  config.constraints.position_corridor_margin = 1.0;
  config.constraints.enforce_start_curvature = false;
  config.constraints.enforce_goal_curvature = false;

  Pose2d start;
  start.yaw = 0.0;
  Pose2d goal;
  goal.x = 6.0;
  goal.y = 2.0;
  goal.yaw = 0.0;

  HermiteQuinticBsplineOsqpGenerator generator(config);
  GeneratorResult result;
  ASSERT_TRUE(generator.generate(start, goal, &result)) << result.error_message;
  EXPECT_TRUE(result.start_curvature_constraint_satisfied);
  EXPECT_TRUE(result.goal_curvature_constraint_satisfied);
  EXPECT_TRUE(result.endpoint_curvature_constraint_satisfied);
  EXPECT_GT(std::abs(result.start_curvature), 1.0e-3);
  EXPECT_GT(std::abs(result.goal_curvature), 1.0e-3);
}

TEST(HermiteQuinticBsplineOsqpGenerator, CurvatureRateMatchesAnalyticFormula)
{
  using hermite_quintic_bspline_osqp_generator::curvatureFromState;
  using hermite_quintic_bspline_osqp_generator::curvatureRateFromState;
  using hermite_quintic_bspline_osqp_generator::evaluateQuinticBspline;
  using hermite_quintic_bspline_osqp_generator::makeUniformClampedKnotVector;

  const std::vector<Eigen::Vector2d> control_points{
    {0.0, 0.0}, {2.0, 0.5}, {4.0, 2.5}, {5.0, 4.0}, {7.0, 3.0}, {8.0, 1.0}};
  const auto knots = makeUniformClampedKnotVector(6);
  const double u = 0.43;
  const double parameter = u;
  const double delta = 1.0e-5;
  const auto state = evaluateQuinticBspline(
    control_points, knots, parameter);
  const auto left = evaluateQuinticBspline(
    control_points, knots, parameter - delta);
  const auto right = evaluateQuinticBspline(
    control_points, knots, parameter + delta);
  const double speed = std::hypot(state.dx, state.dy);
  const double numerical_rate =
    (curvatureFromState(right) - curvatureFromState(left)) /
    (2.0 * delta * speed);
  EXPECT_NEAR(
    curvatureRateFromState(state), numerical_rate, 1.0e-5);
}

TEST(HermiteQuinticBsplineOsqpGenerator, RejectsInvalidConfiguration)
{
  GeneratorConfig config;
  config.constraints.max_curvature = 0.37;
  config.constraints.max_curvature_rate = 1.7;
  config.constraints.position_corridor_margin = -1.0;
  HermiteQuinticBsplineOsqpGenerator generator(config);
  Pose2d start;
  Pose2d goal;
  goal.x = 1.0;
  GeneratorResult result;
  EXPECT_FALSE(generator.generate(start, goal, &result));
  EXPECT_FALSE(result.error_message.empty());
  EXPECT_DOUBLE_EQ(result.max_curvature_limit, 0.37);
  EXPECT_DOUBLE_EQ(result.max_curvature_rate_limit, 1.7);
}

}  // namespace
