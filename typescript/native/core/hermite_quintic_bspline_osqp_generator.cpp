#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>
#include <stdexcept>
#include "../diagnostics.hpp"

#include "osqp/osqp.h"

namespace hermite_quintic_bspline_osqp_generator
{

namespace
{

using VariableVector = Eigen::VectorXd;
using VariableMatrix = Eigen::MatrixXd;
using VariableRow = Eigen::RowVectorXd;

constexpr double kEpsilon = 1.0e-12;
constexpr double kEndpointTolerance = 1.0e-4;
constexpr double kHardConstraintCheckTolerance = 1.0e-5;
constexpr double kNonzeroEndpointCurvatureTolerance = 1.0e-9;

struct LinearConstraint
{
  VariableRow coefficients;
  double lower{-OSQP_INFTY};
  double upper{OSQP_INFTY};
};

struct ProblemContext
{
  Pose2d start;
  Pose2d goal;
  double tangent_scale{0.5};
  int control_point_count{kMinimumControlPointCount};
  std::vector<Eigen::Vector2d> hermite_samples;
  std::vector<double> knots;
};

struct LinearizationPoint
{
  double u{0.0};
  double x{0.0};
  double y{0.0};
  double curvature{0.0};
  VariableRow curvature_gradient;
  double curvature_rate{0.0};
  VariableRow curvature_rate_gradient;
};

Eigen::Vector2d cubicHermitePoint(
  const Pose2d & start,
  const Pose2d & goal,
  double tangent_scale,
  double t)
{
  const double clamped_t = std::clamp(t, 0.0, 1.0);
  const Eigen::Vector2d start_position = start.position();
  const Eigen::Vector2d goal_position = goal.position();
  const double chord_length = (goal_position - start_position).norm();
  const double derivative_scale =
    std::max(0.0, tangent_scale) * chord_length;
  const Eigen::Vector2d start_derivative = derivative_scale * start.tangent();
  const Eigen::Vector2d goal_derivative = derivative_scale * goal.tangent();
  const double t2 = clamped_t * clamped_t;
  const double t3 = t2 * clamped_t;
  const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
  const double h10 = t3 - 2.0 * t2 + clamped_t;
  const double h01 = -2.0 * t3 + 3.0 * t2;
  const double h11 = t3 - t2;
  return h00 * start_position + h10 * start_derivative +
         h01 * goal_position + h11 * goal_derivative;
}

std::vector<Eigen::Vector2d> cubicHermiteSamples(
  const Pose2d & start,
  const Pose2d & goal,
  double tangent_scale,
  int sample_count)
{
  const std::size_t count = static_cast<std::size_t>(
    std::max(sample_count, kMinimumControlPointCount));
  std::vector<Eigen::Vector2d> samples(count);
  for (std::size_t index = 0U; index < count; ++index) {
    const double t =
      static_cast<double>(index) / static_cast<double>(count - 1U);
    samples[index] = cubicHermitePoint(start, goal, tangent_scale, t);
  }
  samples.front() = start.position();
  samples.back() = goal.position();
  return samples;
}

VariableVector flattenControlPoints(
  const std::vector<Eigen::Vector2d> & points)
{
  VariableVector variables(static_cast<Eigen::Index>(2U * points.size()));
  for (std::size_t index = 0U; index < points.size(); ++index) {
    variables[static_cast<Eigen::Index>(2U * index)] = points[index].x();
    variables[static_cast<Eigen::Index>(2U * index + 1U)] = points[index].y();
  }
  return variables;
}

std::vector<Eigen::Vector2d> unpackControlPoints(
  const VariableVector & variables)
{
  if (variables.size() % 2 != 0) {
    return {};
  }
  const std::size_t point_count =
    static_cast<std::size_t>(variables.size() / 2);
  std::vector<Eigen::Vector2d> points(point_count);
  for (std::size_t index = 0U; index < point_count; ++index) {
    points[index] = Eigen::Vector2d(
      variables[static_cast<Eigen::Index>(2U * index)],
      variables[static_cast<Eigen::Index>(2U * index + 1U)]);
  }
  return points;
}

std::vector<Eigen::Vector2d> controlPointVector(
  const VariableVector & variables)
{
  return unpackControlPoints(variables);
}

double parameterForUnitInterval(
  const std::vector<double> & knots,
  double u)
{
  const std::size_t end_index =
    knots.size() - static_cast<std::size_t>(kQuinticDegree) - 1U;
  const double start = knots[static_cast<std::size_t>(kQuinticDegree)];
  const double end = knots[end_index];
  const double parameter = start + std::clamp(u, 0.0, 1.0) * (end - start);
  if (parameter >= end - kEpsilon) {
    return std::nextafter(
      end, -std::numeric_limits<double>::infinity());
  }
  return parameter;
}

void addRow(
  const VariableRow & coefficients,
  double lower,
  double upper,
  std::vector<LinearConstraint> * rows)
{
  if (lower > upper) {
    throw std::runtime_error("empty constraint interval (corridor/workspace intersection)");
  }
  LinearConstraint row;
  row.coefficients = coefficients;
  row.lower = lower;
  row.upper = upper;
  rows->push_back(row);
}

void addEndpointConstraints(
  const ProblemContext & context,
  const GeneratorConfig & config,
  std::vector<LinearConstraint> * rows)
{
  const Eigen::Vector2d start_tangent = context.start.tangent();
  const Eigen::Vector2d goal_tangent = context.goal.tangent();
  const double handle_min = std::max(
    config.constraints.endpoint_handle_min, 1.0e-6);
  const double handle_max = std::max(
    handle_min, config.constraints.endpoint_handle_max);

  const int variable_count = 2 * context.control_point_count;
  const int goal_index = variable_count - 2;
  VariableRow start_x = VariableRow::Zero(variable_count);
  start_x[0] = 1.0;
  addRow(start_x, context.start.x, context.start.x, rows);
  VariableRow start_y = VariableRow::Zero(variable_count);
  start_y[1] = 1.0;
  addRow(start_y, context.start.y, context.start.y, rows);

  VariableRow goal_x = VariableRow::Zero(variable_count);
  goal_x[goal_index] = 1.0;
  addRow(goal_x, context.goal.x, context.goal.x, rows);
  VariableRow goal_y = VariableRow::Zero(variable_count);
  goal_y[goal_index + 1] = 1.0;
  addRow(goal_y, context.goal.y, context.goal.y, rows);

  const Eigen::Vector2d start_normal(
    -start_tangent.y(), start_tangent.x());
  const Eigen::Vector2d goal_normal(
    -goal_tangent.y(), goal_tangent.x());

  // P1 - P0 must be parallel to the start heading.
  VariableRow start_heading = VariableRow::Zero(variable_count);
  start_heading[2] = start_normal.x();
  start_heading[3] = start_normal.y();
  start_heading[0] = -start_normal.x();
  start_heading[1] = -start_normal.y();
  addRow(start_heading, 0.0, 0.0, rows);

  // (P1 - P0) dot T_start must be positive and bounded.
  VariableRow start_handle = VariableRow::Zero(variable_count);
  start_handle[2] = start_tangent.x();
  start_handle[3] = start_tangent.y();
  start_handle[0] = -start_tangent.x();
  start_handle[1] = -start_tangent.y();
  addRow(start_handle, handle_min, handle_max, rows);

  // P(N-1) - P(N-2) must be parallel to the goal heading.
  VariableRow goal_heading = VariableRow::Zero(variable_count);
  goal_heading[goal_index] = goal_normal.x();
  goal_heading[goal_index + 1] = goal_normal.y();
  goal_heading[goal_index - 2] = -goal_normal.x();
  goal_heading[goal_index - 1] = -goal_normal.y();
  addRow(goal_heading, 0.0, 0.0, rows);

  // (P(N-1) - P(N-2)) dot T_goal must be positive and bounded.
  VariableRow goal_handle = VariableRow::Zero(variable_count);
  goal_handle[goal_index] = goal_tangent.x();
  goal_handle[goal_index + 1] = goal_tangent.y();
  goal_handle[goal_index - 2] = -goal_tangent.x();
  goal_handle[goal_index - 1] = -goal_tangent.y();
  addRow(goal_handle, handle_min, handle_max, rows);

  // For a clamped quintic B-spline, C'(0) is parallel to P1-P0 and
  // C''(0) is parallel to P2-2*P1+P0. The endpoint heading constraints make
  // P1-P0 tangent to the requested heading, so kappa(0)=0 is equivalent to
  // n_start . (P2-P1) = 0. The end uses the corresponding P(N-2)-P(N-3)
  // collinearity. Nonzero endpoint curvature targets are added in
  // appendCurvatureConstraints as SCP-linearized equality constraints.
  const bool enforce_start_zero_curvature =
    config.constraints.enforce_start_curvature &&
    std::abs(config.constraints.start_curvature_target) <=
    kNonzeroEndpointCurvatureTolerance;
  const bool enforce_goal_zero_curvature =
    config.constraints.enforce_goal_curvature &&
    std::abs(config.constraints.goal_curvature_target) <=
    kNonzeroEndpointCurvatureTolerance;

  if (enforce_start_zero_curvature) {
    VariableRow start_zero_curvature = VariableRow::Zero(variable_count);
    start_zero_curvature[4] = start_normal.x();
    start_zero_curvature[5] = start_normal.y();
    start_zero_curvature[2] = -start_normal.x();
    start_zero_curvature[3] = -start_normal.y();
    addRow(start_zero_curvature, 0.0, 0.0, rows);
  }

  if (enforce_goal_zero_curvature) {
    VariableRow goal_zero_curvature = VariableRow::Zero(variable_count);
    goal_zero_curvature[goal_index - 2] = goal_normal.x();
    goal_zero_curvature[goal_index - 1] = goal_normal.y();
    goal_zero_curvature[goal_index - 4] = -goal_normal.x();
    goal_zero_curvature[goal_index - 3] = -goal_normal.y();
    addRow(goal_zero_curvature, 0.0, 0.0, rows);
  }
}

void addPositionConstraints(
  const ProblemContext & context,
  const GeneratorConfig & config,
  std::vector<LinearConstraint> * rows)
{
  const double margin = std::max(
    0.0, config.constraints.position_corridor_margin);
  const int sample_count = std::max(
    2, config.constraints.position_constraint_sample_count);
  for (int sample_index = 0; sample_index < sample_count; ++sample_index) {
    const double u =
      static_cast<double>(sample_index) /
      static_cast<double>(sample_count - 1);
    const Eigen::Vector2d reference = cubicHermitePoint(
      context.start, context.goal, context.tangent_scale, u);
    const double parameter = parameterForUnitInterval(context.knots, u);
    VariableRow x_row = VariableRow::Zero(2 * context.control_point_count);
    VariableRow y_row = VariableRow::Zero(2 * context.control_point_count);
    for (int point_index = 0; point_index < context.control_point_count; ++point_index) {
      const double value = basis(
        point_index, kQuinticDegree, parameter, context.knots);
      x_row[2 * point_index] = value;
      y_row[2 * point_index + 1] = value;
    }
    double x_lower = reference.x() - margin;
    double x_upper = reference.x() + margin;
    double y_lower = reference.y() - margin;
    double y_upper = reference.y() + margin;
    if (config.constraints.global_position_bounds.enabled) {
      x_lower = std::max(
        x_lower, config.constraints.global_position_bounds.x_min);
      x_upper = std::min(
        x_upper, config.constraints.global_position_bounds.x_max);
      y_lower = std::max(
        y_lower, config.constraints.global_position_bounds.y_min);
      y_upper = std::min(
        y_upper, config.constraints.global_position_bounds.y_max);
    }
    addRow(x_row, x_lower, x_upper, rows);
    addRow(y_row, y_lower, y_upper, rows);
  }
}

void addDifferenceTerm(
  const std::vector<double> & coefficients,
  double weight,
  VariableMatrix * hessian)
{
  if (weight <= 0.0) {
    return;
  }
  for (int axis = 0; axis < 2; ++axis) {
    VariableRow row = VariableRow::Zero(
      static_cast<Eigen::Index>(2U * coefficients.size()));
    const int point_count = static_cast<int>(coefficients.size());
    for (int index = 0; index < point_count; ++index) {
      row[2 * index + axis] = coefficients[static_cast<std::size_t>(index)];
    }
    *hessian += weight * row.transpose() * row;
  }
}

void buildObjective(
  const ProblemContext & context,
  const GeneratorConfig & config,
  VariableMatrix * hessian,
  VariableVector * gradient)
{
  *hessian = VariableMatrix::Zero(
    static_cast<Eigen::Index>(2 * context.control_point_count),
    static_cast<Eigen::Index>(2 * context.control_point_count));
  *gradient = VariableVector::Zero(
    static_cast<Eigen::Index>(2 * context.control_point_count));

  const int control_point_count =
    static_cast<int>(context.hermite_samples.size());
  for (int index = 0; index < control_point_count; ++index) {
    const Eigen::Vector2d reference =
      context.hermite_samples[static_cast<std::size_t>(index)];
    for (int axis = 0; axis < 2; ++axis) {
      const int variable_index = 2 * index + axis;
      (*hessian)(variable_index, variable_index) +=
        config.weights.reference;
      (*gradient)[variable_index] -=
        config.weights.reference * reference[axis];
    }
  }

  for (int index = 0; index + 1 < control_point_count; ++index) {
    std::vector<double> coefficients(
      static_cast<std::size_t>(control_point_count), 0.0);
    coefficients[static_cast<std::size_t>(index)] = -1.0;
    coefficients[static_cast<std::size_t>(index + 1)] = 1.0;
    addDifferenceTerm(
      coefficients, config.weights.first_difference, hessian);
  }
  for (int index = 1; index + 1 < control_point_count; ++index) {
    std::vector<double> coefficients(
      static_cast<std::size_t>(control_point_count), 0.0);
    coefficients[static_cast<std::size_t>(index - 1)] = 1.0;
    coefficients[static_cast<std::size_t>(index)] = -2.0;
    coefficients[static_cast<std::size_t>(index + 1)] = 1.0;
    addDifferenceTerm(
      coefficients, config.weights.second_difference, hessian);
  }
  for (int index = 0; index + 3 < control_point_count; ++index) {
    std::vector<double> coefficients(
      static_cast<std::size_t>(control_point_count), 0.0);
    coefficients[static_cast<std::size_t>(index)] = -1.0;
    coefficients[static_cast<std::size_t>(index + 1)] = 3.0;
    coefficients[static_cast<std::size_t>(index + 2)] = -3.0;
    coefficients[static_cast<std::size_t>(index + 3)] = 1.0;
    addDifferenceTerm(
      coefficients, config.weights.third_difference, hessian);
  }

  for (Eigen::Index index = 0; index < hessian->rows(); ++index) {
    (*hessian)(index, index) += config.weights.regularization;
  }
}

double curvatureGradientComponent(
  const QuinticBsplineState & state,
  double basis_first,
  double basis_second,
  int axis)
{
  Eigen::Vector2d first_gradient = Eigen::Vector2d::Zero();
  Eigen::Vector2d second_gradient = Eigen::Vector2d::Zero();
  first_gradient[axis] = basis_first;
  second_gradient[axis] = basis_second;

  const double speed_squared =
    state.dx * state.dx + state.dy * state.dy;
  if (speed_squared <= kEpsilon) {
    return 0.0;
  }
  const double numerator = state.dx * state.ddy - state.dy * state.ddx;
  const double numerator_gradient =
    first_gradient.x() * state.ddy +
    state.dx * second_gradient.y() -
    first_gradient.y() * state.ddx -
    state.dy * second_gradient.x();
  const double speed_dot_gradient =
    state.dx * first_gradient.x() + state.dy * first_gradient.y();
  return
    numerator_gradient / std::pow(speed_squared, 1.5) -
    3.0 * numerator * speed_dot_gradient /
    std::pow(speed_squared, 2.5);
}

double cross2d(const Eigen::Vector2d & left, const Eigen::Vector2d & right)
{
  return left.x() * right.y() - left.y() * right.x();
}

double curvatureRateGradientComponent(
  const QuinticBsplineState & state,
  double basis_first,
  double basis_second,
  double basis_third,
  int axis)
{
  const Eigen::Vector2d velocity(state.dx, state.dy);
  const Eigen::Vector2d acceleration(state.ddx, state.ddy);
  const Eigen::Vector2d jerk(state.dddx, state.dddy);
  const double speed_squared = velocity.squaredNorm();
  if (speed_squared <= kEpsilon) {
    return 0.0;
  }

  Eigen::Vector2d velocity_gradient = Eigen::Vector2d::Zero();
  Eigen::Vector2d acceleration_gradient = Eigen::Vector2d::Zero();
  Eigen::Vector2d jerk_gradient = Eigen::Vector2d::Zero();
  velocity_gradient[axis] = basis_first;
  acceleration_gradient[axis] = basis_second;
  jerk_gradient[axis] = basis_third;

  const double velocity_cross_jerk = cross2d(velocity, jerk);
  const double velocity_cross_acceleration =
    cross2d(velocity, acceleration);
  const double velocity_dot_acceleration =
    velocity.dot(acceleration);

  const double speed_squared_gradient =
    2.0 * velocity.dot(velocity_gradient);
  const double velocity_cross_jerk_gradient =
    cross2d(velocity_gradient, jerk) +
    cross2d(velocity, jerk_gradient);
  const double velocity_cross_acceleration_gradient =
    cross2d(velocity_gradient, acceleration) +
    cross2d(velocity, acceleration_gradient);
  const double velocity_dot_acceleration_gradient =
    velocity_gradient.dot(acceleration) +
    velocity.dot(acceleration_gradient);

  const double q2 = speed_squared * speed_squared;
  const double q3 = q2 * speed_squared;
  const double q4 = q3 * speed_squared;
  return
    velocity_cross_jerk_gradient / q2 -
    2.0 * velocity_cross_jerk * speed_squared_gradient / q3 -
    3.0 * (
    velocity_cross_acceleration_gradient * velocity_dot_acceleration +
    velocity_cross_acceleration * velocity_dot_acceleration_gradient) / q3 +
    9.0 * velocity_cross_acceleration * velocity_dot_acceleration *
    speed_squared_gradient / q4;
}

LinearizationPoint evaluateLinearizationPoint(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double u)
{
  LinearizationPoint point;
  point.u = u;
  const double parameter = parameterForUnitInterval(knots, u);
  QuinticBsplineState state;
  const std::size_t point_count = control_points.size();
  std::vector<double> values(point_count, 0.0);
  std::vector<double> first_derivatives(point_count, 0.0);
  std::vector<double> second_derivatives(point_count, 0.0);
  std::vector<double> third_derivatives(point_count, 0.0);
  for (std::size_t point_index = 0U; point_index < point_count; ++point_index) {
    values[point_index] = basis(
      static_cast<int>(point_index), kQuinticDegree, parameter, knots);
    first_derivatives[point_index] = derivativeBasis(
      static_cast<int>(point_index), kQuinticDegree, 1, parameter, knots);
    second_derivatives[point_index] = derivativeBasis(
      static_cast<int>(point_index), kQuinticDegree, 2, parameter, knots);
    third_derivatives[point_index] = derivativeBasis(
      static_cast<int>(point_index), kQuinticDegree, 3, parameter, knots);
    const Eigen::Vector2d & control_point = control_points[point_index];
    state.x += values[point_index] * control_point.x();
    state.y += values[point_index] * control_point.y();
    state.dx += first_derivatives[point_index] * control_point.x();
    state.dy += first_derivatives[point_index] * control_point.y();
    state.ddx += second_derivatives[point_index] * control_point.x();
    state.ddy += second_derivatives[point_index] * control_point.y();
    state.dddx += third_derivatives[point_index] * control_point.x();
    state.dddy += third_derivatives[point_index] * control_point.y();
  }
  point.curvature_gradient = VariableRow::Zero(
    static_cast<Eigen::Index>(2U * point_count));
  point.curvature_rate_gradient = VariableRow::Zero(
    static_cast<Eigen::Index>(2U * point_count));
  for (std::size_t point_index = 0U; point_index < point_count; ++point_index) {
    const Eigen::Index x_index = static_cast<Eigen::Index>(2U * point_index);
    const Eigen::Index y_index = x_index + 1;
    point.curvature_gradient[x_index] =
      curvatureGradientComponent(
      state, first_derivatives[point_index],
      second_derivatives[point_index], 0);
    point.curvature_gradient[y_index] =
      curvatureGradientComponent(
      state, first_derivatives[point_index],
      second_derivatives[point_index], 1);
    point.curvature_rate_gradient[x_index] =
      curvatureRateGradientComponent(
      state, first_derivatives[point_index],
      second_derivatives[point_index], third_derivatives[point_index], 0);
    point.curvature_rate_gradient[y_index] =
      curvatureRateGradientComponent(
      state, first_derivatives[point_index],
      second_derivatives[point_index], third_derivatives[point_index], 1);
  }
  point.x = state.x;
  point.y = state.y;
  point.curvature = curvatureFromState(state);
  point.curvature_rate = curvatureRateFromState(state);
  return point;
}

void appendCurvatureConstraints(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  const VariableVector & current,
  const GeneratorConfig & config,
  std::vector<LinearConstraint> * rows)
{
  const int sample_count = std::max(
    9, config.constraints.curvature_sample_count);
  std::vector<LinearizationPoint> points;
  points.reserve(static_cast<std::size_t>(sample_count));
  for (int index = 0; index < sample_count; ++index) {
    const double u =
      static_cast<double>(index) /
      static_cast<double>(sample_count - 1);
    points.push_back(evaluateLinearizationPoint(control_points, knots, u));
  }

  if (config.constraints.max_curvature > 0.0) {
    const double limit = config.constraints.max_curvature;
    for (const auto & point : points) {
      const double gradient_dot_current =
        point.curvature_gradient.dot(current);
      addRow(
        point.curvature_gradient,
        -limit - point.curvature + gradient_dot_current,
        limit - point.curvature + gradient_dot_current,
        rows);
    }
  }

  if (config.constraints.max_curvature_rate > 0.0) {
    const double limit = config.constraints.max_curvature_rate;
    for (const auto & point : points) {
      const double gradient_dot_current =
        point.curvature_rate_gradient.dot(current);
      addRow(
        point.curvature_rate_gradient,
        -limit - point.curvature_rate + gradient_dot_current,
        limit - point.curvature_rate + gradient_dot_current,
        rows);
    }
  }

  // Nonzero endpoint curvature targets are nonlinear. At a zero target the
  // exact linear endpoint constraints above are used instead.
  const auto add_endpoint_curvature_target = [&](
    const LinearizationPoint & point, double target) {
      if (std::abs(target) <= kNonzeroEndpointCurvatureTolerance) {
        return;
      }
      const double gradient_dot_current =
        point.curvature_gradient.dot(current);
      const double equality_rhs =
        target - point.curvature + gradient_dot_current;
      addRow(point.curvature_gradient, equality_rhs, equality_rhs, rows);
    };
  if (config.constraints.enforce_start_curvature) {
    add_endpoint_curvature_target(
      points.front(), config.constraints.start_curvature_target);
  }
  if (config.constraints.enforce_goal_curvature) {
    add_endpoint_curvature_target(
      points.back(), config.constraints.goal_curvature_target);
  }
}

bool solveOsqp(
  const VariableMatrix & hessian,
  const VariableVector & gradient,
  const std::vector<LinearConstraint> & rows,
  const VariableVector & warm_start,
  const OsqpConfig & config,
  VariableVector * solution,
  int * iterations,
  std::string * error_message)
{
  const int variable_count = static_cast<int>(hessian.rows());
  std::vector<c_float> p_data;
  std::vector<c_int> p_indices;
  std::vector<c_int> p_indptr;
  int nonzero = 0;
  for (int column = 0; column < variable_count; ++column) {
    p_indptr.push_back(nonzero);
    for (int row = 0; row <= column; ++row) {
      const double value = 2.0 * hessian(row, column);
      if (std::abs(value) <= kEpsilon) {
        continue;
      }
      p_data.push_back(static_cast<c_float>(value));
      p_indices.push_back(row);
      ++nonzero;
    }
  }
  p_indptr.push_back(nonzero);

  std::vector<c_float> a_data;
  std::vector<c_int> a_indices;
  std::vector<c_int> a_indptr;
  nonzero = 0;
  for (int column = 0; column < variable_count; ++column) {
    a_indptr.push_back(nonzero);
    for (int row_index = 0;
         row_index < static_cast<int>(rows.size()); ++row_index) {
      const double value =
        rows[static_cast<std::size_t>(row_index)].coefficients[column];
      if (std::abs(value) <= kEpsilon) {
        continue;
      }
      a_data.push_back(static_cast<c_float>(value));
      a_indices.push_back(row_index);
      ++nonzero;
    }
  }
  a_indptr.push_back(nonzero);

  std::vector<c_float> q(static_cast<std::size_t>(variable_count), 0.0F);
  for (int index = 0; index < variable_count; ++index) {
    // OSQP minimizes 0.5 * x^T P x + q^T x, while the assembled
    // objective is ||A*x+b||^2 = x^T H x + 2*g^T x + const.
    // Therefore P = 2H and q = 2g.
    q[static_cast<std::size_t>(index)] =
      static_cast<c_float>(2.0 * gradient[index]);
  }
  std::vector<c_float> lower(rows.size(), 0.0F);
  std::vector<c_float> upper(rows.size(), 0.0F);
  for (std::size_t index = 0U; index < rows.size(); ++index) {
    lower[index] = static_cast<c_float>(rows[index].lower);
    upper[index] = static_cast<c_float>(rows[index].upper);
  }

  OSQPData * data = reinterpret_cast<OSQPData *>(
    c_malloc(sizeof(OSQPData)));
  OSQPSettings * settings = reinterpret_cast<OSQPSettings *>(
    c_malloc(sizeof(OSQPSettings)));
  if (data == nullptr || settings == nullptr) {
    c_free(data);
    c_free(settings);
    if (error_message != nullptr) {
      *error_message = "failed to allocate OSQP data";
    }
    return false;
  }

  data->n = static_cast<c_int>(variable_count);
  data->m = static_cast<c_int>(rows.size());
  data->P = csc_matrix(
    data->n, data->n,
    static_cast<c_int>(p_data.size()),
    p_data.data(), p_indices.data(), p_indptr.data());
  data->q = q.data();
  data->A = csc_matrix(
    data->m, data->n,
    static_cast<c_int>(a_data.size()),
    a_data.data(), a_indices.data(), a_indptr.data());
  data->l = lower.data();
  data->u = upper.data();

  osqp_set_default_settings(settings);
  settings->max_iter = config.max_iter;
  settings->time_limit = config.time_limit;
  settings->verbose = config.verbose;
  settings->scaled_termination = config.scaled_termination;
  settings->warm_start = config.warm_start;
  settings->eps_abs = config.eps_abs;
  settings->eps_rel = config.eps_rel;
  settings->polish = true;

  OSQPWorkspace * workspace = nullptr;
  if (osqp_setup(&workspace, data, settings) != 0 || workspace == nullptr) {
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);
    if (error_message != nullptr) {
      *error_message = "failed to initialize OSQP";
    }
    return false;
  }

  if (config.warm_start) {
    std::vector<c_float> warm(
      static_cast<std::size_t>(variable_count), 0.0F);
    for (int index = 0; index < variable_count; ++index) {
      warm[static_cast<std::size_t>(index)] =
        static_cast<c_float>(warm_start[index]);
    }
    osqp_warm_start_x(workspace, warm.data());
  }

  osqp_solve(workspace);
  const int status = workspace->info->status_val;
  port_diagnostics::trace.push_back({status, static_cast<int>(workspace->info->iter), workspace->info->obj_val, workspace->info->pri_res, workspace->info->dua_res});
  if (iterations != nullptr) {
    *iterations = static_cast<int>(workspace->info->iter);
  }
  if (status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE) {
    if (error_message != nullptr) {
      *error_message = "OSQP failed: ";
      *error_message += workspace->info->status;
    }
    osqp_cleanup(workspace);
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);
    return false;
  }

  for (int index = 0; index < variable_count; ++index) {
    (*solution)[index] = workspace->solution->x[index];
  }
  osqp_cleanup(workspace);
  c_free(data->A);
  c_free(data->P);
  c_free(data);
  c_free(settings);
  return true;
}

bool endpointsSatisfied(
  const std::vector<Eigen::Vector2d> & points,
  const Pose2d & start,
  const Pose2d & goal)
{
  if (points.size() < 2U ||
      (points.front() - start.position()).norm() > kEndpointTolerance ||
      (points.back() - goal.position()).norm() > kEndpointTolerance) {
    return false;
  }
  const Eigen::Vector2d start_tangent = start.tangent();
  const Eigen::Vector2d goal_tangent = goal.tangent();
  const Eigen::Vector2d start_handle = points[1] - points[0];
  const Eigen::Vector2d goal_handle = points[points.size() - 1U] - points[points.size() - 2U];
  const double start_cross =
    start_handle.x() * start_tangent.y() -
    start_handle.y() * start_tangent.x();
  const double goal_cross =
    goal_handle.x() * goal_tangent.y() -
    goal_handle.y() * goal_tangent.x();
  return std::abs(start_cross) <= kHardConstraintCheckTolerance &&
         std::abs(goal_cross) <= kHardConstraintCheckTolerance &&
         start_handle.dot(start_tangent) > 0.0 &&
         goal_handle.dot(goal_tangent) > 0.0;
}

bool endpointCurvatureSatisfied(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  const ConstraintConfig & constraints)
{
  const double start_parameter =
    knots[static_cast<std::size_t>(kQuinticDegree)];
  const double goal_parameter =
    knots[control_points.size()];
  const double start_curvature = curvatureFromState(
    evaluateQuinticBspline(control_points, knots, start_parameter));
  const double goal_curvature = curvatureFromState(
    evaluateQuinticBspline(control_points, knots, goal_parameter));
  const bool start_ok =
    !constraints.enforce_start_curvature ||
    std::abs(start_curvature - constraints.start_curvature_target) <=
    kHardConstraintCheckTolerance;
  const bool goal_ok =
    !constraints.enforce_goal_curvature ||
    std::abs(goal_curvature - constraints.goal_curvature_target) <=
    kHardConstraintCheckTolerance;
  return start_ok && goal_ok;
}

bool validateConfig(
  const GeneratorConfig & config,
  std::string * error_message)
{
  if (config.constraints.position_corridor_margin < 0.0) {
    *error_message = "position_corridor_margin must be non-negative";
    return false;
  }
  if (config.constraints.global_position_bounds.enabled &&
      (config.constraints.global_position_bounds.x_min >
       config.constraints.global_position_bounds.x_max ||
       config.constraints.global_position_bounds.y_min >
       config.constraints.global_position_bounds.y_max)) {
    *error_message = "invalid global_position_bounds";
    return false;
  }
  if (config.constraints.endpoint_handle_min < 0.0 ||
      config.constraints.endpoint_handle_max <
      config.constraints.endpoint_handle_min) {
    *error_message = "invalid endpoint handle bounds";
    return false;
  }
  if (config.hermite.control_point_count < kMinimumControlPointCount) {
    *error_message = "control_point_count must be at least 6";
    return false;
  }
  if (config.constraints.curvature_sample_count < 5) {
    *error_message = "curvature_sample_count must be at least 5";
    return false;
  }
  if (config.constraints.position_constraint_sample_count < 2) {
    *error_message = "position_constraint_sample_count must be at least 2";
    return false;
  }
  if (config.constraints.max_sequential_convexification_iterations < 0) {
    *error_message = "max_sequential_convexification_iterations must be non-negative";
    return false;
  }
  if (config.output_sample_step <= 0.0) {
    *error_message = "output_sample_step must be positive";
    return false;
  }
  if (!std::isfinite(config.constraints.start_curvature_target) ||
      !std::isfinite(config.constraints.goal_curvature_target))
  {
    *error_message = "endpoint curvature targets must be finite";
    return false;
  }
  return true;
}

}  // namespace

Eigen::Vector2d Pose2d::tangent() const
{
  const double direction = forward ? 1.0 : -1.0;
  return direction * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
}

HermiteQuinticBsplineOsqpGenerator::HermiteQuinticBsplineOsqpGenerator(
  const GeneratorConfig & config)
: config_(config)
{
}

void HermiteQuinticBsplineOsqpGenerator::setConfig(
  const GeneratorConfig & config)
{
  config_ = config;
}

const GeneratorConfig & HermiteQuinticBsplineOsqpGenerator::config() const
{
  return config_;
}

bool HermiteQuinticBsplineOsqpGenerator::generate(
  const Pose2d & start,
  const Pose2d & goal,
  GeneratorResult * result) const
{
  if (result == nullptr) {
    return false;
  }
  *result = GeneratorResult{};
  result->max_curvature_limit = config_.constraints.max_curvature;
  result->max_curvature_rate_limit =
    config_.constraints.max_curvature_rate;
  result->start_curvature_target =
    config_.constraints.start_curvature_target;
  result->goal_curvature_target =
    config_.constraints.goal_curvature_target;
  std::string error_message;
  if (!validateConfig(config_, &error_message)) {
    result->error_message = error_message;
    return false;
  }
  if ((goal.position() - start.position()).norm() <= 1.0e-6) {
    result->error_message = "start and goal are too close";
    return false;
  }

  ProblemContext context;
  context.start = start;
  context.goal = goal;
  context.tangent_scale = config_.hermite.tangent_scale;
  context.control_point_count = config_.hermite.control_point_count;
  context.hermite_samples = cubicHermiteSamples(
    start, goal, config_.hermite.tangent_scale,
    context.control_point_count);
  context.knots = makeUniformClampedKnotVector(
    context.control_point_count);
  result->hermite_samples = context.hermite_samples;
  result->control_points = context.hermite_samples;
  if (context.knots.empty()) {
    result->error_message = "failed to build B-spline knot vector";
    return false;
  }
  result->knot_vector = context.knots;

  VariableMatrix hessian;
  VariableVector gradient;
  buildObjective(context, config_, &hessian, &gradient);

  std::vector<LinearConstraint> base_rows;
  addEndpointConstraints(context, config_, &base_rows);
  addPositionConstraints(context, config_, &base_rows);

  VariableVector current = flattenControlPoints(context.hermite_samples);
  int solver_iterations = 0;
  if (!solveOsqp(
      hessian, gradient, base_rows, current, config_.osqp,
      &current, &solver_iterations, &error_message))
  {
    result->error_message = error_message;
    return false;
  }
  result->solver_iterations = solver_iterations;

  const bool has_curvature_constraint =
    config_.constraints.max_curvature > 0.0;
  const bool has_curvature_rate_constraint =
    config_.constraints.max_curvature_rate > 0.0;
  const bool has_nonzero_endpoint_curvature_constraint =
    (config_.constraints.enforce_start_curvature &&
    std::abs(config_.constraints.start_curvature_target) >
    kNonzeroEndpointCurvatureTolerance) ||
    (config_.constraints.enforce_goal_curvature &&
    std::abs(config_.constraints.goal_curvature_target) >
    kNonzeroEndpointCurvatureTolerance);
  const int iteration_count =
    (has_curvature_constraint || has_curvature_rate_constraint ||
    has_nonzero_endpoint_curvature_constraint) ?
    config_.constraints.max_sequential_convexification_iterations : 0;
  const int validation_count = std::max(
    201, config_.constraints.curvature_sample_count * 2);
  CurvatureStatistics statistics;
  for (int iteration = 0; iteration < iteration_count; ++iteration) {
    std::vector<LinearConstraint> rows = base_rows;
    appendCurvatureConstraints(
      controlPointVector(current), context.knots, current, config_, &rows);
    VariableVector candidate = current;
    if (!solveOsqp(
        hessian, gradient, rows, current, config_.osqp,
        &candidate, &solver_iterations, &error_message))
    {
      result->error_message = error_message;
      return false;
    }
    current = candidate;
    result->solver_iterations = solver_iterations;
    statistics = analyzeCurvature(
      controlPointVector(current), context.knots, validation_count);
    const double tolerance =
      1.0 + std::max(0.0, config_.constraints.constraint_satisfaction_tolerance);
    const bool curvature_ok =
      !has_curvature_constraint ||
      statistics.maximum_abs_curvature <=
      config_.constraints.max_curvature * tolerance + 1.0e-4;
    const bool curvature_rate_ok =
      !has_curvature_rate_constraint ||
      statistics.maximum_abs_curvature_rate <=
      config_.constraints.max_curvature_rate * tolerance + 1.0e-4;
    const bool endpoint_curvature_ok = endpointCurvatureSatisfied(
      controlPointVector(current), context.knots, config_.constraints);
    if (curvature_ok && curvature_rate_ok && endpoint_curvature_ok) {
      break;
    }
  }
  if (iteration_count == 0) {
    statistics = analyzeCurvature(
      controlPointVector(current), context.knots, validation_count);
  }

  const auto points = unpackControlPoints(current);
  const std::vector<Eigen::Vector2d> final_control_points =
    controlPointVector(current);
  const double start_parameter =
    context.knots[static_cast<std::size_t>(kQuinticDegree)];
  const double goal_parameter =
    context.knots[context.control_point_count];
  result->start_curvature = curvatureFromState(evaluateQuinticBspline(
    final_control_points, context.knots, start_parameter));
  result->goal_curvature = curvatureFromState(evaluateQuinticBspline(
    final_control_points, context.knots, goal_parameter));
  result->success = false;
  result->endpoint_constraints_satisfied = endpointsSatisfied(
    points, start, goal);
  result->start_curvature_constraint_satisfied =
    !config_.constraints.enforce_start_curvature ||
    std::abs(result->start_curvature - result->start_curvature_target) <=
    kHardConstraintCheckTolerance;
  result->goal_curvature_constraint_satisfied =
    !config_.constraints.enforce_goal_curvature ||
    std::abs(result->goal_curvature - result->goal_curvature_target) <=
    kHardConstraintCheckTolerance;
  result->endpoint_curvature_constraint_satisfied =
    result->start_curvature_constraint_satisfied &&
    result->goal_curvature_constraint_satisfied;
  result->endpoint_zero_curvature_satisfied =
    result->endpoint_curvature_constraint_satisfied;
  result->maximum_abs_curvature = statistics.maximum_abs_curvature;
  result->maximum_abs_curvature_rate =
    statistics.maximum_abs_curvature_rate;
  const double tolerance =
    1.0 + std::max(0.0, config_.constraints.constraint_satisfaction_tolerance);
  result->curvature_constraint_satisfied =
    !has_curvature_constraint ||
    statistics.maximum_abs_curvature <=
    config_.constraints.max_curvature * tolerance + 1.0e-4;
  result->curvature_rate_constraint_satisfied =
    !has_curvature_rate_constraint ||
    statistics.maximum_abs_curvature_rate <=
    config_.constraints.max_curvature_rate * tolerance + 1.0e-4;

  if (!result->endpoint_constraints_satisfied) {
    result->error_message = "endpoint position or heading constraint failed";
  } else if (!result->endpoint_curvature_constraint_satisfied) {
    std::ostringstream stream;
    stream << "endpoint curvature constraint failed: start_curvature="
           << result->start_curvature
           << " target=" << result->start_curvature_target
           << " goal_curvature=" << result->goal_curvature
           << " target=" << result->goal_curvature_target;
    result->error_message = stream.str();
  } else if (!result->curvature_constraint_satisfied) {
    std::ostringstream stream;
    stream << "maximum curvature exceeds limit: max_abs_curvature="
           << statistics.maximum_abs_curvature
           << " limit=" << config_.constraints.max_curvature;
    result->error_message = stream.str();
  } else if (!result->curvature_rate_constraint_satisfied) {
    std::ostringstream stream;
    stream << "maximum curvature rate exceeds limit: max_abs_rate="
           << statistics.maximum_abs_curvature_rate
           << " limit=" << config_.constraints.max_curvature_rate;
    result->error_message = stream.str();
  }

  result->hermite_samples = context.hermite_samples;
  result->control_points = points;
  result->knot_vector = context.knots;
  result->sampled_path = sampleQuinticBsplineByArcLength(
    final_control_points, context.knots, config_.output_sample_step);
  if (result->error_message.empty()) {
    result->success = true;
  }
  return result->success;
}

}  // namespace hermite_quintic_bspline_osqp_generator
