#include "hermite_quintic_bspline_osqp_generator/quintic_bspline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hermite_quintic_bspline_osqp_generator
{

namespace
{

constexpr double kEpsilon = 1.0e-12;

double normalizedParameter(
  const std::vector<double> & knots,
  double parameter)
{
  const std::size_t degree = static_cast<std::size_t>(kQuinticDegree);
  const std::size_t point_count =
    knots.size() - static_cast<std::size_t>(kQuinticDegree) - 1U;
  const double start = knots[degree];
  const double end = knots[point_count];
  if (end - start <= kEpsilon) {
    return 0.0;
  }
  return std::clamp((parameter - start) / (end - start), 0.0, 1.0);
}

}  // namespace

std::vector<double> makeUniformClampedKnotVector(int control_point_count)
{
  if (control_point_count <= kQuinticDegree) {
    return {};
  }

  const int span_count = control_point_count - kQuinticDegree;
  std::vector<double> knots(
    static_cast<std::size_t>(control_point_count + kQuinticDegree + 1), 0.0);
  for (int index = 0; index < static_cast<int>(knots.size()); ++index) {
    if (index <= kQuinticDegree) {
      knots[static_cast<std::size_t>(index)] = 0.0;
    } else if (index < control_point_count) {
      knots[static_cast<std::size_t>(index)] =
        static_cast<double>(index - kQuinticDegree) /
        static_cast<double>(span_count);
    } else {
      knots[static_cast<std::size_t>(index)] = 1.0;
    }
  }
  return knots;
}

double basis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots)
{
  if (basis_index < 0 ||
      basis_index + degree + 1 >= static_cast<int>(knots.size())) {
    return 0.0;
  }
  if (degree == 0) {
    return knots[static_cast<std::size_t>(basis_index)] <= parameter &&
           parameter < knots[static_cast<std::size_t>(basis_index + 1)] ?
      1.0 : 0.0;
  }

  double value = 0.0;
  const double left_denominator =
    knots[static_cast<std::size_t>(basis_index + degree)] -
    knots[static_cast<std::size_t>(basis_index)];
  if (left_denominator > kEpsilon) {
    value +=
      (parameter - knots[static_cast<std::size_t>(basis_index)]) /
      left_denominator *
      basis(basis_index, degree - 1, parameter, knots);
  }

  const double right_denominator =
    knots[static_cast<std::size_t>(basis_index + degree + 1)] -
    knots[static_cast<std::size_t>(basis_index + 1)];
  if (right_denominator > kEpsilon) {
    value +=
      (knots[static_cast<std::size_t>(basis_index + degree + 1)] - parameter) /
      right_denominator *
      basis(basis_index + 1, degree - 1, parameter, knots);
  }
  return value;
}

double derivativeBasis(
  int basis_index,
  int degree,
  int derivative_order,
  double parameter,
  const std::vector<double> & knots)
{
  if (derivative_order == 0) {
    return basis(basis_index, degree, parameter, knots);
  }
  if (degree <= 0 || derivative_order < 0) {
    return 0.0;
  }

  const double left_denominator =
    knots[static_cast<std::size_t>(basis_index + degree)] -
    knots[static_cast<std::size_t>(basis_index)];
  const double right_denominator =
    knots[static_cast<std::size_t>(basis_index + degree + 1)] -
    knots[static_cast<std::size_t>(basis_index + 1)];

  double value = 0.0;
  if (left_denominator > kEpsilon) {
    value +=
      static_cast<double>(degree) / left_denominator *
      derivativeBasis(
        basis_index,
        degree - 1,
        derivative_order - 1,
        parameter,
        knots);
  }
  if (right_denominator > kEpsilon) {
    value -=
      static_cast<double>(degree) / right_denominator *
      derivativeBasis(
        basis_index + 1,
        degree - 1,
        derivative_order - 1,
        parameter,
        knots);
  }
  return value;
}

QuinticBsplineState evaluateQuinticBspline(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double parameter)
{
  QuinticBsplineState state;
  if (control_points.empty() ||
      knots.size() != control_points.size() + kQuinticDegree + 1U) {
    return state;
  }

  const double end_parameter =
    knots[control_points.size()];
  double evaluation_parameter = parameter;
  bool at_end = false;
  if (parameter >= end_parameter - kEpsilon) {
    evaluation_parameter = std::nextafter(
      end_parameter, -std::numeric_limits<double>::infinity());
    at_end = true;
  }

  for (std::size_t index = 0U; index < control_points.size(); ++index) {
    const int basis_index = static_cast<int>(index);
    const double value =
      basis(basis_index, kQuinticDegree, evaluation_parameter, knots);
    const double first =
      derivativeBasis(
        basis_index,
        kQuinticDegree,
        1,
        evaluation_parameter,
        knots);
    const double second =
      derivativeBasis(
        basis_index,
        kQuinticDegree,
        2,
        evaluation_parameter,
        knots);
    const double third =
      derivativeBasis(
        basis_index,
        kQuinticDegree,
        3,
        evaluation_parameter,
        knots);
    state.x += value * control_points[index].x();
    state.y += value * control_points[index].y();
    state.dx += first * control_points[index].x();
    state.dy += first * control_points[index].y();
    state.ddx += second * control_points[index].x();
    state.ddy += second * control_points[index].y();
    state.dddx += third * control_points[index].x();
    state.dddy += third * control_points[index].y();
  }

  if (at_end) {
    state.x = control_points.back().x();
    state.y = control_points.back().y();
  }
  return state;
}

double curvatureFromState(const QuinticBsplineState & state)
{
  const double speed_squared = state.dx * state.dx + state.dy * state.dy;
  if (speed_squared <= kEpsilon) {
    return 0.0;
  }
  return
    (state.dx * state.ddy - state.dy * state.ddx) /
    std::pow(speed_squared, 1.5);
}

double curvatureRateFromState(const QuinticBsplineState & state)
{
  const double speed_squared =
    state.dx * state.dx + state.dy * state.dy;
  if (speed_squared <= kEpsilon) {
    return 0.0;
  }

  const double velocity_cross_jerk =
    state.dx * state.dddy - state.dy * state.dddx;
  const double velocity_cross_acceleration =
    state.dx * state.ddy - state.dy * state.ddx;
  const double velocity_dot_acceleration =
    state.dx * state.ddx + state.dy * state.ddy;

  return
    (velocity_cross_jerk * speed_squared -
    3.0 * velocity_cross_acceleration * velocity_dot_acceleration) /
    (speed_squared * speed_squared * speed_squared);
}

CurvatureStatistics analyzeCurvature(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  int sample_count)
{
  CurvatureStatistics statistics;
  if (control_points.size() < 2U) {
    return statistics;
  }
  const int count = std::max(9, sample_count);
  const double start = knots[static_cast<std::size_t>(kQuinticDegree)];
  const double end =
    knots[control_points.size()];
  std::vector<QuinticBsplineSample> samples;
  samples.reserve(static_cast<std::size_t>(count));
  double previous_x = 0.0;
  double previous_y = 0.0;
  double accumulated_length = 0.0;
  for (int index = 0; index < count; ++index) {
    const double ratio =
      static_cast<double>(index) / static_cast<double>(count - 1);
    const double parameter = start + ratio * (end - start);
    const QuinticBsplineState state =
      evaluateQuinticBspline(control_points, knots, parameter);
    if (index > 0) {
      accumulated_length += std::hypot(state.x - previous_x, state.y - previous_y);
    }
    QuinticBsplineSample sample;
    sample.u = normalizedParameter(knots, parameter);
    sample.x = state.x;
    sample.y = state.y;
    sample.arc_length = accumulated_length;
    sample.curvature = curvatureFromState(state);
    sample.curvature_rate = curvatureRateFromState(state);
    samples.push_back(sample);
    previous_x = state.x;
    previous_y = state.y;
    statistics.maximum_abs_curvature =
      std::max(statistics.maximum_abs_curvature, std::abs(sample.curvature));
    statistics.maximum_abs_curvature_rate =
      std::max(
      statistics.maximum_abs_curvature_rate,
      std::abs(sample.curvature_rate));
  }
  return statistics;
}

std::vector<QuinticBsplineSample> sampleQuinticBsplineByArcLength(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double sample_step)
{
  std::vector<QuinticBsplineSample> output;
  if (control_points.size() < 2U || sample_step <= 1.0e-6) {
    return output;
  }

  std::vector<QuinticBsplineSample> dense;
  constexpr int kDenseSamples = 4000;
  dense.reserve(kDenseSamples);
  const double start = knots[static_cast<std::size_t>(kQuinticDegree)];
  const double end = knots[control_points.size()];
  double accumulated_length = 0.0;
  QuinticBsplineState previous = evaluateQuinticBspline(
    control_points, knots, start);
  for (int index = 0; index < kDenseSamples; ++index) {
    const double ratio =
      static_cast<double>(index) / static_cast<double>(kDenseSamples - 1);
    const double parameter = start + ratio * (end - start);
    const QuinticBsplineState state =
      evaluateQuinticBspline(control_points, knots, parameter);
    if (index > 0) {
      accumulated_length += std::hypot(state.x - previous.x, state.y - previous.y);
    }
    QuinticBsplineSample sample;
    sample.u = ratio;
    sample.x = state.x;
    sample.y = state.y;
    sample.yaw = std::atan2(state.dy, state.dx);
    sample.curvature = curvatureFromState(state);
    sample.curvature_rate = curvatureRateFromState(state);
    sample.arc_length = accumulated_length;
    dense.push_back(sample);
    previous = state;
  }

  if (dense.size() < 2U || dense.back().arc_length <= 1.0e-6) {
    return output;
  }

  const double total_length = dense.back().arc_length;
  // Use ceil so the actual arc-length spacing never exceeds the requested
  // step. The endpoint interval is shortened slightly when the total length is
  // not an integer multiple of the requested step.
  if (!std::isfinite(total_length) || total_length / sample_step > 50000.0) return {};
  const int interval_count = std::max(
    1, static_cast<int>(std::ceil(total_length / sample_step - 1.0e-9)));
  const double actual_step = total_length / static_cast<double>(interval_count);
  std::size_t dense_index = 0U;
  for (int index = 0; index <= interval_count; ++index) {
    const double target_length = actual_step * static_cast<double>(index);
    while (dense_index + 1U < dense.size() &&
           dense[dense_index + 1U].arc_length < target_length) {
      ++dense_index;
    }

    QuinticBsplineSample sample;
    if (dense_index + 1U < dense.size()) {
      const QuinticBsplineSample & left = dense[dense_index];
      const QuinticBsplineSample & right = dense[dense_index + 1U];
      const double length_span = right.arc_length - left.arc_length;
      const double ratio = length_span > 1.0e-9 ?
        (target_length - left.arc_length) / length_span : 0.0;
      const double parameter = start + (
        left.u + ratio * (right.u - left.u)) * (end - start);
      const QuinticBsplineState state =
        evaluateQuinticBspline(control_points, knots, parameter);
      sample.u = left.u + ratio * (right.u - left.u);
      sample.x = state.x;
      sample.y = state.y;
      sample.yaw = std::atan2(state.dy, state.dx);
      sample.curvature = curvatureFromState(state);
      sample.curvature_rate = curvatureRateFromState(state);
      sample.arc_length = target_length;
    } else {
      sample = dense.back();
      sample.arc_length = target_length;
    }
    output.push_back(sample);
  }

  return output;
}

}  // namespace hermite_quintic_bspline_osqp_generator
