#include "six_param_bspline_osqp_generator/six_param_bspline_osqp_generator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>

#include "six_param_bspline_osqp_generator/bspline_curve.hpp"
#include "osqp/osqp.h"

namespace six_param_bspline_osqp_generator
{

namespace
{

constexpr int kVariableCount = 6;
constexpr int kControlPointCount = 6;
constexpr int kCubicDegree = 3;
constexpr double kBasisEpsilon = 1e-12;

enum VariableIndex
{
  kDs = 0,
  kDe = 1,
  kDt2 = 2,
  kDn2 = 3,
  kDt3 = 4,
  kDn3 = 5,
};

struct AffinePoint
{
  Eigen::Vector2d base{Eigen::Vector2d::Zero()};
  Eigen::Matrix<double, 2, kVariableCount> jacobian{
    Eigen::Matrix<double, 2, kVariableCount>::Zero()};
};

struct CurveState
{
  Eigen::Vector2d first{Eigen::Vector2d::Zero()};
  Eigen::Vector2d second{Eigen::Vector2d::Zero()};
  double x{0.0};
  double y{0.0};
};

struct LinearConstraintRow
{
  std::vector<std::pair<int, double>> coefficients;
  double lower{-OSQP_INFTY};
  double upper{OSQP_INFTY};
};

Eigen::Vector2d headingVector(const Pose2d & pose)
{
  const double direction = pose.forward ? 1.0 : -1.0;
  return direction * Eigen::Vector2d(std::cos(pose.yaw), std::sin(pose.yaw));
}

Eigen::Vector2d normalVector(const Eigen::Vector2d & tangent)
{
  return {-tangent.y(), tangent.x()};
}

std::vector<double> makeUniformClampedKnots()
{
  std::vector<double> knots(kControlPointCount + kCubicDegree + 1, 0.0);
  const int span_count = kControlPointCount - kCubicDegree;
  for (int index = 0; index < static_cast<int>(knots.size()); ++index) {
    if (index <= kCubicDegree) {
      knots[static_cast<size_t>(index)] = 0.0;
    } else if (index < kControlPointCount) {
      knots[static_cast<size_t>(index)] =
        static_cast<double>(index - kCubicDegree) / static_cast<double>(span_count);
    } else {
      knots[static_cast<size_t>(index)] = 1.0;
    }
  }
  return knots;
}

BsplineCurve makeConfiguredBsplineCurve(
  const SixParamBsplineOsqpGeneratorConfig & config)
{
  return BsplineCurve(
    config.sample_step,
    kCubicDegree,
    bsplineParamModeFromInt(config.cubic_bspline_param_mode),
    bsplineBasisModeFromInt(config.cubic_bspline_basis_mode),
    bsplineControlPointMethodFromInt(config.cubic_bspline_control_point_method));
}

bool isUniformOpenMode(BsplineBasisMode mode)
{
  return mode == BsplineBasisMode::kUniformOpen;
}

double parameterStart(
  const std::vector<double> & knot_vector,
  BsplineBasisMode basis_mode)
{
  if (isUniformOpenMode(basis_mode)) {
    return static_cast<double>(kCubicDegree);
  }
  return knot_vector[static_cast<size_t>(kCubicDegree)];
}

double parameterEnd(
  const std::vector<double> & knot_vector,
  BsplineBasisMode basis_mode)
{
  if (isUniformOpenMode(basis_mode)) {
    return static_cast<double>(kControlPointCount);
  }
  return knot_vector[static_cast<size_t>(kControlPointCount)];
}

std::vector<double> makeConfiguredKnotVector(
  const SixParamBsplineOsqpGeneratorConfig & config,
  const std::vector<Eigen::Vector2d> & reference_control_points)
{
  if (!config.cubic_bspline_enabled) {
    return makeUniformClampedKnots();
  }

  const BsplineCurve curve = makeConfiguredBsplineCurve(config);
  std::vector<double> knot_vector = curve.makeKnotVector(reference_control_points);
  if (knot_vector.empty()) {
    knot_vector = makeUniformClampedKnots();
  }
  return knot_vector;
}

std::vector<Eigen::Vector2d> makeCurveControlPoints(
  const SixParamBsplineOsqpGeneratorConfig & config,
  const std::vector<Eigen::Vector2d> & osqp_control_points)
{
  if (!config.cubic_bspline_enabled ||
    config.cubic_bspline_control_point_method == 0)
  {
    return osqp_control_points;
  }

  const BsplineCurve curve = makeConfiguredBsplineCurve(config);
  const std::vector<Eigen::Vector2d> curve_control_points =
    curve.makeControlPoints(osqp_control_points);
  return curve_control_points.empty() ? osqp_control_points : curve_control_points;
}

BsplineSample toGeneratorSample(const BsplineCurvePoint & point)
{
  BsplineSample sample;
  sample.u = point.u;
  sample.x = point.x;
  sample.y = point.y;
  sample.yaw = point.yaw;
  sample.curvature = point.curvature;
  sample.arc_length = point.arc_length;
  return sample;
}

std::vector<BsplineSample> toGeneratorSamples(
  const std::vector<BsplineCurvePoint> & points)
{
  std::vector<BsplineSample> samples;
  samples.reserve(points.size());
  for (const auto & point : points) {
    samples.push_back(toGeneratorSample(point));
  }
  return samples;
}

double basis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots)
{
  if (basis_index < 0 ||
    basis_index + degree + 1 >= static_cast<int>(knots.size()))
  {
    return 0.0;
  }

  if (degree == 0) {
    return
      knots[static_cast<size_t>(basis_index)] <= parameter &&
      parameter < knots[static_cast<size_t>(basis_index + 1)] ? 1.0 : 0.0;
  }

  double left = 0.0;
  const double left_denominator =
    knots[static_cast<size_t>(basis_index + degree)] -
    knots[static_cast<size_t>(basis_index)];
  if (left_denominator > kBasisEpsilon) {
    left =
      (parameter - knots[static_cast<size_t>(basis_index)]) /
      left_denominator *
      basis(basis_index, degree - 1, parameter, knots);
  }

  double right = 0.0;
  const double right_denominator =
    knots[static_cast<size_t>(basis_index + degree + 1)] -
    knots[static_cast<size_t>(basis_index + 1)];
  if (right_denominator > kBasisEpsilon) {
    right =
      (knots[static_cast<size_t>(basis_index + degree + 1)] - parameter) /
      right_denominator *
      basis(basis_index + 1, degree - 1, parameter, knots);
  }
  return left + right;
}

double firstDerivativeBasis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots)
{
  if (degree <= 0) {
    return 0.0;
  }
  const double left_denominator =
    knots[static_cast<size_t>(basis_index + degree)] -
    knots[static_cast<size_t>(basis_index)];
  const double right_denominator =
    knots[static_cast<size_t>(basis_index + degree + 1)] -
    knots[static_cast<size_t>(basis_index + 1)];

  double value = 0.0;
  if (left_denominator > kBasisEpsilon) {
    value += static_cast<double>(degree) / left_denominator *
      basis(basis_index, degree - 1, parameter, knots);
  }
  if (right_denominator > kBasisEpsilon) {
    value -= static_cast<double>(degree) / right_denominator *
      basis(basis_index + 1, degree - 1, parameter, knots);
  }
  return value;
}

double secondDerivativeBasis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots)
{
  if (degree <= 1) {
    return 0.0;
  }
  const double left_denominator =
    knots[static_cast<size_t>(basis_index + degree)] -
    knots[static_cast<size_t>(basis_index)];
  const double right_denominator =
    knots[static_cast<size_t>(basis_index + degree + 1)] -
    knots[static_cast<size_t>(basis_index + 1)];

  double value = 0.0;
  if (left_denominator > kBasisEpsilon) {
    value += static_cast<double>(degree) / left_denominator *
      firstDerivativeBasis(basis_index, degree - 1, parameter, knots);
  }
  if (right_denominator > kBasisEpsilon) {
    value -= static_cast<double>(degree) / right_denominator *
      firstDerivativeBasis(basis_index + 1, degree - 1, parameter, knots);
  }
  return value;
}

std::array<AffinePoint, kControlPointCount> makeAffineControlPoints(
  const Pose2d & start,
  const Pose2d & goal)
{
  const Eigen::Vector2d start_position = start.position();
  const Eigen::Vector2d goal_position = goal.position();
  const Eigen::Vector2d center_tangent =
    (goal_position - start_position).normalized();
  const Eigen::Vector2d center_normal = normalVector(center_tangent);
  const Eigen::Vector2d start_tangent = headingVector(start);
  const Eigen::Vector2d goal_tangent = headingVector(goal);

  std::array<AffinePoint, kControlPointCount> points;
  points[0].base = start_position;

  points[1].base = start_position;
  points[1].jacobian.col(kDs) = start_tangent;

  points[2].base = start_position;
  points[2].jacobian.col(kDt2) = center_tangent;
  points[2].jacobian.col(kDn2) = center_normal;

  points[3].base = goal_position;
  points[3].jacobian.col(kDt3) = -center_tangent;
  points[3].jacobian.col(kDn3) = center_normal;

  points[4].base = goal_position;
  points[4].jacobian.col(kDe) = -goal_tangent;

  points[5].base = goal_position;
  return points;
}

Eigen::Vector2d evaluateAffinePoint(
  const AffinePoint & point,
  const Eigen::Matrix<double, kVariableCount, 1> & variables)
{
  return point.base + point.jacobian * variables;
}

std::vector<Eigen::Vector2d> makeControlPoints(
  const std::array<AffinePoint, kControlPointCount> & affine_points,
  const Eigen::Matrix<double, kVariableCount, 1> & variables)
{
  std::vector<Eigen::Vector2d> points;
  points.reserve(kControlPointCount);
  for (const auto & point : affine_points) {
    points.push_back(evaluateAffinePoint(point, variables));
  }
  return points;
}

CurveState evaluateCurve(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double parameter)
{
  CurveState state;
  double eval_parameter = parameter;
  const bool at_end = std::abs(parameter - knots[static_cast<size_t>(kControlPointCount)]) <= kBasisEpsilon;
  if (at_end) {
    eval_parameter =
      std::nextafter(parameter, -std::numeric_limits<double>::infinity());
  }

  for (int index = 0; index < kControlPointCount; ++index) {
    const double b = basis(index, kCubicDegree, eval_parameter, knots);
    const double db = firstDerivativeBasis(index, kCubicDegree, eval_parameter, knots);
    const double ddb = secondDerivativeBasis(index, kCubicDegree, eval_parameter, knots);
    state.x += b * control_points[static_cast<size_t>(index)].x();
    state.y += b * control_points[static_cast<size_t>(index)].y();
    state.first += db * control_points[static_cast<size_t>(index)];
    state.second += ddb * control_points[static_cast<size_t>(index)];
  }
  if (at_end) {
    state.x = control_points.back().x();
    state.y = control_points.back().y();
  }
  return state;
}

double curvatureFromState(const CurveState & state)
{
  const double speed_square = state.first.squaredNorm();
  if (speed_square <= 1e-12) {
    return 0.0;
  }
  return
    (state.first.x() * state.second.y() - state.first.y() * state.second.x()) /
    std::pow(speed_square, 1.5);
}

double maximumAbsCurvature(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  int sample_count)
{
  const int count = std::max(9, sample_count);
  double maximum = 0.0;
  for (int index = 0; index < count; ++index) {
    const double u = static_cast<double>(index) / static_cast<double>(count - 1);
    maximum = std::max(maximum, std::abs(curvatureFromState(evaluateCurve(control_points, knots, u))));
  }
  return maximum;
}

std::array<double, kVariableCount> toArray(
  const Eigen::Matrix<double, kVariableCount, 1> & variables)
{
  std::array<double, kVariableCount> values{};
  for (int index = 0; index < kVariableCount; ++index) {
    values[static_cast<size_t>(index)] = variables[index];
  }
  return values;
}

Eigen::Matrix<double, kVariableCount, 1> referenceVariables(
  double length,
  const VariableBounds & bounds)
{
  Eigen::Matrix<double, kVariableCount, 1> reference;
  reference[kDs] = std::clamp(std::max(0.2, length * 0.20), bounds.ds_min, bounds.ds_max);
  reference[kDe] = std::clamp(std::max(0.2, length * 0.20), bounds.de_min, bounds.de_max);
  const double dt2_max = std::max(bounds.dt2_min, length * bounds.dt2_max_ratio);
  const double dt3_max = std::max(bounds.dt3_min, length * bounds.dt3_max_ratio);
  reference[kDt2] = std::clamp(length / 3.0, bounds.dt2_min, dt2_max);
  reference[kDt3] = std::clamp(length / 3.0, bounds.dt3_min, dt3_max);
  reference[kDn2] = 0.0;
  reference[kDn3] = 0.0;
  return reference;
}

void addAffineCost(
  const Eigen::Vector2d & constant,
  const Eigen::Matrix<double, 2, kVariableCount> & jacobian,
  double weight,
  Eigen::Matrix<double, kVariableCount, kVariableCount> * hessian,
  Eigen::Matrix<double, kVariableCount, 1> * gradient)
{
  if (weight <= 0.0 || hessian == nullptr || gradient == nullptr) {
    return;
  }
  *hessian += weight * jacobian.transpose() * jacobian;
  *gradient += weight * jacobian.transpose() * constant;
}

void addSmoothnessCosts(
  const std::array<AffinePoint, kControlPointCount> & affine_points,
  const ObjectiveWeights & weights,
  const Eigen::Matrix<double, kVariableCount, 1> & reference,
  Eigen::Matrix<double, kVariableCount, kVariableCount> * hessian,
  Eigen::Matrix<double, kVariableCount, 1> * gradient)
{
  for (int index = 0; index < kVariableCount; ++index) {
    (*hessian)(index, index) += weights.reference + weights.regularization;
    (*gradient)(index) += -weights.reference * reference[index];
  }

  (*hessian)(kDn2, kDn2) += weights.normal_offset;
  (*hessian)(kDn3, kDn3) += weights.normal_offset;

  for (int index = 0; index + 1 < kControlPointCount; ++index) {
    addAffineCost(
      affine_points[static_cast<size_t>(index + 1)].base -
      affine_points[static_cast<size_t>(index)].base,
      affine_points[static_cast<size_t>(index + 1)].jacobian -
      affine_points[static_cast<size_t>(index)].jacobian,
      weights.first_difference,
      hessian,
      gradient);
  }

  for (int index = 1; index + 1 < kControlPointCount; ++index) {
    addAffineCost(
      affine_points[static_cast<size_t>(index - 1)].base -
      2.0 * affine_points[static_cast<size_t>(index)].base +
      affine_points[static_cast<size_t>(index + 1)].base,
      affine_points[static_cast<size_t>(index - 1)].jacobian -
      2.0 * affine_points[static_cast<size_t>(index)].jacobian +
      affine_points[static_cast<size_t>(index + 1)].jacobian,
      weights.second_difference,
      hessian,
      gradient);
  }

  for (int index = 0; index + 3 < kControlPointCount; ++index) {
    addAffineCost(
      -affine_points[static_cast<size_t>(index)].base +
      3.0 * affine_points[static_cast<size_t>(index + 1)].base -
      3.0 * affine_points[static_cast<size_t>(index + 2)].base +
      affine_points[static_cast<size_t>(index + 3)].base,
      -affine_points[static_cast<size_t>(index)].jacobian +
      3.0 * affine_points[static_cast<size_t>(index + 1)].jacobian -
      3.0 * affine_points[static_cast<size_t>(index + 2)].jacobian +
      affine_points[static_cast<size_t>(index + 3)].jacobian,
      weights.third_difference,
      hessian,
      gradient);
  }
}

void appendBoundConstraints(
  double length,
  const VariableBounds & bounds,
  std::vector<LinearConstraintRow> * rows)
{
  const double dt2_max = std::max(bounds.dt2_min, length * bounds.dt2_max_ratio);
  const double dt3_max = std::max(bounds.dt3_min, length * bounds.dt3_max_ratio);
  const std::array<double, kVariableCount> lower{
    bounds.ds_min,
    bounds.de_min,
    bounds.dt2_min,
    -bounds.normal_offset_max,
    bounds.dt3_min,
    -bounds.normal_offset_max};
  const std::array<double, kVariableCount> upper{
    bounds.ds_max,
    bounds.de_max,
    dt2_max,
    bounds.normal_offset_max,
    dt3_max,
    bounds.normal_offset_max};

  for (int index = 0; index < kVariableCount; ++index) {
    rows->push_back({{{index, 1.0}}, lower[static_cast<size_t>(index)], upper[static_cast<size_t>(index)]});
  }
}

CurveState evaluateAffineCurveState(
  const std::array<AffinePoint, kControlPointCount> & affine_points,
  const Eigen::Matrix<double, kVariableCount, 1> & variables,
  const std::vector<double> & knots,
  BsplineBasisMode basis_mode,
  double parameter,
  std::array<Eigen::Vector2d, kVariableCount> * first_gradient,
  std::array<Eigen::Vector2d, kVariableCount> * second_gradient)
{
  CurveState state;
  if (first_gradient != nullptr) {
    first_gradient->fill(Eigen::Vector2d::Zero());
  }
  if (second_gradient != nullptr) {
    second_gradient->fill(Eigen::Vector2d::Zero());
  }

  double eval_parameter = parameter;
  const double end_parameter = parameterEnd(knots, basis_mode);
  if (std::abs(parameter - end_parameter) <= kBasisEpsilon) {
    eval_parameter = std::nextafter(end_parameter, -std::numeric_limits<double>::infinity());
  }

  for (int point_index = 0; point_index < kControlPointCount; ++point_index) {
    const auto & point = affine_points[static_cast<size_t>(point_index)];
    const Eigen::Vector2d control_point = evaluateAffinePoint(point, variables);
    const double b = basis(point_index, kCubicDegree, eval_parameter, knots);
    const double db = firstDerivativeBasis(point_index, kCubicDegree, eval_parameter, knots);
    const double ddb = secondDerivativeBasis(point_index, kCubicDegree, eval_parameter, knots);
    state.x += b * control_point.x();
    state.y += b * control_point.y();
    state.first += db * control_point;
    state.second += ddb * control_point;
    if (first_gradient != nullptr && second_gradient != nullptr) {
      for (int variable_index = 0; variable_index < kVariableCount; ++variable_index) {
        const Eigen::Vector2d sensitivity = point.jacobian.col(variable_index);
        (*first_gradient)[static_cast<size_t>(variable_index)] += db * sensitivity;
        (*second_gradient)[static_cast<size_t>(variable_index)] += ddb * sensitivity;
      }
    }
  }
  return state;
}

double curvatureGradient(
  const CurveState & state,
  const Eigen::Vector2d & first_gradient,
  const Eigen::Vector2d & second_gradient)
{
  const double speed_square = state.first.squaredNorm();
  if (speed_square <= 1e-12) {
    return 0.0;
  }
  const double numerator =
    state.first.x() * state.second.y() - state.first.y() * state.second.x();
  const double numerator_gradient =
    first_gradient.x() * state.second.y() +
    state.first.x() * second_gradient.y() -
    first_gradient.y() * state.second.x() -
    state.first.y() * second_gradient.x();
  const double speed_dot_gradient = state.first.dot(first_gradient);
  return
    numerator_gradient / std::pow(speed_square, 1.5) -
    3.0 * numerator * speed_dot_gradient / std::pow(speed_square, 2.5);
}

void appendCurvatureConstraints(
  const std::array<AffinePoint, kControlPointCount> & affine_points,
  const Eigen::Matrix<double, kVariableCount, 1> & linearization_variables,
  const std::vector<double> & knots,
  BsplineBasisMode basis_mode,
  double max_curvature,
  int sample_count,
  std::vector<LinearConstraintRow> * rows)
{
  if (rows == nullptr || max_curvature <= 0.0) {
    return;
  }
  const int count = std::max(9, sample_count);
  const double start_parameter = parameterStart(knots, basis_mode);
  const double end_parameter = parameterEnd(knots, basis_mode);
  for (int sample_index = 1; sample_index + 1 < count; ++sample_index) {
    const double ratio = static_cast<double>(sample_index) / static_cast<double>(count - 1);
    const double u = start_parameter + ratio * (end_parameter - start_parameter);
    std::array<Eigen::Vector2d, kVariableCount> first_gradient;
    std::array<Eigen::Vector2d, kVariableCount> second_gradient;
    const CurveState state = evaluateAffineCurveState(
      affine_points,
      linearization_variables,
      knots,
      basis_mode,
      u,
      &first_gradient,
      &second_gradient);
    const double curvature = curvatureFromState(state);

    LinearConstraintRow row;
    row.coefficients.reserve(kVariableCount);
    double gradient_dot_x0 = 0.0;
    for (int variable_index = 0; variable_index < kVariableCount; ++variable_index) {
      const double gradient = curvatureGradient(
        state,
        first_gradient[static_cast<size_t>(variable_index)],
        second_gradient[static_cast<size_t>(variable_index)]);
      row.coefficients.emplace_back(variable_index, gradient);
      gradient_dot_x0 += gradient * linearization_variables[variable_index];
    }
    row.lower = -max_curvature - curvature + gradient_dot_x0;
    row.upper = max_curvature - curvature + gradient_dot_x0;
    rows->push_back(std::move(row));
  }
}

bool solveOsqp(
  const Eigen::Matrix<double, kVariableCount, kVariableCount> & hessian,
  const Eigen::Matrix<double, kVariableCount, 1> & gradient,
  const std::vector<LinearConstraintRow> & rows,
  const Eigen::Matrix<double, kVariableCount, 1> & warm_start,
  const SixParamBsplineOsqpGeneratorConfig & config,
  Eigen::Matrix<double, kVariableCount, 1> * solution,
  std::string * error_message)
{
  std::vector<c_float> p_data;
  std::vector<c_int> p_indices;
  std::vector<c_int> p_indptr;
  int p_nonzero = 0;
  for (int col = 0; col < kVariableCount; ++col) {
    p_indptr.push_back(p_nonzero);
    for (int row = 0; row <= col; ++row) {
      const double value = 2.0 * hessian(row, col);
      if (std::abs(value) <= 1e-12) {
        continue;
      }
      p_data.push_back(static_cast<c_float>(value));
      p_indices.push_back(row);
      ++p_nonzero;
    }
  }
  p_indptr.push_back(p_nonzero);

  std::vector<c_float> a_data;
  std::vector<c_int> a_indices;
  std::vector<c_int> a_indptr;
  int a_nonzero = 0;
  for (int col = 0; col < kVariableCount; ++col) {
    a_indptr.push_back(a_nonzero);
    for (int row_index = 0; row_index < static_cast<int>(rows.size()); ++row_index) {
      double value = 0.0;
      for (const auto & coefficient : rows[static_cast<size_t>(row_index)].coefficients) {
        if (coefficient.first == col) {
          value += coefficient.second;
        }
      }
      if (std::abs(value) <= 1e-12) {
        continue;
      }
      a_data.push_back(static_cast<c_float>(value));
      a_indices.push_back(row_index);
      ++a_nonzero;
    }
  }
  a_indptr.push_back(a_nonzero);

  std::vector<c_float> q;
  q.reserve(kVariableCount);
  for (int index = 0; index < kVariableCount; ++index) {
    q.push_back(static_cast<c_float>(2.0 * gradient[index]));
  }

  std::vector<c_float> lower;
  std::vector<c_float> upper;
  lower.reserve(rows.size());
  upper.reserve(rows.size());
  for (const auto & row : rows) {
    lower.push_back(static_cast<c_float>(row.lower));
    upper.push_back(static_cast<c_float>(row.upper));
  }

  OSQPData * data = reinterpret_cast<OSQPData *>(c_malloc(sizeof(OSQPData)));
  OSQPSettings * settings = reinterpret_cast<OSQPSettings *>(c_malloc(sizeof(OSQPSettings)));
  if (data == nullptr || settings == nullptr) {
    c_free(data);
    c_free(settings);
    if (error_message != nullptr) {
      *error_message = "failed to allocate OSQP data";
    }
    return false;
  }

  data->n = kVariableCount;
  data->m = static_cast<c_int>(rows.size());
  data->P = csc_matrix(
    data->n,
    data->n,
    static_cast<c_int>(p_data.size()),
    p_data.data(),
    p_indices.data(),
    p_indptr.data());
  data->q = q.data();
  data->A = csc_matrix(
    data->m,
    data->n,
    static_cast<c_int>(a_data.size()),
    a_data.data(),
    a_indices.data(),
    a_indptr.data());
  data->l = lower.data();
  data->u = upper.data();

  osqp_set_default_settings(settings);
  settings->max_iter = config.osqp_max_iter;
  settings->time_limit = config.osqp_time_limit;
  settings->verbose = config.osqp_verbose;
  settings->scaled_termination = config.osqp_scaled_termination;
  settings->warm_start = config.osqp_warm_start;
  settings->polish = true;
  settings->eps_abs = 1e-6;
  settings->eps_rel = 1e-6;

  OSQPWorkspace * work = nullptr;
  osqp_setup(&work, data, settings);
  if (work == nullptr) {
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);
    if (error_message != nullptr) {
      *error_message = "failed to initialize OSQP";
    }
    return false;
  }

  if (config.osqp_warm_start) {
    std::array<c_float, kVariableCount> warm{};
    for (int index = 0; index < kVariableCount; ++index) {
      warm[static_cast<size_t>(index)] = static_cast<c_float>(warm_start[index]);
    }
    osqp_warm_start_x(work, warm.data());
  }
  osqp_solve(work);
  const int status = work->info->status_val;
  if (status != 1 && status != 2) {
    if (error_message != nullptr) {
      *error_message = "OSQP failed: ";
      *error_message += work->info->status;
    }
    osqp_cleanup(work);
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);
    return false;
  }

  if (solution != nullptr) {
    for (int index = 0; index < kVariableCount; ++index) {
      (*solution)[index] = work->solution->x[index];
    }
  }

  osqp_cleanup(work);
  c_free(data->A);
  c_free(data->P);
  c_free(data);
  c_free(settings);
  return true;
}

std::vector<BsplineSample> sampleByArcLength(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double sample_step)
{
  std::vector<BsplineSample> samples;
  if (sample_step <= 1e-6) {
    return samples;
  }

  double control_polygon_length = 0.0;
  for (size_t index = 1U; index < control_points.size(); ++index) {
    control_polygon_length += (control_points[index] - control_points[index - 1U]).norm();
  }
  const int dense_count = std::max(
    64,
    static_cast<int>(std::ceil(std::max(control_polygon_length, sample_step) / sample_step)) * 4);
  std::vector<double> dense_u;
  std::vector<double> arc_lengths;
  dense_u.reserve(static_cast<size_t>(dense_count + 1));
  arc_lengths.reserve(static_cast<size_t>(dense_count + 1));

  CurveState previous = evaluateCurve(control_points, knots, 0.0);
  dense_u.push_back(0.0);
  arc_lengths.push_back(0.0);
  for (int index = 1; index <= dense_count; ++index) {
    const double u = static_cast<double>(index) / static_cast<double>(dense_count);
    const CurveState current = evaluateCurve(control_points, knots, u);
    const double ds = std::hypot(current.x - previous.x, current.y - previous.y);
    dense_u.push_back(u);
    arc_lengths.push_back(arc_lengths.back() + ds);
    previous = current;
  }

  const double total_length = arc_lengths.back();
  if (total_length <= 1e-9) {
    return samples;
  }

  const int interval_count = std::max(1, static_cast<int>(std::llround(total_length / sample_step)));
  const double output_step = total_length / static_cast<double>(interval_count);
  size_t dense_segment = 0U;
  for (int index = 0; index <= interval_count; ++index) {
    const double target_s = output_step * static_cast<double>(index);
    while (dense_segment + 1U < arc_lengths.size() &&
      arc_lengths[dense_segment + 1U] < target_s)
    {
      ++dense_segment;
    }

    double u = dense_u.back();
    if (dense_segment + 1U < arc_lengths.size()) {
      const double s0 = arc_lengths[dense_segment];
      const double s1 = arc_lengths[dense_segment + 1U];
      const double ratio = s1 > s0 ? (target_s - s0) / (s1 - s0) : 0.0;
      u = dense_u[dense_segment] + ratio * (dense_u[dense_segment + 1U] - dense_u[dense_segment]);
    }

    const CurveState state = evaluateCurve(control_points, knots, u);
    BsplineSample sample;
    sample.u = u;
    sample.x = state.x;
    sample.y = state.y;
    sample.yaw = std::atan2(state.first.y(), state.first.x());
    sample.curvature = curvatureFromState(state);
    sample.arc_length = target_s;
    samples.push_back(sample);
  }
  return samples;
}

}  // namespace

SixParamBsplineOsqpGenerator::SixParamBsplineOsqpGenerator(
  const SixParamBsplineOsqpGeneratorConfig & config)
: config_(config)
{
}

void SixParamBsplineOsqpGenerator::setConfig(
  const SixParamBsplineOsqpGeneratorConfig & config)
{
  config_ = config;
}

const SixParamBsplineOsqpGeneratorConfig & SixParamBsplineOsqpGenerator::config() const
{
  return config_;
}

bool SixParamBsplineOsqpGenerator::generate(
  const Pose2d & start,
  const Pose2d & goal,
  SixParamBsplineOsqpResult * result) const
{
  if (result == nullptr) {
    return false;
  }
  *result = SixParamBsplineOsqpResult{};

  const double length = (goal.position() - start.position()).norm();
  if (length <= 1e-6) {
    result->error_message = "start and goal are too close";
    return false;
  }

  const auto affine_points = makeAffineControlPoints(start, goal);
  const Eigen::Matrix<double, kVariableCount, 1> reference =
    referenceVariables(length, config_.bounds);
  const std::vector<Eigen::Vector2d> reference_control_points =
    makeControlPoints(affine_points, reference);
  const std::vector<double> knots =
    makeConfiguredKnotVector(config_, reference_control_points);
  const BsplineBasisMode basis_mode = config_.cubic_bspline_enabled ?
    bsplineBasisModeFromInt(config_.cubic_bspline_basis_mode) :
    BsplineBasisMode::kUniformClamped;

  Eigen::Matrix<double, kVariableCount, kVariableCount> hessian =
    Eigen::Matrix<double, kVariableCount, kVariableCount>::Zero();
  Eigen::Matrix<double, kVariableCount, 1> gradient =
    Eigen::Matrix<double, kVariableCount, 1>::Zero();
  addSmoothnessCosts(affine_points, config_.weights, reference, &hessian, &gradient);

  std::vector<LinearConstraintRow> base_rows;
  appendBoundConstraints(length, config_.bounds, &base_rows);

  Eigen::Matrix<double, kVariableCount, 1> current = reference;
  std::string error;
  if (!solveOsqp(hessian, gradient, base_rows, current, config_, &current, &error)) {
    result->error_message = error;
    return false;
  }

  const int iteration_count = config_.max_curvature > 0.0 ?
    std::max(1, config_.max_sequential_convexification_iterations) : 0;
  bool curvature_qp_failed = false;
  std::string curvature_qp_error;
  for (int iteration = 0; iteration < iteration_count; ++iteration) {
    std::vector<LinearConstraintRow> rows = base_rows;
    appendCurvatureConstraints(
      affine_points,
      current,
      knots,
      basis_mode,
      config_.max_curvature,
      config_.curvature_sample_count,
      &rows);

    Eigen::Matrix<double, kVariableCount, 1> candidate = current;
    if (!solveOsqp(hessian, gradient, rows, current, config_, &candidate, &error)) {
      curvature_qp_failed = true;
      curvature_qp_error = error;
      break;
    }
    current = candidate;

    const std::vector<Eigen::Vector2d> candidate_osqp_points =
      makeControlPoints(affine_points, current);
    double maximum_curvature = 0.0;
    if (config_.cubic_bspline_enabled) {
      const BsplineCurve curve = makeConfiguredBsplineCurve(config_);
      const std::vector<Eigen::Vector2d> candidate_curve_points =
        makeCurveControlPoints(config_, candidate_osqp_points);
      std::vector<double> candidate_knots = curve.makeKnotVector(candidate_curve_points);
      if (candidate_knots.empty()) {
        candidate_knots = knots;
      }
      maximum_curvature = curve.maximumAbsCurvature(
        candidate_curve_points,
        candidate_knots,
        config_.curvature_sample_count);
    } else {
      maximum_curvature = maximumAbsCurvature(
        candidate_osqp_points,
        knots,
        config_.curvature_sample_count);
    }
    if (maximum_curvature <= config_.max_curvature * 1.01 + 1e-4) {
      break;
    }
  }

  result->variables = toArray(current);
  const std::vector<Eigen::Vector2d> osqp_control_points =
    makeControlPoints(affine_points, current);
  result->control_points = makeCurveControlPoints(config_, osqp_control_points);
  if (config_.cubic_bspline_enabled) {
    const BsplineCurve curve = makeConfiguredBsplineCurve(config_);
    result->knot_vector = curve.makeKnotVector(result->control_points);
    if (result->knot_vector.empty()) {
      result->knot_vector = knots;
    }
    result->sampled_points = toGeneratorSamples(
      curve.sampleByArcLength(result->control_points, result->knot_vector));
    result->maximum_abs_curvature = curve.maximumAbsCurvature(
      result->control_points,
      result->knot_vector,
      config_.curvature_sample_count);
  } else {
    result->knot_vector = knots;
    result->sampled_points = sampleByArcLength(
      result->control_points,
      result->knot_vector,
      config_.sample_step);
    result->maximum_abs_curvature = maximumAbsCurvature(
      result->control_points,
      result->knot_vector,
      config_.curvature_sample_count);
  }
  result->curvature_constraint_satisfied =
    config_.max_curvature <= 0.0 ||
    result->maximum_abs_curvature <= config_.max_curvature * 1.01 + 1e-4;
  if (!result->curvature_constraint_satisfied) {
    std::ostringstream stream;
    stream << "maximum curvature exceeds limit: max_abs_curvature="
           << result->maximum_abs_curvature
           << " limit=" << config_.max_curvature;
    if (curvature_qp_failed) {
      stream << ", linearized curvature QP failed before final check: "
             << curvature_qp_error;
    }
    result->error_message = stream.str();
    return false;
  }
  return result->sampled_points.size() >= 2U;
}

}  // namespace six_param_bspline_osqp_generator
