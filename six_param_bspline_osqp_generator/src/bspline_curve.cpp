#include "six_param_bspline_osqp_generator/bspline_curve.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace six_param_bspline_osqp_generator
{

namespace
{

constexpr double kBasisEpsilon = 1e-9;

bool isClampedMode(BsplineBasisMode mode)
{
  return mode != BsplineBasisMode::kUniformOpen;
}

double parameterStart(int point_count, int degree, const std::vector<double> & knots, BsplineBasisMode mode)
{
  (void)point_count;
  if (!isClampedMode(mode)) {
    return static_cast<double>(degree);
  }
  return knots[static_cast<size_t>(degree)];
}

double parameterEnd(int point_count, const std::vector<double> & knots, BsplineBasisMode mode)
{
  if (!isClampedMode(mode)) {
    return static_cast<double>(point_count);
  }
  return knots[static_cast<size_t>(point_count)];
}

double toSplineParameter(
  double normalized_parameter,
  int point_count,
  int degree,
  const std::vector<double> & knots,
  BsplineBasisMode mode)
{
  const double start = parameterStart(point_count, degree, knots, mode);
  const double end = parameterEnd(point_count, knots, mode);
  return start + normalized_parameter * (end - start);
}

double curvatureFromState(const BsplineCurveState & state)
{
  const double speed_square = state.dx * state.dx + state.dy * state.dy;
  if (speed_square <= 1e-12) {
    return 0.0;
  }
  return
    (state.dx * state.ddy - state.dy * state.ddx) /
    std::pow(speed_square, 1.5);
}

std::vector<double> makeUniformOpenKnots(int point_count, int degree)
{
  if (degree <= 0 || point_count <= degree) {
    return {};
  }

  std::vector<double> knots(static_cast<size_t>(point_count + degree + 1), 0.0);
  for (int index = 0; index < static_cast<int>(knots.size()); ++index) {
    knots[static_cast<size_t>(index)] = static_cast<double>(index);
  }
  return knots;
}

std::vector<double> makeUniformClampedKnots(int point_count, int degree)
{
  if (degree <= 0 || point_count <= degree) {
    return {};
  }

  const int span_count = std::max(1, point_count - degree);
  std::vector<double> knots(static_cast<size_t>(point_count + degree + 1), 0.0);
  for (int index = 0; index < static_cast<int>(knots.size()); ++index) {
    if (index <= degree) {
      knots[static_cast<size_t>(index)] = 0.0;
    } else if (index < point_count) {
      knots[static_cast<size_t>(index)] =
        static_cast<double>(index - degree) / static_cast<double>(span_count);
    } else {
      knots[static_cast<size_t>(index)] = 1.0;
    }
  }
  return knots;
}

std::vector<double> makeQuasiUniformKnots(int point_count, int degree)
{
  if (degree <= 0 || point_count <= degree) {
    return {};
  }

  const int piecewise = point_count - degree;
  std::vector<double> knots(static_cast<size_t>(point_count + degree + 1), 0.0);
  if (piecewise == 1) {
    for (int index = degree + 1; index < static_cast<int>(knots.size()); ++index) {
      knots[static_cast<size_t>(index)] = 1.0;
    }
    return knots;
  }

  for (int flag = 1; flag < piecewise; ++flag) {
    const int index = degree + flag;
    knots[static_cast<size_t>(index)] =
      knots[static_cast<size_t>(index - 1)] +
      1.0 / static_cast<double>(piecewise);
  }
  for (int index = point_count; index < static_cast<int>(knots.size()); ++index) {
    knots[static_cast<size_t>(index)] = 1.0;
  }
  return knots;
}

std::vector<double> makeNonUniformClampedKnots(
  const std::vector<Eigen::Vector2d> & reference_points,
  int degree)
{
  const int point_count = static_cast<int>(reference_points.size());
  if (degree <= 0 || point_count <= degree) {
    return {};
  }

  std::vector<double> knots(static_cast<size_t>(point_count + degree + 1), 0.0);
  std::vector<double> parameters(static_cast<size_t>(point_count), 0.0);
  for (int index = 1; index < point_count; ++index) {
    parameters[static_cast<size_t>(index)] =
      parameters[static_cast<size_t>(index - 1)] +
      (reference_points[static_cast<size_t>(index)] -
      reference_points[static_cast<size_t>(index - 1)]).norm();
  }

  const double total_length = parameters.back();
  if (total_length <= 1e-9) {
    return makeUniformClampedKnots(point_count, degree);
  }
  for (double & parameter : parameters) {
    parameter /= total_length;
  }

  for (int index = point_count; index < static_cast<int>(knots.size()); ++index) {
    knots[static_cast<size_t>(index)] = 1.0;
  }
  for (int index = degree + 1; index < point_count; ++index) {
    double sum = 0.0;
    for (int j = index - degree; j < index; ++j) {
      sum += parameters[static_cast<size_t>(j)];
    }
    knots[static_cast<size_t>(index)] = sum / static_cast<double>(degree);
  }
  return knots;
}

}  // namespace

BsplineBasisMode parseBsplineBasisMode(const std::string & mode)
{
  if (mode == "uniform_open" || mode == "open") {
    return BsplineBasisMode::kUniformOpen;
  }
  if (mode == "non_uniform_clamped" || mode == "nonuniform_clamped" || mode == "non_uniform") {
    return BsplineBasisMode::kNonUniformClamped;
  }
  if (mode == "quasi_uniform" || mode == "quasi") {
    return BsplineBasisMode::kQuasiUniform;
  }
  return BsplineBasisMode::kUniformClamped;
}

BsplineBasisMode bsplineBasisModeFromInt(int mode)
{
  switch (mode) {
    case 0:
      return BsplineBasisMode::kUniformOpen;
    case 1:
      return BsplineBasisMode::kUniformClamped;
    case 2:
      return BsplineBasisMode::kNonUniformClamped;
    case 3:
      return BsplineBasisMode::kQuasiUniform;
    default:
      return BsplineBasisMode::kQuasiUniform;
  }
}

BsplineParamMode bsplineParamModeFromInt(int mode)
{
  switch (mode) {
    case 0:
      return BsplineParamMode::kUniformSpaced;
    case 2:
      return BsplineParamMode::kChordLength;
    case 1:
    default:
      return BsplineParamMode::kCentripetal;
  }
}

BsplineControlPointMethod bsplineControlPointMethodFromInt(int method)
{
  switch (method) {
    case 1:
      return BsplineControlPointMethod::kInterpolationControl;
    case 2:
      return BsplineControlPointMethod::kApproximationControl;
    case 0:
    default:
      return BsplineControlPointMethod::kDirect;
  }
}

std::string toString(BsplineBasisMode mode)
{
  switch (mode) {
    case BsplineBasisMode::kUniformOpen:
      return "uniform_open";
    case BsplineBasisMode::kUniformClamped:
      return "uniform_clamped";
    case BsplineBasisMode::kNonUniformClamped:
      return "non_uniform_clamped";
    case BsplineBasisMode::kQuasiUniform:
      return "quasi_uniform";
  }
  return "uniform_clamped";
}

BsplineCurve::BsplineCurve(
  double sample_step,
  int degree,
  BsplineParamMode param_mode,
  BsplineBasisMode basis_mode,
  BsplineControlPointMethod control_point_method)
: sample_step_(sample_step),
  degree_(degree),
  param_mode_(param_mode),
  basis_mode_(basis_mode),
  control_point_method_(control_point_method)
{
}

void BsplineCurve::setSampleStep(double sample_step)
{
  sample_step_ = sample_step;
}

void BsplineCurve::setDegree(int degree)
{
  degree_ = degree;
}

void BsplineCurve::setParamMode(BsplineParamMode param_mode)
{
  param_mode_ = param_mode;
}

void BsplineCurve::setBasisMode(BsplineBasisMode basis_mode)
{
  basis_mode_ = basis_mode;
}

void BsplineCurve::setControlPointMethod(BsplineControlPointMethod control_point_method)
{
  control_point_method_ = control_point_method;
}

double BsplineCurve::sampleStep() const
{
  return sample_step_;
}

int BsplineCurve::degree() const
{
  return degree_;
}

BsplineParamMode BsplineCurve::paramMode() const
{
  return param_mode_;
}

BsplineBasisMode BsplineCurve::basisMode() const
{
  return basis_mode_;
}

BsplineControlPointMethod BsplineCurve::controlPointMethod() const
{
  return control_point_method_;
}

std::vector<double> BsplineCurve::makeKnotVector(
  const std::vector<Eigen::Vector2d> & reference_points) const
{
  const int point_count = static_cast<int>(reference_points.size());
  switch (basis_mode_) {
    case BsplineBasisMode::kUniformOpen:
      return makeUniformOpenKnots(point_count, degree_);
    case BsplineBasisMode::kNonUniformClamped:
      return makeNonUniformClampedKnots(reference_points, degree_);
    case BsplineBasisMode::kQuasiUniform:
      return makeQuasiUniformKnots(point_count, degree_);
    case BsplineBasisMode::kUniformClamped:
    default:
      return makeUniformClampedKnots(point_count, degree_);
  }
}

std::vector<double> BsplineCurve::paramSelection(
  const std::vector<Eigen::Vector2d> & points) const
{
  const size_t point_count = points.size();
  std::vector<double> parameters(point_count, 0.0);
  if (point_count < 2U) {
    return parameters;
  }

  if (param_mode_ == BsplineParamMode::kUniformSpaced) {
    for (size_t index = 0; index < point_count; ++index) {
      parameters[index] =
        static_cast<double>(index) / static_cast<double>(point_count - 1U);
    }
    return parameters;
  }

  std::vector<double> cumulative_distances(point_count - 1U, 0.0);
  double distance_sum = 0.0;
  for (size_t index = 0; index + 1U < point_count; ++index) {
    const double distance = (points[index + 1U] - points[index]).norm();
    const double segment_distance =
      param_mode_ == BsplineParamMode::kChordLength ? distance : std::sqrt(distance);
    distance_sum += segment_distance;
    cumulative_distances[index] = distance_sum;
  }

  if (distance_sum <= 1e-9) {
    for (size_t index = 1U; index < point_count; ++index) {
      parameters[index] =
        static_cast<double>(index) / static_cast<double>(point_count - 1U);
    }
    return parameters;
  }

  for (size_t index = 1U; index < point_count; ++index) {
    parameters[index] = cumulative_distances[index - 1U] / distance_sum;
  }
  return parameters;
}

std::vector<Eigen::Vector2d> BsplineCurve::interpolationControlPoints(
  const std::vector<Eigen::Vector2d> & points,
  const std::vector<double> & parameters,
  const std::vector<double> & knot_vector) const
{
  const size_t point_count = points.size();
  if (point_count == 0U || parameters.size() != point_count) {
    return {};
  }

  Eigen::MatrixXd basis_matrix = Eigen::MatrixXd::Zero(point_count, point_count);
  Eigen::MatrixXd data_matrix(point_count, 2);
  for (size_t row = 0; row < point_count; ++row) {
    for (size_t column = 0; column < point_count; ++column) {
      basis_matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
        basis(
        static_cast<int>(column),
        degree_,
        toSplineParameter(parameters[row], static_cast<int>(point_count), degree_, knot_vector, basis_mode_),
        knot_vector);
    }
    data_matrix(static_cast<Eigen::Index>(row), 0) = points[row].x();
    data_matrix(static_cast<Eigen::Index>(row), 1) = points[row].y();
  }
  basis_matrix(
    static_cast<Eigen::Index>(point_count - 1U),
    static_cast<Eigen::Index>(point_count - 1U)) = 1.0;

  const Eigen::MatrixXd control_matrix =
    basis_matrix.colPivHouseholderQr().solve(data_matrix);

  std::vector<Eigen::Vector2d> control_points(point_count);
  for (size_t index = 0; index < point_count; ++index) {
    control_points[index] = {
      control_matrix(static_cast<Eigen::Index>(index), 0),
      control_matrix(static_cast<Eigen::Index>(index), 1)};
  }
  return control_points;
}

std::vector<Eigen::Vector2d> BsplineCurve::approximationControlPoints(
  const std::vector<Eigen::Vector2d> & points,
  const std::vector<double> & parameters,
  const std::vector<double> & knot_vector) const
{
  const size_t point_count = points.size();
  if (point_count <= 2U || parameters.size() != point_count) {
    return points;
  }

  const size_t control_point_count = point_count - 1U;
  if (control_point_count <= 2U) {
    return points;
  }

  Eigen::MatrixXd data_matrix(point_count, 2);
  for (size_t row = 0; row < point_count; ++row) {
    data_matrix(static_cast<Eigen::Index>(row), 0) = points[row].x();
    data_matrix(static_cast<Eigen::Index>(row), 1) = points[row].y();
  }

  Eigen::MatrixXd basis_matrix = Eigen::MatrixXd::Zero(point_count, control_point_count);
  for (size_t row = 0; row < point_count; ++row) {
    for (size_t column = 0; column < control_point_count; ++column) {
      basis_matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
        basis(
        static_cast<int>(column),
        degree_,
        toSplineParameter(parameters[row], static_cast<int>(point_count), degree_, knot_vector, basis_mode_),
        knot_vector);
    }
  }

  Eigen::MatrixXd reduced_basis_matrix =
    Eigen::MatrixXd::Zero(point_count - 2U, control_point_count - 2U);
  for (size_t row = 1U; row + 1U < point_count; ++row) {
    for (size_t column = 1U; column + 1U < control_point_count; ++column) {
      reduced_basis_matrix(
        static_cast<Eigen::Index>(row - 1U),
        static_cast<Eigen::Index>(column - 1U)) =
        basis_matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column));
    }
  }

  Eigen::MatrixXd reduced_targets = Eigen::MatrixXd::Zero(point_count - 2U, 2);
  for (size_t row = 1U; row + 1U < point_count; ++row) {
    reduced_targets(static_cast<Eigen::Index>(row - 1U), 0) =
      data_matrix(static_cast<Eigen::Index>(row), 0) -
      basis_matrix(static_cast<Eigen::Index>(row), 0) * data_matrix(0, 0) -
      basis_matrix(static_cast<Eigen::Index>(row),
      static_cast<Eigen::Index>(control_point_count - 1U)) *
      data_matrix(static_cast<Eigen::Index>(point_count - 1U), 0);
    reduced_targets(static_cast<Eigen::Index>(row - 1U), 1) =
      data_matrix(static_cast<Eigen::Index>(row), 1) -
      basis_matrix(static_cast<Eigen::Index>(row), 0) * data_matrix(0, 1) -
      basis_matrix(static_cast<Eigen::Index>(row),
      static_cast<Eigen::Index>(control_point_count - 1U)) *
      data_matrix(static_cast<Eigen::Index>(point_count - 1U), 1);
  }

  const Eigen::MatrixXd interior_control_matrix =
    reduced_basis_matrix.colPivHouseholderQr().solve(reduced_targets);

  std::vector<Eigen::Vector2d> control_points(control_point_count);
  control_points.front() = points.front();
  control_points.back() = points.back();
  for (size_t index = 1U; index + 1U < control_point_count; ++index) {
    control_points[index] = {
      interior_control_matrix(static_cast<Eigen::Index>(index - 1U), 0),
      interior_control_matrix(static_cast<Eigen::Index>(index - 1U), 1)};
  }
  return control_points;
}

std::vector<Eigen::Vector2d> BsplineCurve::makeControlPoints(
  const std::vector<Eigen::Vector2d> & reference_points) const
{
  if (reference_points.size() <= static_cast<size_t>(degree_)) {
    return {};
  }
  if (control_point_method_ == BsplineControlPointMethod::kDirect) {
    return reference_points;
  }

  const std::vector<double> parameters = paramSelection(reference_points);
  const std::vector<double> knot_vector = makeKnotVector(reference_points);
  if (knot_vector.empty()) {
    return {};
  }
  if (control_point_method_ == BsplineControlPointMethod::kApproximationControl) {
    return approximationControlPoints(reference_points, parameters, knot_vector);
  }
  return interpolationControlPoints(reference_points, parameters, knot_vector);
}

double BsplineCurve::basis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots) const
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

double BsplineCurve::firstDerivativeBasis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots) const
{
  if (degree <= 0 ||
    basis_index < 0 ||
    basis_index + degree + 1 >= static_cast<int>(knots.size()))
  {
    return 0.0;
  }

  double left = 0.0;
  const double left_denominator =
    knots[static_cast<size_t>(basis_index + degree)] -
    knots[static_cast<size_t>(basis_index)];
  if (left_denominator > kBasisEpsilon) {
    left =
      static_cast<double>(degree) / left_denominator *
      basis(basis_index, degree - 1, parameter, knots);
  }

  double right = 0.0;
  const double right_denominator =
    knots[static_cast<size_t>(basis_index + degree + 1)] -
    knots[static_cast<size_t>(basis_index + 1)];
  if (right_denominator > kBasisEpsilon) {
    right =
      static_cast<double>(degree) / right_denominator *
      basis(basis_index + 1, degree - 1, parameter, knots);
  }

  return left - right;
}

double BsplineCurve::secondDerivativeBasis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots) const
{
  if (degree <= 1 ||
    basis_index < 0 ||
    basis_index + degree + 1 >= static_cast<int>(knots.size()))
  {
    return 0.0;
  }

  double left = 0.0;
  const double left_denominator =
    knots[static_cast<size_t>(basis_index + degree)] -
    knots[static_cast<size_t>(basis_index)];
  if (left_denominator > kBasisEpsilon) {
    left =
      static_cast<double>(degree) / left_denominator *
      firstDerivativeBasis(basis_index, degree - 1, parameter, knots);
  }

  double right = 0.0;
  const double right_denominator =
    knots[static_cast<size_t>(basis_index + degree + 1)] -
    knots[static_cast<size_t>(basis_index + 1)];
  if (right_denominator > kBasisEpsilon) {
    right =
      static_cast<double>(degree) / right_denominator *
      firstDerivativeBasis(basis_index + 1, degree - 1, parameter, knots);
  }

  return left - right;
}

BsplineCurveState BsplineCurve::evaluateState(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knot_vector,
  double parameter) const
{
  BsplineCurveState state;
  const int point_count = static_cast<int>(control_points.size());
  if (degree_ <= 0 ||
    point_count <= degree_ ||
    knot_vector.size() != static_cast<size_t>(point_count + degree_ + 1))
  {
    return state;
  }

  const double end_parameter = parameterEnd(point_count, knot_vector, basis_mode_);
  double eval_parameter = parameter;
  const bool at_end = std::abs(parameter - end_parameter) <= kBasisEpsilon;
  if (at_end) {
    eval_parameter =
      std::nextafter(end_parameter, -std::numeric_limits<double>::infinity());
  }

  for (int index = 0; index < point_count; ++index) {
    const double basis_value = basis(index, degree_, eval_parameter, knot_vector);
    const double first = firstDerivativeBasis(index, degree_, eval_parameter, knot_vector);
    const double second = secondDerivativeBasis(index, degree_, eval_parameter, knot_vector);
    state.x += basis_value * control_points[static_cast<size_t>(index)].x();
    state.y += basis_value * control_points[static_cast<size_t>(index)].y();
    state.dx += first * control_points[static_cast<size_t>(index)].x();
    state.dy += first * control_points[static_cast<size_t>(index)].y();
    state.ddx += second * control_points[static_cast<size_t>(index)].x();
    state.ddy += second * control_points[static_cast<size_t>(index)].y();
  }

  if (at_end && isClampedMode(basis_mode_)) {
    state.x = control_points.back().x();
    state.y = control_points.back().y();
  }
  return state;
}

BsplineCurvePoint BsplineCurve::evaluate(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knot_vector,
  double parameter,
  double arc_length) const
{
  const BsplineCurveState state = evaluateState(control_points, knot_vector, parameter);

  BsplineCurvePoint point;
  point.u = parameter;
  point.x = state.x;
  point.y = state.y;
  point.yaw = std::atan2(state.dy, state.dx);
  point.curvature = curvatureFromState(state);
  point.arc_length = arc_length;
  return point;
}

std::vector<BsplineCurvePoint> BsplineCurve::sampleByArcLength(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knot_vector) const
{
  std::vector<BsplineCurvePoint> sampled_points;
  const int point_count = static_cast<int>(control_points.size());
  if (degree_ <= 0 ||
    point_count <= degree_ ||
    knot_vector.size() != static_cast<size_t>(point_count + degree_ + 1) ||
    sample_step_ <= 1e-6)
  {
    return sampled_points;
  }

  const double start_parameter = parameterStart(point_count, degree_, knot_vector, basis_mode_);
  const double end_parameter = parameterEnd(point_count, knot_vector, basis_mode_);
  if (end_parameter <= start_parameter) {
    return sampled_points;
  }

  double control_polygon_length = 0.0;
  for (size_t index = 1U; index < control_points.size(); ++index) {
    control_polygon_length += (control_points[index] - control_points[index - 1U]).norm();
  }

  const int dense_count = std::max(
    64,
    static_cast<int>(
      std::ceil(std::max(control_polygon_length, sample_step_) / sample_step_)) * 4);
  std::vector<double> dense_parameters;
  std::vector<double> arc_lengths;
  dense_parameters.reserve(static_cast<size_t>(dense_count + 1));
  arc_lengths.reserve(static_cast<size_t>(dense_count + 1));

  BsplineCurveState previous = evaluateState(control_points, knot_vector, start_parameter);
  dense_parameters.push_back(start_parameter);
  arc_lengths.push_back(0.0);
  for (int index = 1; index <= dense_count; ++index) {
    const double ratio = static_cast<double>(index) / static_cast<double>(dense_count);
    const double parameter =
      start_parameter + ratio * (end_parameter - start_parameter);
    const BsplineCurveState current = evaluateState(control_points, knot_vector, parameter);
    const double ds = std::hypot(current.x - previous.x, current.y - previous.y);
    dense_parameters.push_back(parameter);
    arc_lengths.push_back(arc_lengths.back() + ds);
    previous = current;
  }

  const double total_length = arc_lengths.back();
  if (total_length <= 1e-9) {
    return sampled_points;
  }

  const int interval_count = std::max(
    1,
    static_cast<int>(std::llround(total_length / sample_step_)));
  const int sample_count = interval_count + 1;
  sampled_points.reserve(static_cast<size_t>(sample_count));

  size_t dense_segment = 0U;
  const double ds = total_length / static_cast<double>(interval_count);
  for (int index = 0; index < sample_count; ++index) {
    const double target_s = static_cast<double>(index) * ds;
    while (dense_segment + 1U < arc_lengths.size() &&
      arc_lengths[dense_segment + 1U] < target_s)
    {
      ++dense_segment;
    }

    double parameter = dense_parameters.back();
    if (dense_segment + 1U < arc_lengths.size()) {
      const double s0 = arc_lengths[dense_segment];
      const double s1 = arc_lengths[dense_segment + 1U];
      const double ratio = (s1 > s0) ? (target_s - s0) / (s1 - s0) : 0.0;
      parameter =
        dense_parameters[dense_segment] +
        ratio * (dense_parameters[dense_segment + 1U] - dense_parameters[dense_segment]);
    }

    sampled_points.push_back(evaluate(control_points, knot_vector, parameter, target_s));
  }
  return sampled_points;
}

double BsplineCurve::maximumAbsCurvature(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knot_vector,
  int sample_count) const
{
  const int point_count = static_cast<int>(control_points.size());
  if (degree_ <= 0 ||
    point_count <= degree_ ||
    knot_vector.size() != static_cast<size_t>(point_count + degree_ + 1))
  {
    return 0.0;
  }

  const int span_count = std::max(1, point_count - degree_);
  const int evaluation_count = std::max(std::max(9, span_count * 8 + 1), sample_count);
  const double start_parameter = parameterStart(point_count, degree_, knot_vector, basis_mode_);
  const double end_parameter = parameterEnd(point_count, knot_vector, basis_mode_);
  double maximum_curvature = 0.0;
  for (int index = 0; index < evaluation_count; ++index) {
    const double ratio =
      static_cast<double>(index) / static_cast<double>(evaluation_count - 1);
    const double parameter =
      start_parameter + ratio * (end_parameter - start_parameter);
    maximum_curvature = std::max(
      maximum_curvature,
      std::abs(curvatureFromState(evaluateState(control_points, knot_vector, parameter))));
  }
  return maximum_curvature;
}

}  // namespace six_param_bspline_osqp_generator
