#ifndef SIX_PARAM_BSPLINE_OSQP_GENERATOR__BSPLINE_CURVE_HPP_
#define SIX_PARAM_BSPLINE_OSQP_GENERATOR__BSPLINE_CURVE_HPP_

#include <Eigen/Dense>

#include <string>
#include <vector>

namespace six_param_bspline_osqp_generator
{

enum class BsplineBasisMode
{
  kUniformOpen = 0,
  kUniformClamped = 1,
  kNonUniformClamped = 2,
  kQuasiUniform = 3,
};

enum class BsplineParamMode
{
  kUniformSpaced = 0,
  kCentripetal = 1,
  kChordLength = 2,
};

enum class BsplineControlPointMethod
{
  kDirect = 0,
  kInterpolationControl = 1,
  kApproximationControl = 2,
};

struct BsplineCurveState
{
  double x{0.0};
  double y{0.0};
  double dx{0.0};
  double dy{0.0};
  double ddx{0.0};
  double ddy{0.0};
};

struct BsplineCurvePoint
{
  double u{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double curvature{0.0};
  double arc_length{0.0};
};

BsplineBasisMode parseBsplineBasisMode(const std::string & mode);
std::string toString(BsplineBasisMode mode);
BsplineBasisMode bsplineBasisModeFromInt(int mode);
BsplineParamMode bsplineParamModeFromInt(int mode);
BsplineControlPointMethod bsplineControlPointMethodFromInt(int method);

class BsplineCurve
{
public:
  BsplineCurve(
    double sample_step = 0.05,
    int degree = 3,
    BsplineParamMode param_mode = BsplineParamMode::kCentripetal,
    BsplineBasisMode basis_mode = BsplineBasisMode::kQuasiUniform,
    BsplineControlPointMethod control_point_method = BsplineControlPointMethod::kDirect);

  void setSampleStep(double sample_step);
  void setDegree(int degree);
  void setParamMode(BsplineParamMode param_mode);
  void setBasisMode(BsplineBasisMode basis_mode);
  void setControlPointMethod(BsplineControlPointMethod control_point_method);

  double sampleStep() const;
  int degree() const;
  BsplineParamMode paramMode() const;
  BsplineBasisMode basisMode() const;
  BsplineControlPointMethod controlPointMethod() const;

  std::vector<double> makeKnotVector(
    const std::vector<Eigen::Vector2d> & reference_points) const;

  std::vector<double> paramSelection(
    const std::vector<Eigen::Vector2d> & points) const;

  std::vector<Eigen::Vector2d> interpolationControlPoints(
    const std::vector<Eigen::Vector2d> & points,
    const std::vector<double> & parameters,
    const std::vector<double> & knot_vector) const;

  std::vector<Eigen::Vector2d> approximationControlPoints(
    const std::vector<Eigen::Vector2d> & points,
    const std::vector<double> & parameters,
    const std::vector<double> & knot_vector) const;

  std::vector<Eigen::Vector2d> makeControlPoints(
    const std::vector<Eigen::Vector2d> & reference_points) const;

  BsplineCurveState evaluateState(
    const std::vector<Eigen::Vector2d> & control_points,
    const std::vector<double> & knot_vector,
    double parameter) const;

  BsplineCurvePoint evaluate(
    const std::vector<Eigen::Vector2d> & control_points,
    const std::vector<double> & knot_vector,
    double parameter,
    double arc_length = 0.0) const;

  std::vector<BsplineCurvePoint> sampleByArcLength(
    const std::vector<Eigen::Vector2d> & control_points,
    const std::vector<double> & knot_vector) const;

  double maximumAbsCurvature(
    const std::vector<Eigen::Vector2d> & control_points,
    const std::vector<double> & knot_vector,
    int sample_count = 0) const;

private:
  double basis(
    int basis_index,
    int degree,
    double parameter,
    const std::vector<double> & knots) const;

  double firstDerivativeBasis(
    int basis_index,
    int degree,
    double parameter,
    const std::vector<double> & knots) const;

  double secondDerivativeBasis(
    int basis_index,
    int degree,
    double parameter,
    const std::vector<double> & knots) const;

  double sample_step_{0.05};
  int degree_{3};
  BsplineParamMode param_mode_{BsplineParamMode::kCentripetal};
  BsplineBasisMode basis_mode_{BsplineBasisMode::kQuasiUniform};
  BsplineControlPointMethod control_point_method_{BsplineControlPointMethod::kDirect};
};

}  // namespace six_param_bspline_osqp_generator

#endif  // SIX_PARAM_BSPLINE_OSQP_GENERATOR__BSPLINE_CURVE_HPP_
