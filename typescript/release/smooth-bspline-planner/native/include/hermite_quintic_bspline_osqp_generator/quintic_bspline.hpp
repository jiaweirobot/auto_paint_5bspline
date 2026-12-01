#ifndef HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__QUINTIC_BSPLINE_HPP_
#define HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__QUINTIC_BSPLINE_HPP_

#include <Eigen/Core>

#include <vector>

namespace hermite_quintic_bspline_osqp_generator
{

constexpr int kQuinticDegree = 5;

struct QuinticBsplineState
{
  double x{0.0};
  double y{0.0};
  double dx{0.0};
  double dy{0.0};
  double ddx{0.0};
  double ddy{0.0};
  double dddx{0.0};
  double dddy{0.0};
};

struct QuinticBsplineSample
{
  double u{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double curvature{0.0};
  double curvature_rate{0.0};
  double arc_length{0.0};
};

struct CurvatureStatistics
{
  double maximum_abs_curvature{0.0};
  double maximum_abs_curvature_rate{0.0};
};

std::vector<double> makeUniformClampedKnotVector(int control_point_count);

double basis(
  int basis_index,
  int degree,
  double parameter,
  const std::vector<double> & knots);

double derivativeBasis(
  int basis_index,
  int degree,
  int derivative_order,
  double parameter,
  const std::vector<double> & knots);

QuinticBsplineState evaluateQuinticBspline(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double parameter);

double curvatureFromState(const QuinticBsplineState & state);

// Exact derivative of curvature with respect to arc length:
// d kappa / ds = (v x j) / q^2 - 3 (v x a) (v . a) / q^3,
// where v=C'(u), a=C''(u), j=C'''(u), q=v.v.
double curvatureRateFromState(const QuinticBsplineState & state);

CurvatureStatistics analyzeCurvature(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  int sample_count);

std::vector<QuinticBsplineSample> sampleQuinticBsplineByArcLength(
  const std::vector<Eigen::Vector2d> & control_points,
  const std::vector<double> & knots,
  double sample_step);

}  // namespace hermite_quintic_bspline_osqp_generator

#endif  // HERMITE_QUINTIC_BSPLINE_OSQP_GENERATOR__QUINTIC_BSPLINE_HPP_
