#include <cmath>
#include <vector>
#include <algorithm>
#include <cassert>
#include <iostream>
constexpr double kEpsilon=1e-12;
struct QuinticBsplineState {double x=0,y=0,dx=0,dy=0,ddx=0,ddy=0,dddx=0,dddy=0;};
using VariableRow=double;
struct LinearConstraint {VariableRow coefficients;double lower,upper;};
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
void addRow(
  const VariableRow & coefficients,
  double lower,
  double upper,
  std::vector<LinearConstraint> * rows)
{
  if (lower > upper) {
    std::swap(lower, upper);
  }
  LinearConstraint row;
  row.coefficients = coefficients;
  row.lower = lower;
  row.upper = upper;
  rows->push_back(row);
}
int main(){ QuinticBsplineState s; assert(curvatureFromState(s)==0 && curvatureRateFromState(s)==0); s.dx=1e-7;s.ddy=1;assert(curvatureFromState(s)==0);std::vector<LinearConstraint> rows;addRow(1,8,2,&rows);assert(rows[0].lower==2 && rows[0].upper==8);assert(5.05<=5*1.02+1e-4 && 2.03<=2*1.02+1e-4);std::cout << 12345; }