#include <emscripten/bind.h>
#include <cmath>
#include <stdexcept>
#include "diagnostics.hpp"
#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"
using emscripten::val;
namespace h = hermite_quintic_bspline_osqp_generator;
template<class T> void read(const val& o, const char* key, T& target) {
  if (!o.isUndefined() && !o[key].isUndefined()) target=o[key].as<T>();
}
val point(const Eigen::Vector2d& p) {auto v=val::object();v.set("x",p.x());v.set("y",p.y());return v;}
val solve(const val& s,const val& e,const val& options) {
  h::Pose2d start,goal;
  read(s,"x",start.x);read(s,"y",start.y);read(s,"yaw",start.yaw);read(s,"forward",start.forward);
  read(e,"x",goal.x);read(e,"y",goal.y);read(e,"yaw",goal.yaw);read(e,"forward",goal.forward);
  h::GeneratorConfig c;
  auto a=options["hermite"];
  read(a,"tangent_scale",c.hermite.tangent_scale);read(a,"control_point_count",c.hermite.control_point_count);
  a=options["weights"];
#define W(key) read(a,#key,c.weights.key)
  W(reference);W(first_difference);W(second_difference);W(third_difference);W(regularization);
#undef W
  a=options["constraints"];
#define C(key) read(a,#key,c.constraints.key)
  C(max_curvature);C(max_curvature_rate);C(enforce_start_curvature);C(start_curvature_target);C(enforce_goal_curvature);C(goal_curvature_target);C(curvature_sample_count);C(position_constraint_sample_count);C(max_sequential_convexification_iterations);C(constraint_satisfaction_tolerance);C(position_corridor_margin);C(endpoint_handle_min);C(endpoint_handle_max);
#undef C
  if(!a.isUndefined()) a=a["global_position_bounds"];
#define B(key) read(a,#key,c.constraints.global_position_bounds.key)
  B(enabled);B(x_min);B(x_max);B(y_min);B(y_max);
#undef B
  a=options["osqp"];
#define O(key) read(a,#key,c.osqp.key)
  O(max_iter);O(time_limit);O(verbose);O(scaled_termination);O(warm_start);O(eps_abs);O(eps_rel);
#undef O
  read(options,"output_sample_step",c.output_sample_step);
  port_diagnostics::trace.clear();
  h::GeneratorResult r;
  try {h::HermiteQuinticBsplineOsqpGenerator(c).generate(start,goal,&r);}
  catch(const std::exception& ex){r.success=false;r.error_message=ex.what();}
  auto out=val::object();
  auto trace=val::array();
  for(size_t i=0;i<port_diagnostics::trace.size();++i){auto d=val::object();const auto& t=port_diagnostics::trace[i];d.set("status",t.status);d.set("iterations",t.iterations);d.set("objective",t.objective);d.set("primal_residual",t.primal);d.set("dual_residual",t.dual);trace.set(i,d);}
  out.set("qp_trace",trace);
#define R(key) out.set(#key,r.key)
  R(success);R(error_message);R(maximum_abs_curvature);R(maximum_abs_curvature_rate);R(max_curvature_limit);R(max_curvature_rate_limit);R(start_curvature);R(goal_curvature);R(start_curvature_target);R(goal_curvature_target);R(curvature_constraint_satisfied);R(curvature_rate_constraint_satisfied);R(start_curvature_constraint_satisfied);R(goal_curvature_constraint_satisfied);R(endpoint_curvature_constraint_satisfied);R(endpoint_zero_curvature_satisfied);R(endpoint_constraints_satisfied);R(solver_iterations);
#undef R
  auto cp=val::array(),seed=val::array(),knots=val::array(),samples=val::array();
  for(size_t i=0;i<r.control_points.size();++i)cp.set(i,point(r.control_points[i]));
  for(size_t i=0;i<r.hermite_samples.size();++i)seed.set(i,point(r.hermite_samples[i]));
  for(size_t i=0;i<r.knot_vector.size();++i)knots.set(i,r.knot_vector[i]);
  for(size_t i=0;i<r.sampled_path.size();++i){auto p=val::object();auto &v=r.sampled_path[i];
#define S(key) p.set(#key,v.key)
    S(u);S(x);S(y);S(yaw);S(curvature);S(curvature_rate);S(arc_length);
#undef S
    samples.set(i,p);
  }
  out.set("control_points",cp);out.set("hermite_samples",seed);out.set("knot_vector",knots);out.set("sampled_path",samples);return out;
}
EMSCRIPTEN_BINDINGS(hermite_solver){emscripten::function("generate",&solve);}
