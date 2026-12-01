#include <iostream>
#include <iomanip>
#include <cstdlib>
#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"
using namespace hermite_quintic_bspline_osqp_generator;
int main(int argc,char** argv){
  Pose2d s,g;g.x=2;g.y=.005;
  if(argc>=7){s.x=std::atof(argv[1]);s.y=std::atof(argv[2]);s.yaw=std::atof(argv[3]);g.x=std::atof(argv[4]);g.y=std::atof(argv[5]);g.yaw=std::atof(argv[6]);}
  GeneratorConfig c;c.hermite.control_point_count=10;c.constraints.max_curvature=5;c.constraints.max_curvature_rate=5;c.output_sample_step=.01;
  if(argc>7)c.hermite.control_point_count=std::atoi(argv[7]);
  GeneratorResult r;HermiteQuinticBsplineOsqpGenerator(c).generate(s,g,&r);
  std::cout<<std::setprecision(17)<<"{\"success\":"<<(r.success?"true":"false")<<",\"iterations\":"<<r.solver_iterations<<",\"curvature\":"<<r.maximum_abs_curvature<<",\"rate\":"<<r.maximum_abs_curvature_rate<<",\"control_points\":[";
  for(size_t i=0;i<r.control_points.size();++i){if(i)std::cout<<',';std::cout<<'['<<r.control_points[i].x()<<','<<r.control_points[i].y()<<']';}
  std::cout<<"],\"sample_count\":"<<r.sampled_path.size()<<"}\n";return 0;
}
