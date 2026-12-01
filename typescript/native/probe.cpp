#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <fstream>
#include <cmath>
#include "hermite_quintic_bspline_osqp_generator/hermite_quintic_bspline_osqp_generator.hpp"
using namespace hermite_quintic_bspline_osqp_generator;
int main(int argc,char** argv){
  Pose2d s,g;g.x=2;g.y=.005;
  if(argc>=7){s.x=std::atof(argv[1]);s.y=std::atof(argv[2]);s.yaw=std::atof(argv[3]);g.x=std::atof(argv[4]);g.y=std::atof(argv[5]);g.yaw=std::atof(argv[6]);}
  GeneratorConfig c;c.hermite.control_point_count=10;c.constraints.max_curvature=5;c.constraints.max_curvature_rate=5;c.output_sample_step=.01;
  if(argc>7)c.hermite.control_point_count=std::atoi(argv[7]);
  if(argc>9)c.constraints.max_curvature_rate=std::atof(argv[9]);
  GeneratorResult r;HermiteQuinticBsplineOsqpGenerator(c).generate(s,g,&r);
  if(argc>8 && !r.control_points.empty()){
    const std::string prefix=argv[8];
    std::ofstream arc(prefix+"_arc.csv"),dense(prefix+"_dense.csv"),controls(prefix+"_controls.csv");
    if(!arc||!dense||!controls){std::cerr<<"Cannot open export files\n";return 2;}
    arc<<std::setprecision(17)<<"u,x,y,yaw_rad,curvature,curvature_rate,arc_length\n";
    for(const auto& p:r.sampled_path)arc<<p.u<<','<<p.x<<','<<p.y<<','<<p.yaw<<','<<p.curvature<<','<<p.curvature_rate<<','<<p.arc_length<<'\n';
    controls<<std::setprecision(17)<<"index,x,y\n";
    for(size_t i=0;i<r.control_points.size();++i)controls<<i<<','<<r.control_points[i].x()<<','<<r.control_points[i].y()<<'\n';
    dense<<std::setprecision(17)<<"u,x,y,yaw_rad,curvature,curvature_rate,arc_length,dx,dy,ddx,ddy,dddx,dddy\n";
    double length=0;QuinticBsplineState previous;
    for(int i=0;i<=20000;++i){const double u=i/20000.0;const auto p=evaluateQuinticBspline(r.control_points,r.knot_vector,u);
      if(i)length+=std::hypot(p.x-previous.x,p.y-previous.y);previous=p;
      dense<<u<<','<<p.x<<','<<p.y<<','<<std::atan2(p.dy,p.dx)<<','<<curvatureFromState(p)<<','<<curvatureRateFromState(p)<<','<<length<<','<<p.dx<<','<<p.dy<<','<<p.ddx<<','<<p.ddy<<','<<p.dddx<<','<<p.dddy<<'\n';
    }
  }
  std::cout<<std::setprecision(17)<<"{\"success\":"<<(r.success?"true":"false")<<",\"iterations\":"<<r.solver_iterations<<",\"curvature\":"<<r.maximum_abs_curvature<<",\"rate\":"<<r.maximum_abs_curvature_rate<<",\"control_points\":[";
  for(size_t i=0;i<r.control_points.size();++i){if(i)std::cout<<',';std::cout<<'['<<r.control_points[i].x()<<','<<r.control_points[i].y()<<']';}
  std::cout<<"],\"sample_count\":"<<r.sampled_path.size()<<"}\n";return 0;
}
