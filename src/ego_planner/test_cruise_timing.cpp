#include <plan_manage/cruise_timing.h>
#include <cassert>
#include <iostream>

int main() {
  Eigen::MatrixXd controls(3,16);controls.setZero();
  for(int i=0;i<16;++i){controls(0,i)=.2*i;controls(2,i)=.5;}
  ego_planner::UniformBspline original(controls,3,1./3.),faster;
  const char *reason=nullptr;
  const bool accepted=ego_planner::cruiseTiming(original,1.,.5,2.,.1,faster,&reason);
  std::cout<<"retime result="<<reason<<std::endl;
  if(reason==std::string("spline_dynamics"))std::cout<<"bounds "<<ego_planner::splineDerivativeBound(faster,1)<<' '<<ego_planner::splineDerivativeBound(faster,2)<<' '<<ego_planner::splineDerivativeBound(faster,3)<<std::endl;
  assert(accepted);
  assert(faster.getTimeSum()<original.getTimeSum()*.95);
  auto a=original,b=faster;
  for(int order=0;order<=2;++order) {
    assert((a.evaluateDeBoorT(0.)-b.evaluateDeBoorT(0.)).norm()<1e-7);
    assert((a.evaluateDeBoorT(a.getTimeSum())-b.evaluateDeBoorT(b.getTimeSum())).norm()<1e-7);
    a=a.getDerivative();b=b.getDerivative();
  }
  assert(ego_planner::splineDerivativeBound(faster,1)<=1.000001);
  assert(ego_planner::splineDerivativeBound(faster,2)<=.500001);
  assert(ego_planner::splineDerivativeBound(faster,3)<=2.000001);
  std::cout<<"constant-speed straight duration "<<original.getTimeSum()<<" -> "<<faster.getTimeSum()<<'\n';
  for(int i=0;i<16;++i)controls(2,i)+=.02*i;
  assert(!ego_planner::cruiseTiming(ego_planner::UniformBspline(controls,3,1./3.),1.,.5,2.,.1,faster));
  for(int i=0;i<16;++i)controls.col(i)=Eigen::Vector3d(std::cos(i*.1),std::sin(i*.1),.5);
  assert(!ego_planner::cruiseTiming(ego_planner::UniformBspline(controls,3,1./3.),1.,.5,2.,.1,faster));
}
