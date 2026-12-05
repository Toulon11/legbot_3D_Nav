#include <cassert>
#include <chrono>
#include <iostream>
#include <traj_utils/polynomial_traj.h>
int main(){
 Eigen::MatrixXd p(3,9);Eigen::VectorXd t(8);
 for(int i=0;i<9;++i)p.col(i)=Eigen::Vector3d(.21*i,.3*std::sin(.7*i),.32+.12*i);
 for(int i=0;i<8;++i)t(i)=.4+.07*(i%3);
 Eigen::Vector3d v(.1,-.05,.02),a(.01,0.,-.01),end(-.02,.03,0.);
 auto traj=PolynomialTraj::minSnapTraj(p,v,end,a,-a,t);traj.init();
 // Frozen samples from the original dense solver, including nonzero endpoint
 // derivatives: numerical optimization must not change reference geometry.
 const double ts[]={.17,.51,1.32,2.81};
 const Eigen::Vector3d expected[]={
  {.04356933383788427,.026171811511718032,.3408026531943624},
  {.289077059449959,.2634660988605245,.48733733124509},
  {.583180040936279,.27172949192425355,.6527681025615709},
  {1.2563929926005797,-.2586407634527873,1.0379147481157949}};
 for(int i=0;i<4;++i)assert((traj.evaluate(ts[i])-expected[i]).norm()<1e-8);
 assert((traj.evaluateVel(0.)-v).norm()<1e-8);
 assert((traj.evaluateAcc(0.)-a).norm()<1e-8);
 assert((traj.evaluateVel(traj.getTimeSum())-end).norm()<1e-8);
 assert((traj.evaluateAcc(traj.getTimeSum())+a).norm()<1e-8);
 double elapsed=0.;
 for(int i=0;i<8;++i){
  elapsed+=t(i);assert((traj.evaluate(elapsed)-p.col(i+1)).norm()<1e-8);
  if(i<7){
   assert((traj.evaluateVel(elapsed-1e-6)-traj.evaluateVel(elapsed+1e-6)).norm()<1e-4);
   assert((traj.evaluateAcc(elapsed-1e-6)-traj.evaluateAcc(elapsed+1e-6)).norm()<1e-3);
  }
 }
 // Long dense stair/corridor reference: retain every waypoint, stay finite,
 // and maintain endpoint/continuity constraints without a dense Hessian.
 p.resize(3,365);t.resize(364);
 for(int i=0;i<365;++i)p.col(i)=Eigen::Vector3d(.2*i,.3*std::sin(.08*i),.32+.01*i);
 for(int i=0;i<364;++i)t(i)=.4;
 auto start=std::chrono::steady_clock::now();
 traj=PolynomialTraj::minSnapTraj(p,v,end,a,-a,t);traj.init();
 std::cout<<"365-point solve seconds="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<'\n';
 for(int i=0;i<365;++i)assert((traj.evaluate(.4*i)-p.col(i)).norm()<1e-7);
 for(double s=0.;s<traj.getTimeSum();s+=.1)assert(traj.evaluate(s).allFinite() && traj.evaluateVel(s).allFinite());
 bool rejected=false;t(2)=0.;
 try{PolynomialTraj::minSnapTraj(p,v,end,a,-a,t);}catch(const std::invalid_argument &){rejected=true;}
 assert(rejected);
}
