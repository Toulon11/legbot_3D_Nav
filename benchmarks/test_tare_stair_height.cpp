#include <viewpoint_manager/viewpoint_manager.h>
#include <cassert>
#include <iostream>

// Calls the actual locked native implementation. No alternate height model.
int main(int argc,char**argv) {
  ros::init(argc,argv,"tare_stair_height_fixture");
  ros::NodeHandle nh("~");
  nh.setParam("viewpoint_manager/number_x",10);
  nh.setParam("viewpoint_manager/number_y",10);
  nh.setParam("viewpoint_manager/number_z",1);
  nh.setParam("viewpoint_manager/resolution_x",.6);
  nh.setParam("viewpoint_manager/resolution_y",.6);
  nh.setParam("viewpoint_manager/resolution_z",0.);
  nh.setParam("kViewPointHeightFromTerrain",.32);
  for(bool high_first:{true,false}) {
    viewpoint_manager_ns::ViewPointManager manager(nh);
    manager.UpdateRobotPosition(Eigen::Vector3d(0.,0.,.32));
    const auto origin=manager.GetOrigin();
    pcl::PointXYZI high,low;
    high.x=origin.x()+.6*6+.15; high.y=origin.y()+.6*5+.15;
    high.z=.23;high.intensity=0.;
    low=high;low.x+=.2;low.z=.02;
    const int index=manager.GetViewPointInd(Eigen::Vector3d(high.x,high.y,high.z));
    assert(index==manager.GetViewPointInd(Eigen::Vector3d(low.x,low.y,low.z)));
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    cloud->push_back(high_first?high:low);
    manager.SetViewPointHeightWithTerrain(cloud);
    const double first=manager.GetViewPointHeight(index);
    cloud->clear();cloud->push_back(high_first?low:high);
    manager.SetViewPointHeightWithTerrain(cloud);
    const double last=manager.GetViewPointHeight(index);
    assert(std::abs(last-.34)<1e-5);
    std::cout<<"same_native_cell high_first="<<high_first
             <<" first_body_z="<<first<<" final_body_z="<<last
             <<" upper_tread_body_z="<<.55<<std::endl;
  }
  ros::param::del(nh.getNamespace());
}
