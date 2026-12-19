#include <rolling_occupancy_grid/rolling_occupancy_grid.h>
#include <cassert>
#include <iostream>

int main(int argc,char**argv) {
  ros::init(argc,argv,"tare_free_ray_fixture",ros::init_options::AnonymousName);
  ros::NodeHandle nh("~");
  nh.setParam("kPointCloudCellSize",10.);nh.setParam("kPointCloudCellHeight",10.);
  nh.setParam("kPointCloudManagerNeighborCellNum",1);
  for(const auto* axis:{"x","y","z"})nh.setParam(std::string("rolling_occupancy_grid/resolution_")+axis,.2);
  rolling_occupancy_grid_ns::RollingOccupancyGrid grid(nh);
  grid.InitializeOrigin(Eigen::Vector3d(-5,-5,-5));
  pcl::PointCloud<pcl::PointXYZI> far;
  pcl::PointXYZI p;p.x=4.4;p.y=0;p.z=0;p.intensity=-1;far.push_back(p);
  pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
  grid.GetVisualizationCloud(out);assert(out->empty());
  grid.UpdateMeasuredFree(far,Eigen::Vector3d(0,0,0));grid.GetVisualizationCloud(out);
  assert(!out->empty());
  for(const auto& cell:out->points) {
    assert(cell.intensity==1.);assert(cell.x<4.3); // no occupied endpoint/shell
    assert(std::abs(cell.y)<.21 && std::abs(cell.z)<.21); // no invented side rays
  }
  pcl::PointCloud<pcl::PointXYZI>::Ptr wall(new pcl::PointCloud<pcl::PointXYZI>);
  p.x=2.;p.intensity=0.;wall->push_back(p);grid.UpdateOccupancy<pcl::PointXYZI>(wall);
  grid.UpdateMeasuredFree(far,Eigen::Vector3d(0,0,0));grid.GetVisualizationCloud(out);
  int obstacles=0;
  for(const auto& cell:out->points)if(cell.intensity==0.) {obstacles++;assert(std::abs(cell.x-2.)<.21);}
  assert(obstacles==1); // a free prefix never overwrites a known hit
  ros::param::del(nh.getNamespace());
  std::cout<<"TARE native grid: free-only prefix, unknown sides, clipped range and hit priority passed\n";
}
