#include <plan_env/grid_map.h>
#include <cassert>
#include <cstdlib>

int main(int argc,char **argv) {
  // An isolated ROS domain; never connects to the user's running robot.
  setenv("ROS_DOMAIN_ID","191",1);
  setenv("ROS_LOG_DIR","/tmp/scan_ros2_map_test",1);
  legbot::init(argc,argv,"scan_planner_node");
  {
    GridMap map;legbot::NodeHandle nh("~");map.initMap(nh);
    const double resolution=nh.param("grid_map/resolution",.1);
    const Eigen::Vector3d occupied(.5*resolution,.5*resolution,1.+.5*resolution);
    const Eigen::Vector3d free(2.,2.,1.+.5*resolution);
    assert(map.getInflateOccupancy(free,0.)==0);
    map.setOccupied(occupied);
    assert(map.getOccupancy(occupied)==1);
    assert(map.getInflateOccupancy(occupied,0.)==1);
    assert(map.getInflateOccupancy(free,0.)==0);
    map.setOccupancy(occupied,0.);
    assert(map.getOccupancy(occupied)==0);
    assert(map.getInflateOccupancy(occupied,0.)==0);
    assert(map.getInflateOccupancy({100.,0.,1.},0.)==-1);
  }
  legbot::shutdown();
}
