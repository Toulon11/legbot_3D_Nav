#include <plan_env/grid_map.h>
#include <cassert>
#include <chrono>
#include <thread>

int main(int argc,char** argv) {
  legbot::init(argc,argv,"ego_cloud_history_fixture");auto node=legbot::node();
  const std::vector<std::pair<std::string,double>> values={
    {"grid_map.resolution",.1},{"grid_map.map_size_x",8.},{"grid_map.map_size_y",8.},
    {"grid_map.map_size_z",5.},{"grid_map.local_update_range_x",2.5},
    {"grid_map.local_update_range_y",2.5},{"grid_map.local_update_range_z",2.5},
    {"grid_map.obstacles_inflation",.1},{"grid_map.ground_height",-.1},
    {"grid_map.robot_clearance_x",.25},{"grid_map.robot_clearance_y",.25},
    {"grid_map.robot_clearance_z",.15},{"robot_radius",.35},{"waypoint_safety_margin",.05},
    {"grid_map.preferred_clearance",.15},{"grid_map.min_ray_length",.2},
    {"grid_map.max_ray_length",4.5},{"lidar_min_range",.7}};
  for(const auto& v:values)node->declare_parameter(v.first,v.second);
  node->declare_parameter("grid_map.skip_pixel",1);
  node->declare_parameter("grid_map.frame_id",std::string("map"));
  node->declare_parameter("grid_map.sensor_origin_topic",std::string("/test/lidar_origin"));
  node->declare_parameter("grid_map.body_aware_collision",true);
  node->declare_parameter("grid_map.retain_observed_obstacles",true);
  legbot::NodeHandle nh("~");GridMap map;map.initMap(nh);
  auto odom=node->create_publisher<nav_msgs::msg::Odometry>("/grid_map/odom",rclcpp::SensorDataQoS());
  auto origin_pub=node->create_publisher<nav_msgs::msg::Odometry>("/test/lidar_origin",rclcpp::SensorDataQoS());
  auto cloud=node->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/cloud",rclcpp::SensorDataQoS());
  auto spin=[&](){for(int i=0;i<6;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(5));}};
  nav_msgs::msg::Odometry pose;pose.header.frame_id="map";pose.pose.pose.orientation.w=1.;
  pose.pose.pose.position.x=1.5;pose.pose.pose.position.y=.05;pose.pose.pose.position.z=.35;
  for(int i=0;i<10;++i){pose.header.stamp=node->now();odom->publish(pose);spin();}
  builtin_interfaces::msg::Time previous;
  auto observe=[&](std::vector<Eigen::Vector3d> points,bool origin=true,bool stale=false) {
    pose.header.stamp=node->now();odom->publish(pose);
    if(origin){origin_pub->publish(pose);spin();}
    pcl::PointCloud<pcl::PointXYZ> raw;
    for(const auto& p:points)raw.push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
    sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(raw,msg);
    msg.header.frame_id="map";msg.header.stamp=stale?previous:pose.header.stamp;
    if(!stale)previous=msg.header.stamp;
    cloud->publish(msg);spin();
  };
  const Eigen::Vector3d wall(.05,.05,.35),probe(.3,.05,.35),far(-1.,.05,.35),elsewhere(2.,2.,.35);
  observe({wall});assert(map.getInflateOccupancy(probe)==1);
  // Missing returns and many unrelated rays are not free evidence.
  for(int i=0;i<6;++i)observe({elsewhere});
  assert(map.getInflateOccupancy(probe)==1);
  // Invalid endpoints, no exact stamped origin, and stale frames never clear.
  observe({{NAN,0.,0.},elsewhere});
  for(int i=0;i<6;++i)observe({far},false);
  assert(map.getOccupancy(wall)==1);
  observe({far},true,true);assert(map.getOccupancy(wall)==1);
  // A valid ray in the blind region cannot authorize removal there.
  pose.pose.pose.position.x=.5;
  for(int i=0;i<6;++i)observe({far});
  assert(map.getOccupancy(wall)==1);
  pose.pose.pose.position.x=1.5;
  // Multiple rays in one frame count as one miss, and a current hit wins.
  std::vector<Eigen::Vector3d> duplicates(200,far);
  observe(duplicates);assert(map.getOccupancy(wall)==1);
  duplicates.push_back(wall);
  for(int i=0;i<6;++i)observe(duplicates);
  assert(map.getOccupancy(wall)==1);
  // New direct free evidence clears after the existing probability threshold.
  for(int i=0;i<6;++i)observe({far});
  assert(map.getOccupancy(wall)==0);assert(map.getInflateOccupancy(probe)==0);
  // A closer current hit prevents invalid farther returns clearing behind it.
  map.resetBuffer();const Eigen::Vector3d hidden(-.5,.05,.35);
  observe({hidden});observe({wall});
  for(int i=0;i<6;++i)observe({wall,far});
  assert(map.getOccupancy(hidden)==1);
  // Clearing one source leaves inflation supplied by its retained neighbor.
  map.resetBuffer();const Eigen::Vector3d neighbor(.05,.25,.35);
  observe({wall,neighbor});for(int i=0;i<6;++i)observe({far});
  assert(map.getOccupancy(wall)==0);assert(map.getOccupancy(neighbor)==1);
  assert(map.getInflateOccupancy(probe)==1);
  // A diagonal touching a voxel corner must not clear the adjacent voxel.
  map.resetBuffer();const Eigen::Vector3d tangent(.05,.15,.35);
  observe({tangent});pose.pose.pose.position.x=pose.pose.pose.position.y=1.55;
  for(int i=0;i<6;++i)observe({{-1.05,-1.05,.35}});
  assert(map.getOccupancy(tangent)==1);
  // Actual three-dimensional traversal clears only the crossed height cell.
  map.resetBuffer();const Eigen::Vector3d crossed(.05,.05,1.05);
  pose.pose.pose.position.x=1.5;pose.pose.pose.position.y=.05;
  observe({crossed});pose.pose.pose.position.x=pose.pose.pose.position.y=1.55;
  pose.pose.pose.position.z=2.55;
  for(int i=0;i<6;++i)observe({{-.95,-.95,.05}});
  assert(map.getOccupancy(crossed)==0);
  // Storage is bounded by the active local window, not a timeout.
  observe({neighbor});assert(map.getOccupancy(neighbor)==1);
  pose.pose.pose.position.x=3.;pose.pose.pose.position.y=.05;pose.pose.pose.position.z=.35;
  observe({{3.8,.05,.35}});
  assert(map.getOccupancy(neighbor)==0);
  // Replay the blocked stair's relative heights at several grid phases.
  // Translating physical geometry in Z must not change its collision result.
  for(double shift:{-.045,0.,.045}) {
    map.resetBuffer();
    pose.pose.pose.position.x=1.5;pose.pose.pose.position.y=.05;
    pose.pose.pose.position.z=1.088+shift;
    const Eigen::Vector3d tread(.05,.05,.913+shift);
    const Eigen::Vector3d body(.3,.05,1.088+shift);
    observe({tread});
    assert(map.getOccupancy(tread)==1); // Retain the actual observed tread.
    assert(map.getInflateOccupancy(body)==0);
    const Eigen::Vector3d obstruction(.05,.05,1.02+shift);
    observe({obstruction});assert(map.getInflateOccupancy(body)==1);
    // Seeing only the lower tread later cannot forget the upper obstacle.
    for(int i=0;i<6;++i)observe({tread});
    assert(map.getInflateOccupancy(body)==1);
    pose.pose.pose.position.z=obstruction.z();
    for(int i=0;i<6;++i)observe({{-1.,.05,obstruction.z()}});
    assert(map.getOccupancy(obstruction)==0);
    assert(map.getOccupancy(tread)==1);
    assert(map.getInflateOccupancy(body)==0);
  }
  std::cout<<"PASS: blind/occluded/no-origin/stale retention, direct free rays, hit priority, inflation overlap and local-window cleanup\n";
  rclcpp::shutdown();
}
