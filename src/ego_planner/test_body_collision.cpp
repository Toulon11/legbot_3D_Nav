#include <plan_env/grid_map.h>
#include <bspline_opt/uniform_bspline.h>
#include <bspline_opt/bspline_optimizer.h>
#include <cassert>
#include <chrono>
#include <thread>

int main(int argc, char** argv) {
  legbot::init(argc, argv, "ego_body_collision_fixture");
  auto node = legbot::node();
  const std::vector<std::pair<std::string,double>> parameters = {
    {"grid_map.resolution",.1}, {"grid_map.map_size_x",8.}, {"grid_map.map_size_y",8.},
    {"grid_map.map_size_z",4.}, {"grid_map.local_update_range_x",3.5},
    {"grid_map.local_update_range_y",3.5}, {"grid_map.local_update_range_z",3.5},
    {"grid_map.obstacles_inflation",.1}, {"grid_map.ground_height",-.1},
    {"grid_map.robot_clearance_x",.25}, {"grid_map.robot_clearance_y",.25},
    {"grid_map.robot_clearance_z",.15}, {"robot_radius",.35}, {"waypoint_safety_margin",.05},
    {"grid_map.preferred_clearance",.15}, {"optimization.lambda_smooth",1.},
    {"optimization.lambda_collision",1.}, {"optimization.lambda_feasibility",.1},
    {"optimization.lambda_fitness",5.}, {"optimization.dist0",.15},
    {"optimization.max_vel",1.}, {"optimization.max_acc",.5}};
  for (const auto& p : parameters) node->declare_parameter(p.first,p.second);
  node->declare_parameter("grid_map.skip_pixel",1);
  node->declare_parameter("grid_map.frame_id",std::string("map"));
  node->declare_parameter("grid_map.body_aware_collision",true);
  legbot::NodeHandle nh("~");
  auto map = std::make_shared<GridMap>(); map->initMap(nh);
  auto odom = node->create_publisher<nav_msgs::msg::Odometry>("/grid_map/odom",rclcpp::SensorDataQoS());
  auto cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("/grid_map/cloud",rclcpp::SensorDataQoS());
  nav_msgs::msg::Odometry state; state.header.frame_id="map";
  state.pose.pose.position.x=1.5; state.pose.pose.position.z=.32;state.pose.pose.orientation.w=1.;
  auto spin = [&]() { for(int i=0;i<6;++i) {rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(5));} };
  for(int i=0;i<10;++i){state.header.stamp=node->now();odom->publish(state);spin();}
  auto observe = [&](const std::vector<Eigen::Vector3d>& points) {
    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    for(const auto& p:points)pcl_cloud.push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
    sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(pcl_cloud,msg);
    msg.header.frame_id="map";msg.header.stamp=node->now();cloud->publish(msg);spin();
  };
  observe({{0.,0.,.35}});
  // Physical radius stays clear; only the existing extra margin overlaps.
  // Exact swept-volume admission allows exit, never further penetration.
  assert(map->getInflateOccupancy({.475,.05,.35})==1);
  assert(map->marginExitCorridor({.475,.05,.35},{.825,.05,.35}));
  assert(!map->marginExitCorridor({.425,.05,.35},{.825,.05,.35}));
  assert(!map->marginExitCorridor({.475,.05,.35},{.225,.05,.35}));
  assert(map->marginExitCorridor({.475,.05,.35},{.475,.35,.35}));
  observe({{0.,0.,.35},{1.2,0.,.35}});
  // A new obstacle may not consume the margin, even when physical radius
  // alone could clear it. Initial-overlap permission is source-specific.
  assert(!map->marginExitCorridor({.475,.05,.35},{.825,.05,.35}));
  observe({{0.,0.,.35}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(.3,0.,.35))==1);
  assert(map->getInflateOccupancy(Eigen::Vector3d(.55,0.,.35))==0);
  assert(map->getInflateOccupancy(Eigen::Vector3d(3.8,0.,.35))==1);
  Eigen::Vector3d direction;
  const double extra = map->bodyClearanceXY({.55,.05,.35},.15,direction);
  assert(std::abs(extra-.05)<1e-6 && direction.x()>.99);
  // Changing map native visual inflation must not add the radius twice.
  observe({{-.6,0.,.35},{.6,0.,.35}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(0.,0.,.35))==0);
  assert(map->bodyClearanceXY({0.,0.,.35},.15,direction)>0.);
  observe({{-.35,0.,.35},{.35,0.,.35}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(0.,0.,.35))==1);
  observe({{0.,0.,0.},{.2,0.,.16}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(0.,0.,.32))==0);
  assert(map->getInflateOccupancy(Eigen::Vector3d(.25,0.,.48))==0);
  // A real wall outside the self-return mask must remain blocking, even
  // when its expanded envelope includes the measured robot origin.
  observe({{1.2,0.,.35}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(1.5,0.,.32))==1);
  observe({{2.9,0.,.35}});
  assert(map->getInflateOccupancy(Eigen::Vector3d(1.5,0.,.32))==0);

  Eigen::MatrixXd q(3,10);
  for(int i=0;i<q.cols();++i)q.col(i)=Eigen::Vector3d(-1.+.2*i,0.,.35);
  ego_planner::UniformBspline curve(q,3,.2);
  double first=-1.;
  // Collision only in the final quarter: the old rebound check missed it.
  assert(!ego_planner::splineClear(curve,.1,[](const Eigen::Vector3d& p){return p.x()>.4;},&first));
  assert(first>curve.getTimeSum()*.75);
  // Same start/end (zero chord length) must still inspect the loop interior.
  q.col(8)=q.col(1);q.col(9)=q.col(0);q.col(7)=q.col(2);
  ego_planner::UniformBspline loop(q,3,.2);
  assert(!ego_planner::splineClear(loop,.1,[](const Eigen::Vector3d& p){return p.x()>-.1;}));
  // Soft clearance must push an already hard-safe, near-wall straight curve
  // away from a wall; no rebound collision segment exists in this case.
  std::vector<Eigen::Vector3d> wall;
  for(double y=-2.;y<2.;y+=.05)wall.push_back({0.,y,.35});
  observe(wall);
  ego_planner::BsplineOptimizer optimizer;optimizer.setParam(nh);optimizer.setEnvironment(map);
  optimizer.a_star_.reset(new AStar);
  optimizer.a_star_->initGridMap(map,Eigen::Vector3i(40,40,40));
  for(int i=0;i<q.cols();++i)q.col(i)=Eigen::Vector3d(.55,-.8+.16*i,.35);
  const auto original=q;
  optimizer.initControlPoints(q,true);
  assert(optimizer.BsplineOptimizeTrajRebound(q,.3));
  assert(q(0,4)>original(0,4)+.01);
  ego_planner::UniformBspline improved(q,3,.3);
  assert(ego_planner::splineClear(improved,.1,[&](const Eigen::Vector3d& p){return map->getInflateOccupancy(p)!=0;}));
  // A hard-safe corridor too narrow to satisfy BOTH soft preferences must
  // still produce a valid spline, rather than become a new no-go threshold.
  wall.clear();
  for(double y=-2.;y<2.;y+=.05)for(double x:{-.55,.55})wall.push_back({x,y,.35});
  observe(wall);
  for(int i=0;i<q.cols();++i)q.col(i)=Eigen::Vector3d(0.,-.8+.16*i,.35);
  optimizer.initControlPoints(q,true);
  assert(optimizer.BsplineOptimizeTrajRebound(q,.3));
  ego_planner::UniformBspline corridor(q,3,.3);
  assert(ego_planner::splineClear(corridor,.1,[&](const Eigen::Vector3d& p){return map->getInflateOccupancy(p)!=0;}));
  const auto began=std::chrono::steady_clock::now();
  for(int i=0;i<10000;++i)map->getInflateOccupancy(Eigen::Vector3d(.55,-.8+.0001*i,.35));
  std::cout << "PASS body geometry, narrow corridor, stairs, self-mask, whole curve, soft optimization; 10000 queries ms="
    << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count()<<std::endl;
  rclcpp::shutdown();
}
