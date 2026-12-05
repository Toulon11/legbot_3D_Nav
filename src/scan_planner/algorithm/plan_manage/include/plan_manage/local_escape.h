#pragma once
#include <plan_env/grid_map.h>
#include <plan_manage/task_position_tolerance.h>
#include <scan_planner/srv/choose_local_escape.hpp>
#include <std_msgs/msg/string.hpp>
#include <functional>
#include <optional>

namespace scan_planner {
// SCAN alone chooses the obstacle-safe local action. Terrain evidence is
// read-only input from the caller, never a PCT search or fake free space.
class LocalEscapeOwner {
 public:
  struct State {Eigen::Vector3d position; double yaw,age; bool busy;bool stopped=true,other_action=false;};
  LocalEscapeOwner(GridMap::Ptr map,std::function<State()> state);
 private:
  struct Proposal {
    Eigen::Vector3d origin,target;
    double yaw,created,tolerance;
    std::uint64_t stamp=0;
    GridMap::EscapeCertificate certificate;
  };
  GridMap::Ptr map_;
  std::function<State()> state_;
  std::optional<Proposal> proposal_;
  double timeout_,lease_,max_action_time_;
  double task_tolerance_=std::numeric_limits<double>::quiet_NaN();
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tolerance_sub_;
  std::vector<double> distances_;
  int directions_=8;
  bool prefer_automatic_progress_=true;
  std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>> failed_exits_;
  rclcpp::Service<srv::ChooseLocalEscape>::SharedPtr service_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_,result_,failure_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cancel_,admitted_,failed_;
  rclcpp::TimerBase::SharedPtr timer_;
  double now() const {return legbot::Time::now().toSec();}
  void choose(const srv::ChooseLocalEscape::Request&,srv::ChooseLocalEscape::Response&);
  void bind(const std_msgs::msg::String&);
  void finish(const std_msgs::msg::String&);
  void monitor();
};
}
