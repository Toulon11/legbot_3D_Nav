#pragma once
#include <plan_env/grid_map.h>
#include <plan_manage/task_position_tolerance.h>
#include <scan_planner/msg/goal_request.hpp>
#include <scan_planner/msg/execution_state.hpp>
#include <scan_planner/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <functional>
#include <optional>

namespace scan_planner {
// Public task API belongs to SCAN. The adapter has only executor/* task I/O.
// This class never creates Twist commands: local safety/admission and transport
// live here, one persistent generator and exclusive physical owner live below.
class ExecutionGateway {
 public:
  explicit ExecutionGateway(GridMap::Ptr map);
  bool actionActive() const {return action_.has_value();}
 private:
  GridMap::Ptr map_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::vector<rclcpp::PublisherBase::SharedPtr> publishers_;
  rclcpp::Publisher<msg::GoalRequest>::SharedPtr goals_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr turn_,reverse_,cancel_,failure_;
  std::optional<msg::ExecutionState> state_;
  struct Action {std::uint64_t id;bool turn;Eigen::Vector3d start,target;double yaw,angle,began,tolerance;GridMap::EscapeCertificate certificate;};
  std::optional<Action> action_;
  std::uint64_t last_action_=0;
  rclcpp::TimerBase::SharedPtr timer_;
  double timeout_=1.,action_timeout_=15.;
  double task_tolerance_=std::numeric_limits<double>::quiet_NaN();
  template<class M> void relay(const std::string &source,const std::string &destination,int depth=10) {
    auto p=legbot::node()->create_publisher<M>(destination,depth);publishers_.push_back(p);
    subscriptions_.push_back(legbot::node()->create_subscription<M>(source,depth,[p](typename M::ConstSharedPtr m){p->publish(*m);}));
  }
  bool fresh() const;
  void action(const std_msgs::msg::String&,bool);
  void monitor();
  void reject(std::uint64_t,const char*);
};
}
