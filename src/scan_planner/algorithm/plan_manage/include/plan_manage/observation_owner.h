#pragma once
#include <plan_env/grid_map.h>
#include <plan_manage/task_position_tolerance.h>
#include <scan_planner/msg/observation_request.hpp>
#include <scan_planner/msg/observation_result.hpp>
#include <std_msgs/msg/string.hpp>
#include <functional>
#include <optional>
#include <deque>

namespace scan_planner {
// The only owner of observation motion. No PCT object or map lock is borrowed.
class ObservationOwner {
 public:
  struct State {Eigen::Vector3d position;double yaw,pose_age;bool stopped,fresh;};
  using Request=msg::ObservationRequest;
  using Result=msg::ObservationResult;
  ObservationOwner(GridMap::Ptr,std::function<State()>,std::function<void(const Result&)>);
  bool start(Request,bool automatic=false);
  void cancel(const std::string &reason) {abort(reason);}
  bool active() const {return task_.has_value();}
  bool blocksNavigation() const {return task_ && (task_->automatic || task_->phase!="acquire");}
  bool automatic() const {return task_ && task_->automatic;}
 private:
  struct Task {
    Request request;bool automatic=false;double began=0.,phase_at=0.,sent=0.;
    std::string phase="acquire",failure;std::size_t next=0;unsigned views=0;
    std::uint64_t action=0;bool action_finished=false,action_accepted=false,control_ready=false;
    bool full_turn=false;
    double action_angle=0.,target_yaw=0.,coverage=0.,sensor_at=0.;Eigen::Vector3d origin;
  };
  GridMap::Ptr map_;std::function<State()> state_;std::function<void(const Result&)> done_;
  std::optional<Task> task_;std::deque<Result> history_;
  std::uint64_t last_request_=0,last_action_=0;
  double dwell_,timeout_,sensor_timeout_,stop_timeout_,sweep_;
  double task_tolerance_=std::numeric_limits<double>::quiet_NaN();
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tolerance_sub_;
  rclcpp::Subscription<msg::GoalRequest>::SharedPtr goal_sub_;
  std::deque<msg::GoalRequest> goals_;
  rclcpp::Subscription<Request>::SharedPtr request_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cancel_sub_,action_sub_,ack_sub_,failure_sub_;
  rclcpp::Publisher<Result>::SharedPtr result_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_pub_,turn_pub_,cancel_pub_,status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double now() const {return legbot::Time::now().toSec();}
  void tick();void phase(const std::string&);void control(const char*,std::uint64_t=0);
  void finish(const std::string&,bool);void abort(const std::string&);
  bool turnSafe(const State&,double) const;
};
}
