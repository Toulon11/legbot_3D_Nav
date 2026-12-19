#include <jsoncpp/json/json.h>
#include <sstream>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <array>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using Odometry = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;

int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

tf2::Transform pose_transform(const geometry_msgs::msg::Pose &pose)
{
  const auto &p = pose.position;
  const auto &q = pose.orientation;
  return tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w),
                        tf2::Vector3(p.x, p.y, p.z));
}

void write_pose(const tf2::Transform &transform, geometry_msgs::msg::Pose &pose)
{
  const auto &p = transform.getOrigin();
  const auto &q = transform.getRotation();
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
}

void rotate_pose_covariance(const tf2::Transform &transform,
                            std::array<double, 36> &covariance)
{
  tf2::Matrix3x3 rotation(transform.getRotation());
  double jacobian[6][6]{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      jacobian[i][j] = rotation[i][j];
      jacobian[i + 3][j + 3] = rotation[i][j];
    }
  }
  std::array<double, 36> rotated{};
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      for (int k = 0; k < 6; ++k) {
        for (int l = 0; l < 6; ++l) {
          rotated[i * 6 + j] += jacobian[i][k] * covariance[k * 6 + l] * jacobian[j][l];
        }
      }
    }
  }
  covariance = rotated;
}

}  // namespace

class GlobalNavigationAdapter : public rclcpp::Node
{
public:
  GlobalNavigationAdapter() : Node("global_navigation_adapter")
  {
    source_ = declare_parameter<std::string>("source", "fastlio");
    alignment_mode_ = declare_parameter<std::string>("alignment_mode", "gazebo_truth");
    wait_for_stand_ = declare_parameter<bool>("alignment_wait_for_stand", false);
    use_imu_gravity_=declare_parameter<bool>("alignment_use_imu_gravity",false);
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    local_frame_ = declare_parameter<std::string>("local_frame", "odom");
    const std::string prefix = source_ == "fastlivo" ? "/fast_livo" : "/fast_lio";
    const bool gazebo = source_ == "gazebo";
    if (!gazebo && source_ != "fastlio" && source_ != "fastlivo") {
      throw std::invalid_argument("source must be gazebo, fastlio, or fastlivo");
    }
    if (!gazebo && alignment_mode_ != "gazebo_truth" && alignment_mode_ != "spawn_pose") {
      throw std::invalid_argument("alignment_mode must be gazebo_truth or spawn_pose");
    }
    if (global_frame_.empty() || local_frame_.empty() || global_frame_ == local_frame_) {
      throw std::invalid_argument("global_frame and local_frame must be distinct nonempty frames");
    }
    const auto base_topic = declare_parameter<std::string>(
        "base_odom_topic", gazebo ? "/Odometry_gazebo" : prefix + "/odometry_base");
    const auto lidar_topic = declare_parameter<std::string>(
        "lidar_odom_topic", gazebo ? "/go2/lidar_pose" : prefix + "/odometry_lidar");
    const auto cloud_topic = declare_parameter<std::string>(
        "cloud_topic", gazebo ? "/livox/points_world" : prefix + "/cloud_registered");
    observation_min_=declare_parameter<double>("observation_min_range",0.);
    observation_max_=declare_parameter<double>("observation_max_range",0.);
    if(!std::isfinite(observation_min_) || !std::isfinite(observation_max_) || observation_min_<0 ||
       observation_max_<0 || (observation_max_>0 && observation_max_<=observation_min_))
      throw std::invalid_argument("invalid registered observation range");
    const auto truth_topic = declare_parameter<std::string>(
        "truth_odom_topic", "/Odometry_gazebo");
    match_tolerance_ns_ = static_cast<int64_t>(
        declare_parameter<double>("alignment_tolerance", 0.10) * 1e9);
    settle_ns_ = static_cast<int64_t>(
        declare_parameter<double>("alignment_settle_time", 1.0) * 1e9);
    const double spawn_x = declare_parameter<double>("spawn_x", -27.0);
    const double spawn_y = declare_parameter<double>("spawn_y", 6.0);
    const double spawn_z = declare_parameter<double>("spawn_z", 0.5);
    const double spawn_yaw = declare_parameter<double>("spawn_yaw", 0.0);
    if (match_tolerance_ns_ <= 0 || settle_ns_ < 0 ||
        !std::isfinite(spawn_x) || !std::isfinite(spawn_y) ||
        !std::isfinite(spawn_z) || !std::isfinite(spawn_yaw)) {
      throw std::invalid_argument("invalid alignment or spawn parameter");
    }
    tf2::Quaternion spawn_rotation;
    spawn_rotation.setRPY(0.0, 0.0, spawn_yaw);
    spawn_pose_.setOrigin(tf2::Vector3(spawn_x, spawn_y, spawn_z));
    spawn_pose_.setRotation(spawn_rotation);

    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    base_pub_ = create_publisher<Odometry>("/slam/global_odometry_base", output_qos);
    if(wait_for_stand_)startup_pub_=create_publisher<Odometry>("/slam/startup_odometry_base",output_qos);
    lidar_pub_ = create_publisher<Odometry>("/slam/odometry_lidar", output_qos);
    cloud_pub_ = create_publisher<Cloud>("/slam/global_cloud_registered", output_qos);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        "/slam/alignment_status", rclcpp::QoS(1).reliable().transient_local());
    if (wait_for_stand_) {
      stand_sub_ = create_subscription<std_msgs::msg::String>("/go2/execution_state",
          rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
            try {
              Json::Value value;Json::CharReaderBuilder reader;std::string errors;
              std::istringstream input(msg->data);
              if(!Json::parseFromStream(reader,input,&value,&errors))return;
              if(value.get("state", "").asString()=="waiting_for_navigation_inputs" &&
                 value.get("startup_gate", "").asString()=="ready") {
                stand_ready_=true;try_align();
              }
            } catch(const Json::Exception &) {}
          });
    }
    if (!gazebo) {
      static_tf_pub_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    } else {
      aligned_ = true;
      global_from_local_.setIdentity();
    }

    const auto input_qos = rclcpp::SensorDataQoS();
    const auto imu_topic=declare_parameter<std::string>("alignment_imu_topic","/livox/imu");
    const auto sensor_odom_topic=declare_parameter<std::string>("alignment_sensor_odom_topic",prefix+"/odometry_sensor");
    if(use_imu_gravity_) {
      imu_sub_=create_subscription<sensor_msgs::msg::Imu>(imu_topic,input_qos,
          [this](sensor_msgs::msg::Imu::ConstSharedPtr msg){
            imus_.push_back(*msg);if(imus_.size()>1000)imus_.pop_front();
          });
      sensor_odom_sub_=create_subscription<Odometry>(sensor_odom_topic,input_qos,
          [this](Odometry::ConstSharedPtr msg){
            sensor_odoms_.push_back(*msg);if(sensor_odoms_.size()>100)sensor_odoms_.pop_front();
          });
    }
    base_sub_ = create_subscription<Odometry>(base_topic, input_qos,
        [this](Odometry::ConstSharedPtr msg) { on_base(*msg); });
    lidar_sub_ = create_subscription<Odometry>(lidar_topic, input_qos,
        [this](Odometry::ConstSharedPtr msg) {
          if(observation_max_>0 && msg->header.frame_id==local_frame_) {
            cloud_origins_.push_back(*msg);if(cloud_origins_.size()>64)cloud_origins_.pop_front();
          }
          publish_odom(*msg, lidar_pub_);drain_clouds();
        });
    cloud_sub_ = create_subscription<Cloud>(cloud_topic, input_qos,
        [this](Cloud::ConstSharedPtr msg) { on_cloud(*msg); });
    if (!gazebo && alignment_mode_ == "gazebo_truth") {
      truth_sub_ = create_subscription<Odometry>(truth_topic, input_qos,
          [this](Odometry::ConstSharedPtr msg) { on_truth(*msg); });
    }
    set_status(gazebo ? "aligned: Gazebo world" : "waiting for estimated base odometry");
    RCLCPP_INFO(get_logger(), "source=%s, alignment=%s, base=%s, lidar=%s, cloud=%s",
                source_.c_str(), alignment_mode_.c_str(), base_topic.c_str(),
                lidar_topic.c_str(), cloud_topic.c_str());
  }

private:
  std::optional<tf2::Transform> spawn_anchor(const Odometry &base) {
    auto anchor=spawn_pose_;
    if(!use_imu_gravity_)return anchor;
    const auto stamp=stamp_ns(base.header.stamp);
    tf2::Vector3 sum(0,0,0);double squares=0.;int count=0;int64_t first=stamp,last=0;
    for(const auto &imu:imus_) {
      const auto at=stamp_ns(imu.header.stamp);
      if(at>stamp || stamp-at>400000000LL)continue;
      const auto &a=imu.linear_acceleration;const auto &w=imu.angular_velocity;
      const tf2::Vector3 acceleration(a.x,a.y,a.z),gyro(w.x,w.y,w.z);
      if(!std::isfinite(acceleration.length2()) || !std::isfinite(gyro.length2()) ||
         acceleration.length()<8. || acceleration.length()>11.5 || gyro.length()>.1)continue;
      const Odometry *nearest=nullptr;int64_t delta=30000001;
      for(const auto &pose:sensor_odoms_) {
        const auto dt=std::llabs(stamp_ns(pose.header.stamp)-at);
        if(dt<delta){delta=dt;nearest=&pose;}
      }
      if(!nearest || delta>30000000)continue;
      auto rotation=pose_transform(nearest->pose.pose).getRotation();
      if(!std::isfinite(rotation.length2()) || rotation.length2()<.9 || rotation.length2()>1.1)continue;
      rotation.normalize();const auto up=tf2::quatRotate(rotation,acceleration);
      sum+=up;squares+=up.length2();++count;first=std::min(first,at);last=std::max(last,at);
    }
    if(count<20 || last-first<250000000LL || stamp-last>100000000LL)return std::nullopt;
    const auto mean=sum/static_cast<double>(count);
    if(squares/count-mean.length2()>.04 || mean.length()<8.)return std::nullopt;
    auto level=tf2::shortestArcQuat(mean.normalized(),tf2::Vector3(0,0,1));
    const auto body=pose_transform(base.pose.pose).getRotation();
    double roll,pitch,yaw,spawn_roll,spawn_pitch,spawn_yaw;
    tf2::Matrix3x3(level*body).getRPY(roll,pitch,yaw);
    tf2::Matrix3x3(spawn_pose_.getRotation()).getRPY(spawn_roll,spawn_pitch,spawn_yaw);
    tf2::Quaternion heading;heading.setRPY(0,0,spawn_yaw-yaw);
    // Only gravity and the configured heading set the world axes. Preserve
    // the measured base roll/pitch instead of assuming that standing is level.
    anchor.setRotation((heading*level*body).normalized());return anchor;
  }

  void set_status(const std::string &status)
  {
    if (status == status_) return;
    status_ = status;
    std_msgs::msg::String message;
    message.data = status;
    status_pub_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", status.c_str());
  }

  void on_truth(const Odometry &truth)
  {
    if (truth.header.frame_id != local_frame_) return;
    truths_.push_back(truth);
    if (truths_.size() > 200) truths_.pop_front();
    try_align();
  }

  void on_base(const Odometry &base)
  {
    if (base.header.frame_id != local_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Expected base frame %s, got %s", local_frame_.c_str(), base.header.frame_id.c_str());
      return;
    }
    if (!aligned_) {
      pending_base_ = base;
      if (first_estimate_ns_ == 0) first_estimate_ns_ = stamp_ns(base.header.stamp);
      try_align();
      if(wait_for_stand_ && !aligned_ &&
          stamp_ns(base.header.stamp)-first_estimate_ns_>=settle_ns_) {
        // LIO's initial world need not be gravity-aligned. This provisional
        // estimate feeds ONLY the stand-up coordinator, never a map or planner.
        // Freeze its rotation once; do not cancel measured posture changes.
        if(!startup_aligned_) {
          const auto anchor=spawn_anchor(base);if(!anchor)return;
          startup_from_local_=*anchor*pose_transform(base.pose.pose).inverse();
          startup_aligned_=true;
        }
        Odometry output=base;output.header.frame_id=global_frame_;
        write_pose(startup_from_local_*pose_transform(base.pose.pose),output.pose.pose);
        startup_pub_->publish(output);
      }
    } else {
      publish_odom(base, base_pub_);
      if(startup_pub_)publish_odom(base,startup_pub_);
    }
  }

  void try_align()
  {
    if (aligned_ || !pending_base_) return;
    if(wait_for_stand_ && !stand_ready_) {
      set_status("waiting for measured initial fixed stand; no truth alignment");return;
    }
    const int64_t estimate_ns = stamp_ns(pending_base_->header.stamp);
    if (estimate_ns - first_estimate_ns_ < settle_ns_) return;
    tf2::Transform global_from_base;
    if (alignment_mode_ == "spawn_pose") {
      const auto anchor=spawn_anchor(*pending_base_);
      if(!anchor){set_status("waiting for stationary timestamp-matched IMU gravity");return;}
      global_from_base = *anchor;
      set_status("aligning from configured spawn pose (approximate)");
    } else {
      const Odometry *nearest = nullptr;
      int64_t smallest_delta = std::numeric_limits<int64_t>::max();
      for (const auto &truth : truths_) {
        const int64_t delta = std::llabs(stamp_ns(truth.header.stamp) - estimate_ns);
        if (delta < smallest_delta) {
          smallest_delta = delta;
          nearest = &truth;
        }
      }
      if (!nearest || smallest_delta > match_tolerance_ns_) {
        set_status("waiting for timestamp-matched Gazebo ground truth");
        return;
      }
      global_from_base = pose_transform(nearest->pose.pose);
    }
    const auto local_from_base = pose_transform(pending_base_->pose.pose);
    if (local_from_base.getRotation().length2() < 0.25 ||
        global_from_base.getRotation().length2() < 0.25) return;
    global_from_local_ = global_from_base * local_from_base.inverse();
    auto normalized_rotation = global_from_local_.getRotation();
    normalized_rotation.normalize();
    global_from_local_.setRotation(normalized_rotation);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = pending_base_->header.stamp;
    tf.header.frame_id = global_frame_;
    tf.child_frame_id = local_frame_;
    const auto &translation = global_from_local_.getOrigin();
    const auto &rotation = global_from_local_.getRotation();
    tf.transform.translation.x = translation.x();
    tf.transform.translation.y = translation.y();
    tf.transform.translation.z = translation.z();
    tf.transform.rotation.x = rotation.x();
    tf.transform.rotation.y = rotation.y();
    tf.transform.rotation.z = rotation.z();
    tf.transform.rotation.w = rotation.w();
    static_tf_pub_->sendTransform(tf);
    aligned_ = true;
    set_status("aligned: " + global_frame_ + " -> " + local_frame_ +
               " using " + alignment_mode_);
    publish_odom(*pending_base_, base_pub_);
    if(startup_pub_)publish_odom(*pending_base_,startup_pub_);
    pending_base_.reset();
  }

  void publish_odom(const Odometry &input,
      const rclcpp::Publisher<Odometry>::SharedPtr &publisher)
  {
    if (!aligned_ || input.header.frame_id != local_frame_) return;
    Odometry output = input;
    output.header.frame_id = global_frame_;
    write_pose(global_from_local_ * pose_transform(input.pose.pose), output.pose.pose);
    rotate_pose_covariance(global_from_local_, output.pose.covariance);
    // nav_msgs/Odometry twist and its covariance remain in child_frame_id.
    publisher->publish(output);
  }

  void on_cloud(const Cloud &input)
  {
    if (!aligned_ || input.header.frame_id != local_frame_) return;
    if(observation_max_<=0){publish_cloud(input);return;}
    pending_clouds_.push_back(input);
    if(pending_clouds_.size()>8)pending_clouds_.pop_front();
    drain_clouds();
  }

  void drain_clouds()
  {
    while(!pending_clouds_.empty()) {
      const auto &input=pending_clouds_.front();
      const auto origin=std::find_if(cloud_origins_.begin(),cloud_origins_.end(),[&](const auto &p){
        return stamp_ns(p.header.stamp)==stamp_ns(input.header.stamp);});
      if(origin==cloud_origins_.end())return; // Never borrow a latest pose or truth.
      try {
        publish_cloud(clip_cloud(input,origin->pose.pose.position));
      } catch(const std::runtime_error &e) {
        RCLCPP_WARN(get_logger(),"Invalid registered observation cloud: %s",e.what());
      }
      pending_clouds_.pop_front();
    }
  }

  Cloud clip_cloud(const Cloud &input,const geometry_msgs::msg::Point &origin) const
  {
    if(!std::isfinite(origin.x)||!std::isfinite(origin.y)||!std::isfinite(origin.z))
      throw std::runtime_error("nonfinite sensor origin");
    const std::array<const char*,3> names{"x","y","z"};std::array<std::size_t,3> offsets{};
    for(std::size_t i=0;i<3;++i) {
      const auto f=std::find_if(input.fields.begin(),input.fields.end(),[&](const auto &v){return v.name==names[i];});
      if(f==input.fields.end()||f->datatype!=sensor_msgs::msg::PointField::FLOAT32||f->count!=1||
         std::uint64_t(f->offset)+sizeof(float)>input.point_step)throw std::runtime_error("invalid XYZ fields");
      offsets[i]=f->offset;
    }
    const auto row_bytes=std::uint64_t(input.width)*input.point_step;
    const auto required=input.height?std::uint64_t(input.height-1)*input.row_step+row_bytes:0;
    const std::uint16_t endian=1;
    if(input.row_step<row_bytes||input.data.size()<required||
       input.is_bigendian==(*reinterpret_cast<const std::uint8_t*>(&endian)==1))
      throw std::runtime_error("invalid registered cloud layout");
    Cloud output=input;std::size_t kept=0;
    for(std::size_t row=0;row<input.height;++row)for(std::size_t col=0;col<input.width;++col) {
      const auto at=row*input.row_step+col*input.point_step;std::array<float,3> p{};
      for(std::size_t i=0;i<3;++i)std::memcpy(&p[i],input.data.data()+at+offsets[i],sizeof(float));
      const double d2=std::pow(p[0]-origin.x,2)+std::pow(p[1]-origin.y,2)+std::pow(p[2]-origin.z,2);
      if(!std::isfinite(d2)||d2<observation_min_*observation_min_||d2>observation_max_*observation_max_)continue;
      std::memcpy(output.data.data()+kept*input.point_step,input.data.data()+at,input.point_step);++kept;
    }
    output.height=1;output.width=kept;output.row_step=kept*input.point_step;
    output.data.resize(output.row_step);output.is_dense=true;return output;
  }

  void publish_cloud(const Cloud &input)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = input.header.stamp;
    transform.header.frame_id = global_frame_;
    transform.child_frame_id = local_frame_;
    const auto &translation = global_from_local_.getOrigin();
    const auto &rotation = global_from_local_.getRotation();
    transform.transform.translation.x = translation.x();
    transform.transform.translation.y = translation.y();
    transform.transform.translation.z = translation.z();
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    Cloud output;
    // Near-range filtering may remove every point; tf2's XYZ iterators require
    // nonempty storage even when no loop iterations would be performed.
    if (input.width && input.height && !input.data.empty()) {
      tf2::doTransform(input, output, transform);
    } else {
      output = input;
    }
    output.header.stamp = input.header.stamp;
    output.header.frame_id = global_frame_;
    cloud_pub_->publish(output);
  }

  std::string source_, alignment_mode_, global_frame_, local_frame_, status_;
  double observation_min_=0,observation_max_=0;
  std::deque<Odometry> cloud_origins_;
  std::deque<Cloud> pending_clouds_;
  int64_t first_estimate_ns_ = 0, match_tolerance_ns_ = 0, settle_ns_ = 0;
  bool aligned_ = false;
  bool wait_for_stand_=false,stand_ready_=false,startup_aligned_=false;
  bool use_imu_gravity_=false;
  std::deque<sensor_msgs::msg::Imu> imus_;
  std::deque<Odometry> sensor_odoms_;
  tf2::Transform startup_from_local_{tf2::Transform::getIdentity()};
  tf2::Transform global_from_local_{tf2::Transform::getIdentity()};
  tf2::Transform spawn_pose_{tf2::Transform::getIdentity()};
  std::optional<Odometry> pending_base_;
  std::deque<Odometry> truths_;
  rclcpp::Publisher<Odometry>::SharedPtr base_pub_, lidar_pub_,startup_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stand_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr base_sub_, lidar_sub_, truth_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr sensor_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalNavigationAdapter>());
  rclcpp::shutdown();
  return 0;
}
