#include "legbot_exploration/exploration_node_factories.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <deque>
#include <optional>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <utility>
#include <condition_variable>
#include <cstring>
#include <thread>
#ifdef __linux__
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace le=legbot_exploration;
namespace {
sensor_msgs::msg::PointCloud2 cloud_message(std::vector<std::uint8_t> data,
    const std_msgs::msg::Header &header,bool surfaces) {
  using Field=sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 out;out.header=header;out.height=1;
  out.is_bigendian=false;out.is_dense=false;out.point_step=surfaces?64:16;
  out.width=data.size()/out.point_step;out.row_step=out.width*out.point_step;out.data=std::move(data);
  const auto field=[&](const char *name,int offset,int type) {
    Field f;f.name=name;f.offset=offset;f.datatype=type;f.count=1;out.fields.push_back(f);
  };
  field("x",0,Field::FLOAT32);field("y",4,Field::FLOAT32);field("z",8,Field::FLOAT32);field("rgb",12,Field::FLOAT32);
  if(surfaces) {
    field("cost",16,Field::FLOAT32);field("ceiling_z",20,Field::FLOAT32);field("clearance",24,Field::FLOAT32);
    field("source",28,Field::UINT32);field("flags",32,Field::UINT32);field("slice_index",36,Field::UINT32);
    field("passage_cost",40,Field::FLOAT32);field("relief_cost",44,Field::FLOAT32);
    field("terrain_cost",48,Field::FLOAT32);field("inflated_terrain_cost",52,Field::FLOAT32);
    field("node_z",56,Field::FLOAT32);field("C_clear",60,Field::FLOAT32);
  }
  return out;
}
double wall_now() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
}

class OnlineLayerMapNode : public rclcpp::Node {
  struct CapturedPublication {
    std::shared_ptr<const le::PctInspectionSnapshot> snapshot;
    std::string metadata;
    std::uint64_t version=0;
    std::size_t surface_records=0;
    double commit_ms=0,inspection_ms=0,locked_ms=0;
    bool ready=false,full=false,from_writer=false;
    builtin_interfaces::msg::Time stamp;
    double captured_wall=0.,algorithm_ms=0.,algorithm_total_ms=0.,algorithm_max_ms=0.,preprocess_ms=0.;
    std::uint64_t algorithm_updates=0;
  };
  struct Visualization {
    std::shared_ptr<const le::PctInspectionSnapshot> snapshot;
    std_msgs::msg::Header header;
    std::uint64_t version=0;
    le::Point base{};
    double captured_wall=0.;
  };
  struct VisualizationStats {
    std::uint64_t sequence=0,version=0,replaced=0,errors=0;
    double render_ms=0,publish_ms=0,age_ms=0;
  };
  struct CloudInput {
    std::string topic,pose_topic;
    bool frontier_query_reference=false,free_only=false;
    std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> poses;
    std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> pending;
    std::atomic<std::uint64_t> filtered_far{0},dropped_pose{0},matched{0};
    std::atomic<std::size_t> waiting_pose{0};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub;
    std::atomic<std::uint64_t> seen{0},integrated{0};
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
  };
 public:
  explicit OnlineLayerMapNode(std::shared_ptr<le::SharedLayerMap> shared)
      :Node("online_layer_map"),shared_(shared?std::move(shared):std::make_shared<le::SharedLayerMap>()) {
    const auto root=declare_parameter<std::string>("pct_root",ament_index_cpp::get_package_share_directory("pct_planner"));
    const auto records=declare_parameter<int>("pct_max_surface_records",2000000);
    const auto cells=declare_parameter<int>("pct_max_map_cells",20000000);
    const double height=declare_parameter<double>("robot_reference_height",.32);
    reference_height_=height;
    std::ostringstream settings;
    settings<<'{';bool first=true;
    settings<<"\"compute_backend\":"<<std::quoted(declare_parameter<std::string>("pct_compute_backend","auto"));first=false;
    const auto number=[&](const char *key,const char *parameter,double value) {
      if(!first)settings<<',';first=false;
      const auto configured=declare_parameter<double>(parameter,value);
      settings<<'"'<<key<<"\":"<<configured;
      return configured;
    };
    const auto integer=[&](const char *key,const char *parameter,int value) {
      if(!first)settings<<',';first=false;
      settings<<'"'<<key<<"\":"<<declare_parameter<int>(parameter,value);
    };
    const auto text=[&](const char *key,const char *parameter,const char *value) {
      if(!first)settings<<',';first=false;
      settings<<'"'<<key<<"\":"<<std::quoted(declare_parameter<std::string>(parameter,value));
    };
    text("mapping_mode","pct_mapping_mode","static");
    settings<<",\"allow_open_ceiling\":"
        <<(declare_parameter<bool>("pct_allow_open_ceiling",true)?"true":"false");
    integer("block_size","pct_block_size",32);
    integer("slice_update_workers","pct_slice_update_workers",0);
    integer("maturity_min_points","pct_maturity_min_points",3);
    integer("ascent_lookahead_slices","pct_ascent_lookahead_slices",3);
    shared_->surface_noise_tolerance=number("surface_noise_tolerance","pct_surface_noise_tolerance",.05);
    number("open_ceiling_share_height","pct_open_ceiling_share_height",5.);
    number("column_continuity_threshold","pct_column_continuity_threshold",.10);
    reliable_range_=number("reliable_observation_range","pct_reliable_observation_range",5.);
    number("new_height_threshold","pct_new_height_threshold",.10);
    integer("gpu_min_cost_cells","pct_gpu_min_cost_cells",4096);
    integer("gpu_min_query_items","pct_gpu_min_query_items",32768);
    integer("gpu_min_observer_pairs","pct_gpu_min_observer_pairs",32768);
    integer("gpu_min_observer_ray_pairs","pct_gpu_min_observer_ray_pairs",4096);
    integer("gpu_min_stop_items","pct_gpu_min_stop_items",524288);
    integer("gpu_min_points","pct_gpu_min_points",32768);
    integer("gpu_min_ray_points","pct_gpu_min_ray_points",8192);
    integer("gpu_memory_mb","pct_gpu_memory_mb",512);
    number("landing_min_area","pct_landing_min_area",1.5);
    number("planning_budget_seconds","pct_planning_budget_seconds",1.5);
    number("observation_revisit_radius","pct_observation_revisit_radius",1.0);
    number("observation_search_radius","pct_observation_search_radius",2.0);
    integer("floor_min_resolved_frontier_cells","pct_floor_min_resolved_frontier_cells",5);
    settings<<",\"fast_exploration\":"<<(declare_parameter<bool>("pct_fast_exploration",false)?"true":"false");
    integer("fast_min_visible_cells","pct_fast_min_visible_cells",3);
    integer("floor_failed_small_cluster_max_cells","pct_floor_failed_small_cluster_max_cells",0);
    settings<<",\"floor_global_review_enabled\":"
        <<(declare_parameter<bool>("pct_floor_global_review_enabled",true)?"true":"false");
    settings<<",\"floor_four_direction_search\":"
        <<(declare_parameter<bool>("pct_floor_four_direction_search",false)?"true":"false");
    number("floor_direction_search_timeout","pct_floor_direction_search_timeout_seconds",1.5);
    integer("floor_observer_no_progress_slices","pct_floor_observer_no_progress_slices",3);
    number("floor_observer_no_progress_seconds","pct_floor_observer_no_progress_seconds",1.5);
    number("floor_observer_retry_seconds","pct_floor_observer_retry_seconds",5.);
    settings<<",\"floor_observation_band_search\":"
        <<(declare_parameter<bool>("pct_floor_observation_band_search",false)?"true":"false");
    settings<<",\"continuous_stances\":"
        <<(declare_parameter<bool>("pct_continuous_stances",false)?"true":"false");
    number("floor_band_section_length","pct_floor_band_section_length",3.0);
    number("floor_band_turn_angle","pct_floor_band_turn_angle",1.0471975511965976);
    integer("floor_band_count","pct_floor_band_count",3);
    number("floor_band_min_distance","pct_floor_band_min_distance",.5);
    number("floor_band_sample_spacing","pct_floor_band_sample_spacing",.3);
    integer("floor_band_view_batch","pct_floor_band_view_batch",6);
    integer("floor_preview_cache_size","pct_floor_preview_cache_size",8192);
    settings<<",\"floor_observer_batch_enabled\":"
        <<(declare_parameter<bool>("pct_floor_observer_batch_enabled",false)?"true":"false");
    integer("floor_observer_batch_clusters","pct_floor_observer_batch_clusters",4);
    integer("floor_observer_batch_poses","pct_floor_observer_batch_poses",16);
    number("floor_observer_batch_budget_fraction","pct_floor_observer_batch_budget_fraction",.25);
    number("ground_lidar_x","ground_lidar_x",.35);
    number("ground_lidar_z","ground_lidar_z",.20);
    number("ground_lidar_pitch","ground_lidar_pitch",.6108652381980153);
    number("ground_lidar_horizontal_half_angle","ground_lidar_horizontal_half_angle",.7853981633974483);
    number("ground_lidar_elevation_min","ground_lidar_elevation_min",-.0872664625997165);
    number("ground_lidar_elevation_max","ground_lidar_elevation_max",.3490658503988659);
    number("ground_lidar_max_range","ground_lidar_max_range",12.);
    number("ground_lidar_min_range","lidar_min_range",.70);
    settings<<",\"observer_reference_height\":"<<height;
    number("relief_update_threshold","pct_relief_update_threshold",.25);
    number("terrain_update_threshold","pct_terrain_update_threshold",.25);
    number("inflation_update_threshold","pct_inflation_update_threshold",.25);
    integer("traversability_kernel_size","pct_traversability_kernel_size",7);
    integer("inflation_kernel_size","pct_inflation_kernel_size",13);
    number("standable_ratio","pct_standable_ratio",.5);
    shared_->xy_resolution=number("resolution","xy_resolution",.1);
    number("slice_dh","slice_height",.5);
    number("origin_x","pct_origin_x",0);number("origin_y","pct_origin_y",0);number("origin_z","pct_origin_z",0);
    number("robot_radius","robot_radius",.35);number("safety_margin","waypoint_safety_margin",.05);
    number("minimum_clearance","pct_min_clearance",.5);number("desired_clearance","pct_desired_clearance",.55);
    shared_->max_step_height=number("step_max","max_step_height",.16);
    settings<<",\"slope_max\":"<<std::tan(declare_parameter<double>("max_slope_radians",.4))<<'}';
    if(records<1 || cells<1 || !std::isfinite(height) || height<=0)throw std::invalid_argument("invalid PCT capacity/reference height");
    shared_->pct=std::make_shared<le::PctBackend>(root,height,records,cells,settings.str());
    frame_=declare_parameter<std::string>("frame_id","map");
    const auto cloud=declare_parameter<std::string>("cloud_topic","/slam/global_cloud_registered");
    const auto base=declare_parameter<std::string>("base_odom_topic","/slam/global_odometry_base");
    const auto period=declare_parameter<double>("publish_period",1.);
    full_period_=declare_parameter<double>("full_snapshot_period",5.);
    visualization_period_=declare_parameter<double>("visualization_period",full_period_);
    show_=declare_parameter<bool>("publish_map_topics",true);
    max_display_=declare_parameter<int>("max_display_surfaces",120000);
    preview_=declare_parameter<bool>("graph_preview_enabled",false);
    graph_radius_=declare_parameter<double>("graph_search_radius",7.);
    graph_gain_=declare_parameter<double>("graph_min_height_gain",.07);
    graph_candidates_=declare_parameter<int>("graph_max_preview_candidates",8);
    graph_nodes_=declare_parameter<int>("graph_max_preview_nodes",4000);
    if(!std::isfinite(full_period_)||full_period_<=0||!std::isfinite(visualization_period_)||visualization_period_<=0||!std::isfinite(period)||period<=0||max_display_<1||!std::isfinite(graph_radius_)||graph_radius_<=0||
       !std::isfinite(graph_gain_)||graph_gain_<=0||graph_candidates_<1||graph_nodes_<1)
      throw std::invalid_argument("invalid PCT publication/preview settings");
    auto qos=rclcpp::QoS(1).transient_local().reliable();
    surface_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/layers/surfaces",qos);
    planning_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/layers/planning_surfaces",qos);
    returns_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/layers/measured_returns",qos);
    ceilings_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/layers/ceilings",qos);
    coverage_pub_=create_publisher<std_msgs::msg::String>("/exploration/layers/surface_updates",
        rclcpp::QoS(100).transient_local().reliable());
    status_pub_=create_publisher<std_msgs::msg::String>("/exploration/layers/status",qos);
    graph_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/exploration/layers/graph_preview",qos);
    path_pub_=create_publisher<nav_msgs::msg::Path>("/exploration/layers/candidate_path",qos);
    cloud_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    if(!std::isfinite(reliable_range_) || reliable_range_<0)throw std::invalid_argument("invalid PCT reliable observation range");
    add_input(cloud,declare_parameter<std::string>("cloud_sensor_odom_topic","/slam/odometry_lidar"));
    const auto auxiliary=declare_parameter<std::string>("auxiliary_cloud_topic","");
    if(!auxiliary.empty()) {
      if(auxiliary==cloud)throw std::invalid_argument("auxiliary LiDAR requires a distinct cloud topic");
      add_input(auxiliary,declare_parameter<std::string>("auxiliary_sensor_odom_topic","/ground_lidar/odometry_lidar"));
    }
    const auto free_topic=declare_parameter<std::string>("free_ray_cloud_topic","");
    const auto free_pose=declare_parameter<std::string>("free_ray_origin_topic","/slam/free_ray_origin");
    if(!free_topic.empty())add_input(free_topic,free_pose,true);
    base_sub_=create_subscription<nav_msgs::msg::Odometry>(base,rclcpp::SensorDataQoS(),[this](nav_msgs::msg::Odometry::ConstSharedPtr msg){
      if(msg->header.frame_id!=frame_)return;
      base_={msg->pose.pose.position.x,msg->pose.pose.position.y,msg->pose.pose.position.z};base_wall_=wall_now();
      body_height_.store(base_[2]);body_wall_.store(base_wall_);
    });
    publish_period_=period;
    // Failed capture attempts retry promptly, without changing the configured
    // successful publication cadence or waiting inside an odometry callback.
    timer_=create_wall_timer(std::chrono::duration<double>(std::min(period,.05)),[this]{
      const double current=wall_now();
      if(current<next_publish_due_)return;
      if(!pending_publish_since_) {
        pending_publish_since_=current;
        full_requested_.store(last_full_==0 || current-last_full_>=full_period_);
        export_requested_.store(true);
      }
      if(publish_map()) {
        pending_publish_since_=0.;next_publish_due_=wall_now()+publish_period_;
      } else ++capture_retries_;
    });
    if(show_)visualization_thread_=std::thread([this]{visualization_loop();});
    RCLCPP_INFO(get_logger(),"Online PCT map: %zu physical LiDAR inputs, %zu free-only evidence inputs",
        std::count_if(inputs_.begin(),inputs_.end(),[](const auto &p){return !p->free_only;}),
        std::count_if(inputs_.begin(),inputs_.end(),[](const auto &p){return p->free_only;}));
  }
  ~OnlineLayerMapNode() override {
    {
      std::lock_guard<std::mutex> lock(visualization_mutex_);
      visualization_stopping_=true;pending_visualization_.reset();
    }
    visualization_cv_.notify_one();
    if(visualization_thread_.joinable())visualization_thread_.join();
  }
 private:
  static std::int64_t stamp(const builtin_interfaces::msg::Time &t) {
    return static_cast<std::int64_t>(t.sec)*1000000000LL+t.nanosec;
  }
  void drain_input(CloudInput &input) {
    for(auto it=input.pending.begin();it!=input.pending.end();) {
      const auto ns=stamp((*it)->header.stamp);
      const auto found=std::find_if(input.poses.begin(),input.poses.end(),
          [&](const auto &pose){return stamp(pose->header.stamp)==ns;});
      if(found!=input.poses.end()) {
        const auto cloud=*it;it=input.pending.erase(it);
        const auto &p=(*found)->pose.pose.position;
        ++input.matched;on_cloud(*cloud,input,le::Point{p.x,p.y,p.z});
      } else if(!input.poses.empty() && ns<stamp(input.poses.back()->header.stamp)-2000000000LL) {
        ++input.dropped_pose;it=input.pending.erase(it);
      } else ++it;
    }
    input.waiting_pose.store(input.pending.size());
  }
  void add_input(const std::string &cloud,const std::string &pose_topic,bool free_only=false) {
    auto owned=std::make_unique<CloudInput>();auto *input=owned.get();input->topic=cloud;input->pose_topic=pose_topic;input->free_only=free_only;
    // The first (cloud_topic) input is the fixed query reference. Auxiliary
    // LiDARs contribute geometry without alternating the query height.
    input->frontier_query_reference=inputs_.empty();
    rclcpp::SubscriptionOptions options;options.callback_group=cloud_group_;
    if(reliable_range_>0)input->pose_sub=create_subscription<nav_msgs::msg::Odometry>(pose_topic,rclcpp::SensorDataQoS(),
      [this,input](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto &p=msg->pose.pose.position;
        if(msg->header.frame_id!=frame_ || stamp(msg->header.stamp)<=0 ||
           !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
        input->poses.push_back(msg);if(input->poses.size()>128)input->poses.pop_front();
        drain_input(*input);
      },options);
    input->cloud_sub=create_subscription<sensor_msgs::msg::PointCloud2>(cloud,rclcpp::SensorDataQoS(),
      [this,input](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
        ++seen_;++input->seen;
        if(msg->header.frame_id!=frame_){++wrong_frame_;return;}
        if(msg->width && msg->height)shared_->last_sensor_wall_seconds.store(wall_now());
        if(shared_->planning_active.load()){++shared_->dropped_planning;return;}
        if(reliable_range_<=0)on_cloud(*msg,*input,std::nullopt);
        else {
          if(stamp(msg->header.stamp)<=0){++input->dropped_pose;return;}
          input->pending.push_back(msg);
          if(input->pending.size()>5){input->pending.pop_front();++input->dropped_pose;}
          drain_input(*input);
        }
      },options);
    inputs_.push_back(std::move(owned));
  }
  void on_cloud(const sensor_msgs::msg::PointCloud2 &msg,CloudInput &input,const std::optional<le::Point> &origin) {
    if(wall_now()<shared_->reader_yield_until.load()) {++shared_->dropped_planning;return;}
    const double preprocessing_started=wall_now();
    std::vector<le::LayerPoint> points,free_rays;points.reserve(static_cast<std::size_t>(msg.width)*msg.height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
      for(;x!=x.end();++x,++y,++z)if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z)) {
        if(input.free_only || (origin && std::pow(*x-(*origin)[0],2)+std::pow(*y-(*origin)[1],2)+std::pow(*z-(*origin)[2],2)>reliable_range_*reliable_range_)) {
          ++input.filtered_far;free_rays.push_back({*x,*y,*z});continue;
        }
        points.push_back({*x,*y,*z});
      }
    }catch(const std::runtime_error &e){++invalid_cloud_;RCLCPP_WARN(get_logger(),"Invalid registered XYZ: %s",e.what());return;}
    if(points.empty()&&free_rays.empty())return;
    const double preprocessing_ms=1000*(wall_now()-preprocessing_started);
    shared_->last_sensor_wall_seconds.store(wall_now());
    if(shared_->planning_active.load()){++shared_->dropped_planning;return;}
    std::unique_lock<std::shared_mutex> lock(shared_->mutex,std::try_to_lock);
    if(!lock.owns_lock()||shared_->planning_active.load() || wall_now()<shared_->reader_yield_until.load()) {
      ++shared_->dropped_planning;return;
    }
    const double acquired=wall_now();
    le::MapWriteProgress progress(*shared_,"integrate");
    const double body=body_height_.load();
    shared_->pct->append(points,origin,std::isfinite(body)&&wall_now()-body_wall_.load()<.5?
                        std::optional<double>{body}:std::nullopt,free_rays,
                        input.frontier_query_reference&&origin?std::optional<double>{(*origin)[2]}:std::nullopt);
    if(!shared_->pct->last_error().empty()) {
      ++rejected_;RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"PCT integration failed: %s",shared_->pct->last_error().c_str());return;
    }
    const auto version=++shared_->current_version;
    progress.stage("commit");
    // This callback runs on the map executor. Keep fusion and commit in the
    // same write phase; the explorer never sees half-integrated evidence and
    // never has to finish a build in an odometry/action callback.
    if(!shared_->pct->refresh(version)) {
      ++rejected_;RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"PCT commit failed: %s",shared_->pct->last_error().c_str());return;
    }
    shared_->committed_version.store(version);
    shared_->published_wall_seconds.store(wall_now());
    ++input.integrated;
    ++received_;integrated_+=points.size();last_raw_=points.size();
    shared_->last_integration_wall_seconds.store(wall_now());
    // Algorithm timing ends at the coherent commit, before publication work.
    const double algorithm_ms=preprocessing_ms+1000*(wall_now()-acquired);
    preprocess_ms_=preprocessing_ms;
    integration_ms_=algorithm_ms;
    algorithm_total_ms_.store(algorithm_total_ms_.load()+algorithm_ms);
    algorithm_max_ms_.store(std::max(algorithm_max_ms_.load(),algorithm_ms));
    // Fulfil a pending export while this writer already owns the coherent
    // committed map. Continually arriving frames cannot starve publication.
    progress.stage("capture_after_commit");
    capture_publication_locked(acquired,true);
    shared_->writer_finished();
  }
  void capture_publication_locked(double acquired,bool from_writer) {
    if(!export_requested_.exchange(false))return;
    auto result=std::make_shared<CapturedPublication>();
    result->version=shared_->current_version.load();
    result->stamp=now();
    result->captured_wall=wall_now();result->algorithm_ms=integration_ms_.load();
    result->preprocess_ms=preprocess_ms_.load();
    result->algorithm_updates=received_.load();result->algorithm_total_ms=algorithm_total_ms_.load();
    result->algorithm_max_ms=algorithm_max_ms_.load();
    result->full=full_requested_.load();result->from_writer=from_writer;
    result->surface_records=shared_->pct->point_count();
    const double began=wall_now();
    if(result->surface_records) {
      result->ready=shared_->committed_version.load()==result->version || shared_->pct->refresh(result->version);
      if(result->ready)shared_->committed_version.store(result->version);
    }
    const double committed=wall_now();result->commit_ms=1000*(committed-began);
    if(result->ready) {
      // Coverage is independent of RViz. Capture changed buffers only; never
      // walk the historical display cache while holding the planning lock.
      result->snapshot=shared_->pct->capture_inspection(result->version,false,true);
      if(!result->snapshot) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"PCT export failed: %s",shared_->pct->last_error().c_str());
        export_requested_.store(true);return;
      }
    }
    result->metadata=shared_->pct->map_metadata();
    result->inspection_ms=1000*(wall_now()-committed);
    result->locked_ms=1000*(wall_now()-acquired);
    std::lock_guard<std::mutex> handoff(publication_mutex_);
    captured_publication_=std::move(result);
  }
  std::shared_ptr<CapturedPublication> take_publication() {
    std::lock_guard<std::mutex> handoff(publication_mutex_);
    return std::exchange(captured_publication_,{});
  }
  void queue_visualization(Visualization job) {
    {
      std::lock_guard<std::mutex> lock(visualization_mutex_);
      if(pending_visualization_)++visualization_stats_.replaced;
      pending_visualization_=std::move(job);
    }
    visualization_cv_.notify_one();
  }
  void snapshot_preview(le::PctInspection &data,const le::Point &base) const {
    // Display existing snapshot geometry only. Live A* diagnostics belong to
    // offline inspection, never a rendering callback competing with planning.
    data.preview_state="snapshot_geometry_only_unvalidated";
    for(std::size_t at=0;at+64<=data.surfaces.size();at+=64) {
      float xyz[3],cost;std::uint32_t flags;
      std::memcpy(xyz,data.surfaces.data()+at,12);
      std::memcpy(&cost,data.surfaces.data()+at+16,4);
      std::memcpy(&flags,data.surfaces.data()+at+32,4);
      if(cost<0 || cost>20 || ((flags>>8)&255)!=0 || std::hypot(xyz[0]-base[0],xyz[1]-base[1])>graph_radius_)continue;
      const le::Point p{xyz[0],xyz[1],xyz[2]};
      if(data.preview_nodes.size()<static_cast<std::size_t>(graph_nodes_))data.preview_nodes.push_back(p);
      if(xyz[2]>=base[2]-reference_height_+graph_gain_ && data.preview_candidates.size()<static_cast<std::size_t>(graph_candidates_))
        data.preview_candidates.push_back(p);
    }
  }
  void visualization_loop() {
#ifdef __linux__
    // Lower this worker's scheduling priority only, not the map/control threads.
    setpriority(PRIO_PROCESS,static_cast<id_t>(syscall(SYS_gettid)),10);
#endif
    for(;;) {
      Visualization job;
      {
        std::unique_lock<std::mutex> lock(visualization_mutex_);
        visualization_cv_.wait(lock,[this]{return visualization_stopping_ || pending_visualization_.has_value();});
        if(visualization_stopping_)return;
        job=std::move(*pending_visualization_);pending_visualization_.reset();
      }
      try {
        const auto began=wall_now();
        auto data=le::PctBackend::render_inspection(*job.snapshot,max_display_,true);
        if(preview_)snapshot_preview(data,job.base);
        const auto rendered=wall_now();
        surface_pub_->publish(cloud_message(std::move(data.display),job.header,true));
        planning_pub_->publish(cloud_message(std::move(data.surfaces),job.header,true));
        returns_pub_->publish(cloud_message(std::move(data.returns),job.header,false));
        ceilings_pub_->publish(cloud_message(std::move(data.ceilings),job.header,false));
        if(preview_)publish_preview(data,job.header);
        const auto ended=wall_now();
        std::lock_guard<std::mutex> lock(visualization_mutex_);
        ++visualization_stats_.sequence;visualization_stats_.version=job.version;
        visualization_stats_.render_ms=1000*(rendered-began);visualization_stats_.publish_ms=1000*(ended-rendered);
        visualization_stats_.age_ms=1000*(ended-job.captured_wall);
      } catch(const std::exception &e) {
        std::lock_guard<std::mutex> lock(visualization_mutex_);++visualization_stats_.errors;
        RCLCPP_WARN(get_logger(),"RViz snapshot publication failed: %s",e.what());
      }
    }
  }
  bool publish_map() {
    const auto started=wall_now();
    auto captured=take_publication();
    if(!captured) {
      // The writer reserved this short interval for a real failed reader.
      // Export must not take the same exclusive lock and steal that turn.
      // An already-captured publication still renders outside the lock.
      if(shared_->defer_capture_for_reader(wall_now()))return false;
      // A generic planner reservation is not a publication veto: only the
      // bounded turn granted to an actual failed reader takes precedence.
      // A failed try keeps the request for the next writer or 50 ms retry.
      std::unique_lock<std::shared_mutex> lock(shared_->mutex,std::try_to_lock);
      if(lock.owns_lock() && !shared_->defer_capture_for_reader(wall_now())) {
        le::MapWriteProgress progress(*shared_,"publication_capture");
        capture_publication_locked(wall_now(),false);
        shared_->writer_finished();
      }
    }
    if(!captured)captured=take_publication();
    if(!captured)return false;
    const auto version=captured->version;
    const auto surface_records=captured->surface_records;
    const auto snapshot=captured->snapshot;
    const bool ready=captured->ready,full=captured->full;
    const double commit_ms=captured->commit_ms,inspection_ms=captured->inspection_ms;
    const double locked_ms=captured->locked_ms,lock_wait_ms=1000*(started-pending_publish_since_);
    le::PctInspection inspection;std::string metadata=captured->metadata;
    bool first_visual=false;
    {std::lock_guard<std::mutex> lock(visualization_mutex_);first_visual=visualization_stats_.sequence==0;}
    const bool visual_subscribers=surface_pub_->get_subscription_count() || planning_pub_->get_subscription_count() ||
        returns_pub_->get_subscription_count() || ceilings_pub_->get_subscription_count() ||
        (preview_ && (graph_pub_->get_subscription_count() || path_pub_->get_subscription_count()));
    // Seed retained topics once; thereafter don't assemble unused display maps.
    const bool visual_due=show_ && started>=next_visualization_due_ && (first_visual || visual_subscribers);
    std::string coverage_update;
    const double render_began=wall_now();
    if(snapshot) {
      // Consume every coverage delta in order. Only the disposable visual job
      // may be replaced; dropping a coverage delta would invalidate the metric.
      auto view=publication_cache_.apply(*snapshot,full || visual_due);
      // A periodic coverage reset needs all rows, but no display sorting/clouds.
      inspection=le::PctBackend::render_inspection(*view,max_display_,false,&coverage_update,full);
      if(preview_)inspection.preview_state="snapshot_geometry_only_unvalidated";
      metadata=inspection.metadata;
      coverage_pub_->publish(std_msgs::msg::String().set__data(coverage_update));
      if(full){last_full_=started;full_version_=version;}
      if(visual_due) {
        std_msgs::msg::Header header;header.frame_id=frame_;header.stamp=captured->stamp;
        queue_visualization({view,header,version,base_,captured->captured_wall});
        next_visualization_due_=started+visualization_period_;
      }
    }
    const double render_ms=1000*(wall_now()-render_began);
    VisualizationStats visual;
    {std::lock_guard<std::mutex> lock(visualization_mutex_);visual=visualization_stats_;}
    std::ostringstream json;
    json<<"{\"backend\":\"project_pct_interval_online\",\"version\":"<<version
      <<",\"reliable_observation_range\":"<<reliable_range_
      <<",\"pct_version\":"<<version<<",\"pct_ready\":"<<(ready?"true":"false")
      <<",\"pct_surface_records\":"<<surface_records
      <<",\"cloud_messages_seen\":"<<seen_<<",\"clouds_received\":"<<received_
      <<",\"integrated_points\":"<<integrated_<<",\"rejected_frames\":"<<rejected_
      <<",\"wrong_frame\":"<<wrong_frame_<<",\"invalid_cloud\":"<<invalid_cloud_
      <<",\"dropped_planning\":"<<shared_->dropped_planning.load()
      <<",\"last_sensor_age\":"<<(shared_->last_sensor_wall_seconds.load()>0?wall_now()-shared_->last_sensor_wall_seconds.load():-1.)
      <<",\"last_integration_age\":"<<(shared_->last_integration_wall_seconds.load()>0?wall_now()-shared_->last_integration_wall_seconds.load():-1.)
      <<",\"committed_input_version\":"<<shared_->committed_version.load()
      <<",\"reader_waiting\":"<<(shared_->reader_waiting.load()?"true":"false")
      <<",\"reader_turn_reserved\":"<<(shared_->reader_turn_reserved.load()?"true":"false")
      <<",\"last_raw_cloud_points\":"<<last_raw_<<",\"integration_ms\":"<<captured->algorithm_ms
      <<",\"algorithm_update_ms\":"<<captured->algorithm_ms
      <<",\"algorithm_preprocess_ms\":"<<captured->preprocess_ms
      <<",\"algorithm_updates\":"<<captured->algorithm_updates
      <<",\"algorithm_update_total_ms\":"<<captured->algorithm_total_ms
      <<",\"algorithm_update_max_ms\":"<<captured->algorithm_max_ms
      <<",\"pct_map\":"<<metadata<<",\"graph_state\":\""<<inspection.preview_state
      <<"\",\"graph_path_points\":"<<inspection.path.size()
      <<",\"inspection_valid\":"<<(inspection.valid?"true":"false")
      <<",\"lock_wait_ms\":"<<lock_wait_ms<<",\"commit_ms\":"<<commit_ms
      <<",\"capture_retries\":"<<capture_retries_
      <<",\"capture_from_writer\":"<<(captured->from_writer?"true":"false")
      <<",\"inspection_ms\":"<<inspection_ms<<",\"lock_held_ms\":"<<locked_ms
      <<",\"render_outside_lock_ms\":"<<render_ms
      <<",\"export_capture_ms\":"<<inspection_ms<<",\"coverage_publish_ms\":"<<render_ms
      <<",\"timing_schema\":2,\"visualization_period\":"<<visualization_period_
      <<",\"visualization_enabled\":"<<(show_?"true":"false")
      <<",\"visualization_sequence\":"<<visual.sequence<<",\"visualization_version\":"<<visual.version
      <<",\"visualization_render_ms\":"<<visual.render_ms<<",\"visualization_publish_ms\":"<<visual.publish_ms
      <<",\"visualization_age_ms\":"<<visual.age_ms<<",\"visualization_replaced\":"<<visual.replaced
      <<",\"visualization_errors\":"<<visual.errors
      <<",\"exported_version\":"<<(snapshot?version:0)
      <<",\"full_snapshot_version\":"<<full_version_
      <<",\"full_snapshot_period\":"<<full_period_
      <<",\"read_wait_ms\":"<<shared_->last_read_wait_ms.load()
      <<",\"read_commit_ms\":"<<shared_->last_read_commit_ms.load()
      <<",\"read_phase_ms\":"<<shared_->last_read_phase_ms.load()
      <<",\"planning_ms\":"<<shared_->last_planning_ms.load()
      <<",\"update_ms\":"<<1000*(wall_now()-started)<<",\"cloud_sources\":[";
    for(std::size_t i=0;i<inputs_.size();++i) {
      if(i)json<<',';const auto &input=*inputs_[i];
      json<<"{\"topic\":"<<std::quoted(input.topic)<<",\"seen\":"<<input.seen.load()
          <<",\"integrated\":"<<input.integrated.load()
          <<",\"sensor_pose_topic\":"<<std::quoted(input.pose_topic)
          <<",\"frontier_query_reference\":"<<(input.frontier_query_reference?"true":"false")
          <<",\"matched_pose_frames\":"<<input.matched.load()<<",\"waiting_pose_frames\":"<<input.waiting_pose.load()
          <<",\"dropped_pose_frames\":"<<input.dropped_pose.load()<<",\"filtered_far_points\":"<<input.filtered_far.load()<<'}';
    }
    json<<"]}";
    status_pub_->publish(std_msgs::msg::String().set__data(json.str()));
    return true;
  }
  void publish_preview(const le::PctInspection &data,const std_msgs::msg::Header &header) {
    using Marker=visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray array;Marker clear;clear.header=header;clear.action=Marker::DELETEALL;array.markers.push_back(clear);
    const auto marker=[&](int id,int type,double r,double g,double b,double size,const std::vector<le::Point> &points) {
      Marker m;m.header=header;m.ns="pct_ascent_preview";m.id=id;m.type=type;m.action=Marker::ADD;
      m.pose.orientation.w=1.;m.scale.x=m.scale.y=m.scale.z=size;m.color.r=r;m.color.g=g;m.color.b=b;m.color.a=.8;
      for(const auto &p:points){geometry_msgs::msg::Point q;q.x=p[0];q.y=p[1];q.z=p[2]+.03;m.points.push_back(q);}array.markers.push_back(std::move(m));
    };
    marker(0,Marker::POINTS,.5,.7,.8,.035,data.preview_nodes);
    marker(1,Marker::SPHERE_LIST,1.,.65,0.,.11,data.preview_candidates);
    marker(2,Marker::LINE_STRIP,1.,.1,.9,.06,data.path);graph_pub_->publish(array);
    nav_msgs::msg::Path path;path.header=header;
    for(const auto &p:data.path){geometry_msgs::msg::PoseStamped pose;pose.header=header;pose.pose.orientation.w=1.;
      pose.pose.position.x=p[0];pose.pose.position.y=p[1];pose.pose.position.z=p[2];path.poses.push_back(pose);}path_pub_->publish(path);
  }
  std::shared_ptr<le::SharedLayerMap> shared_;
  std::vector<std::unique_ptr<CloudInput>> inputs_;
  le::Point base_{};double base_wall_=0,graph_radius_=7,graph_gain_=.07,reliable_range_=5.;
  std::atomic<double> body_height_{std::numeric_limits<double>::quiet_NaN()},body_wall_{0.};
  std::atomic<double> integration_ms_{0},preprocess_ms_{0};
  std::atomic<double> algorithm_total_ms_{0},algorithm_max_ms_{0};
  double full_period_=5.,last_full_=0.,publish_period_=1.,next_publish_due_=0.,pending_publish_since_=0.;
  double visualization_period_=5.,next_visualization_due_=0.,reference_height_=.32;
  std::uint64_t full_version_=0,capture_retries_=0;
  std::atomic<bool> export_requested_{false},full_requested_{true};
  std::mutex publication_mutex_;
  std::shared_ptr<CapturedPublication> captured_publication_;
  le::PctInspectionCache publication_cache_;
  std::mutex visualization_mutex_;
  std::condition_variable visualization_cv_;
  std::optional<Visualization> pending_visualization_;
  VisualizationStats visualization_stats_;
  bool visualization_stopping_=false;
  std::thread visualization_thread_;
  int max_display_=120000,graph_candidates_=8,graph_nodes_=4000;
  bool show_=true,preview_=true;std::string frame_;
  std::atomic<std::uint64_t> seen_{0},received_{0},rejected_{0},integrated_{0},wrong_frame_{0},invalid_cloud_{0};
  std::atomic<std::size_t> last_raw_{0};
  rclcpp::CallbackGroup::SharedPtr cloud_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr base_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr surface_pub_,planning_pub_,returns_pub_,ceilings_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,coverage_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
std::shared_ptr<rclcpp::Node> make_online_layer_map_node(std::shared_ptr<le::SharedLayerMap> shared) {
  return std::make_shared<OnlineLayerMapNode>(std::move(shared));
}
