#include <plan_env/grid_map.h>
#include <limits>
#include <unordered_map>

namespace {
std::int64_t cloudStamp(const builtin_interfaces::msg::Time& stamp) {
  return std::int64_t(stamp.sec)*1000000000LL+stamp.nanosec;
}
// Exact grid-coordinate DDA. Ties cross all tied faces: touching a corner
// does not constitute a free observation of its side-adjacent voxels.
template<class Visit>
void freeRay(const Eigen::Vector3d& a,const Eigen::Vector3d& b,Visit visit) {
  Eigen::Vector3i cell=a.array().floor().cast<int>();
  const Eigen::Vector3i end=b.array().floor().cast<int>();
  const Eigen::Vector3d direction=b-a;
  Eigen::Vector3d next,increment;
  Eigen::Vector3i step;
  for(int axis=0;axis<3;++axis) {
    step[axis]=direction[axis]>0.?1:direction[axis]<0.?-1:0;
    increment[axis]=step[axis]?1./std::abs(direction[axis]):std::numeric_limits<double>::infinity();
    next[axis]=step[axis]?((cell[axis]+(step[axis]>0?1:0))-a[axis])/direction[axis]:increment[axis];
  }
  const int budget=(end-cell).cwiseAbs().sum()+3;
  for(int count=0;count<budget && cell!=end;++count) {
    if(!visit(cell))break;
    const double crossing=next.minCoeff();
    for(int axis=0;axis<3;++axis)if(next[axis]<=crossing+1e-12) {
      cell[axis]+=step[axis];next[axis]+=increment[axis];
    }
  }
}
}

Eigen::Vector3i GridMap::cloudIndex(int address) const {
  const int yz=mp_.map_voxel_num_.y()*mp_.map_voxel_num_.z();
  return {address/yz,(address%yz)/mp_.map_voxel_num_.z(),address%mp_.map_voxel_num_.z()};
}

void GridMap::recordCloudHeight(int address, double z) {
  auto [it,inserted]=cloud_hit_heights_.try_emplace(address,z,z);
  if(!inserted) {
    it->second.x()=std::min(it->second.x(),z);
    it->second.y()=std::max(it->second.y(),z);
  }
}

bool GridMap::cloudHeightOverlap(int address,double lower,double upper) const {
  const auto it=cloud_hit_heights_.find(address);
  if(it==cloud_hit_heights_.end())return true; // No point evidence: conservative voxel.
  return it->second.y()>=lower-1e-9 && it->second.x()<=upper+1e-9;
}

void GridMap::cloudOriginCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  const auto stamp=cloudStamp(msg->header.stamp);
  const auto& p=msg->pose.pose.position;
  if(stamp<=0 || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || msg->header.frame_id.empty())return;
  legbot_tf::Point origin(p.x,p.y,p.z);
  if(msg->header.frame_id!=mp_.frame_id_) {
    try {
      legbot_tf::StampedTransform transform;
      tf_listener_.lookupTransform(mp_.frame_id_,msg->header.frame_id,legbot::Time(msg->header.stamp),transform);
      origin=transform*origin;
    } catch(const legbot_tf::TransformException&) {return;}
  }
  cloud_origins_.emplace_back(stamp,Eigen::Vector3d(origin.x(),origin.y(),origin.z()));
  while(cloud_origins_.size()>128)cloud_origins_.pop_front();
}

void GridMap::integrateRetainedCloud(const sensor_msgs::msg::PointCloud2& msg,
    const pcl::PointCloud<pcl::PointXYZ>& points,const legbot_tf::StampedTransform& transform) {
  const auto stamp=cloudStamp(msg.header.stamp);
  if(stamp<=0 || stamp<=last_cloud_stamp_)return;
  std::optional<Eigen::Vector3d> origin;
  for(auto it=cloud_origins_.rbegin();it!=cloud_origins_.rend();++it)
    if(it->first==stamp) {origin=it->second;break;}
  // One measured endpoint per voxel, preserving the actual ray direction.
  std::unordered_map<int,Eigen::Vector3d> endpoints;
  std::unordered_set<int> hits,misses;
  endpoints.reserve(points.size()/2);hits.reserve(points.size()/2);
  for(const auto& p:points) {
    if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))continue;
    const auto mapped=transform*legbot_tf::Point(p.x,p.y,p.z);
    const Eigen::Vector3d point(mapped.x(),mapped.y(),mapped.z());
    if(!point.allFinite() || !isInMap(point))continue;
    if((mp_.robot_clearance_.array()>0.).all() &&
        ((point-md_.camera_pos_).array()/mp_.robot_clearance_.array()).square().sum()<1.)continue;
    Eigen::Vector3i id;posToIndex(point,id);const int address=toAddress(id);
    endpoints.emplace(address,point);
    if(((point-md_.camera_pos_).cwiseAbs().array()<mp_.local_update_range_.array()).all()) {
      recordCloudHeight(address,point.z());
      hits.insert(address);
    }
  }
  if(endpoints.empty())return; // Invalid/self-only frames are not fresh evidence.
  // Drop only geometry outside the rolling local window, never for age or
  // missing returns. This bounds storage even on long multi-floor missions.
  for(auto it=cloud_obstacles_.begin();it!=cloud_obstacles_.end();) {
    const auto id=cloudIndex(*it);Eigen::Vector3d point;indexToPos(id,point);
    if(((point-md_.camera_pos_).cwiseAbs().array()>
        (mp_.local_update_range_.array()+mp_.resolution_)).any()) {
      md_.occupancy_buffer_[*it]=mp_.clamp_min_log_-mp_.unknown_flag_;
      cloud_hit_heights_.erase(*it);
      it=cloud_obstacles_.erase(it);
    } else ++it;
  }
  for(int address:hits) {
    cloud_obstacles_.insert(address);
    md_.occupancy_buffer_[address]=mp_.clamp_max_log_;
  }
  std::size_t ray_cells=0;
  if(origin && isInMap(*origin)) {
    const double near=std::max(cloud_ray_min_range_,mp_.min_ray_length_);
    const double guard=std::sqrt(3.)*mp_.resolution_*.5;
    for(const auto& entry:endpoints) {
      const Eigen::Vector3d delta=entry.second-*origin;const double length=delta.norm();
      if(length<=near+2.*guard)continue;
      const auto direction=delta/length;
      const double far=std::min(length-guard,mp_.max_ray_length_);
      if(far<=near+guard)continue;
      const Eigen::Vector3d start=*origin+direction*(near+guard);
      const Eigen::Vector3d end=*origin+direction*far;
      if(!isInMap(start) || !isInMap(end))continue;
      freeRay((start-mp_.map_origin_)*mp_.resolution_inv_,
              (end-mp_.map_origin_)*mp_.resolution_inv_,[&](const Eigen::Vector3i& id) {
        if(!isInMap(id))return false;
        ++ray_cells;const int address=toAddress(id);
        // Most traversed cells are free: use the existing dense buffer
        // before any hash lookup, without allocating a dense history copy.
        if(md_.occupancy_buffer_[address]<=mp_.min_occupancy_log_)return true;
        if(hits.count(address))return false; // first current hit blocks farther clearing
        misses.insert(address);
        return true;
      });
    }
  }
  std::size_t removed=0;
  // At most one miss vote per voxel per frame. Many grazing rays in one
  // scan must not clear a previously measured wall. Current hits win.
  for(int address:misses)if(!hits.count(address)) {
    auto& value=md_.occupancy_buffer_[address];
    value=std::max(mp_.clamp_min_log_,value+mp_.prob_miss_log_);
    if(value<=mp_.min_occupancy_log_) {
      cloud_obstacles_.erase(address);cloud_hit_heights_.erase(address);++removed;
    }
  }
  // Rebuild all contributions, so clearing one obstacle cannot erase
  // inflation still supplied by a neighboring retained obstacle.
  for(int address:cloud_inflated_)md_.occupancy_buffer_inflate_[address]=0;
  cloud_inflated_.clear();
  const int inflation=std::ceil(mp_.obstacles_inflation_/mp_.resolution_);
  for(int address:cloud_obstacles_) {
    const auto id=cloudIndex(address);
    for(int x=-inflation;x<=inflation;++x)for(int y=-inflation;y<=inflation;++y)for(int z=-1;z<=1;++z) {
      const Eigen::Vector3i expanded=id+Eigen::Vector3i(x,y,z);
      if(!isInMap(expanded))continue;
      const int inflated=toAddress(expanded);
      if(!md_.occupancy_buffer_inflate_[inflated]) {
        md_.occupancy_buffer_inflate_[inflated]=1;cloud_inflated_.push_back(inflated);
      }
    }
  }
  posToIndex(md_.camera_pos_-mp_.local_update_range_-Eigen::Vector3d::Constant(mp_.resolution_),md_.local_bound_min_);
  posToIndex(md_.camera_pos_+mp_.local_update_range_+Eigen::Vector3d::Constant(mp_.resolution_),md_.local_bound_max_);
  boundIndex(md_.local_bound_min_);boundIndex(md_.local_bound_max_);
  map_stamp_=msg.header.stamp;last_cloud_stamp_=stamp;
  ROS_INFO_THROTTLE(1.,"[EGO map history] occupied=%zu hits=%zu free_votes=%zu removed=%zu exact_origin=%s ray_cells=%zu",
      cloud_obstacles_.size(),hits.size(),misses.size(),removed,origin?"true":"false",ray_cells);
}
