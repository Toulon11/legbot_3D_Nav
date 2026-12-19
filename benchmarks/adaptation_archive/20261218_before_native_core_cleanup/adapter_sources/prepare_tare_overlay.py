#!/usr/bin/env python3
"""Calibrated TARE copy; upstream remains read-only and hash-locked."""
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def main():
    base=Path(__file__).resolve().parent
    upstream=base/'upstream/TARE'
    lock=next(s for s in json.loads((base/'upstream_lock.json').read_text())['sources'] if s['method']=='TARE')
    if subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()!=lock['commit']:
        raise RuntimeError('TARE revision differs from lock')
    if subprocess.check_output(['git','-C',str(upstream),'status','--porcelain'],text=True).strip():
        raise RuntimeError('Upstream TARE must remain clean')
    target=base/'runtime/workspace/tare_overlay/tare_planner'
    if target.exists():shutil.rmtree(target)
    shutil.copytree(upstream/'src/tare_planner',target)
    changes={}
    def edit(name,old,new,count=1):
        p=target/name;s=p.read_text()
        if s.count(old)!=count:raise RuntimeError(f'Patch context drift: {name}: {old[:60]}')
        changes.setdefault(name,s)
        p.write_text(s.replace(old,new))
    helper='include/utils/benchmark_sensor_model.hpp'
    (target/helper).write_bytes((base/'tare_sensor_model.hpp').read_bytes());changes[helper]=''
    lidar='include/lidar_model/lidar_model.h'
    edit(lidar,'#include <utils/misc_utils.h>','#include <utils/misc_utils.h>\n#include <utils/benchmark_sensor_model.hpp>')
    # Keep native angular occlusion bins, expand their address domain to cover
    # the tilted instrument. The physical FOV gate below limits visible rays.
    edit(lidar,'static const int kVerticalFOV = 24;','static const int kVerticalFOV = 180;')
    edit(lidar,'std::array<float, kHorizontalVoxelSize * kVerticalVoxelSize> covered_voxel_;',
        'std::array<float, kHorizontalVoxelSize * kVerticalVoxelSize> covered_voxel_{};')
    edit(lidar,'    double distance_to_point = misc_utils_ns::PointXYZDist<PointType, geometry_msgs::Point>(point, pose_.position);',
        '''    const Eigen::Vector3d candidate(pose_.position.x,pose_.position.y,pose_.position.z);
    if(!tare_benchmark::visible(Eigen::Vector3d(point.x,point.y,point.z),candidate))
      return'''+';\n'+'''    const auto sensor=tare_benchmark::origin(candidate);
    const double distance_to_point=(Eigen::Vector3d(point.x,point.y,point.z)-sensor).norm();''',count=2)
    # CheckVisibility returns bool, unlike UpdateCoverage.
    p=target/lidar;s=p.read_text();start=s.index('  bool CheckVisibility(')
    s=s[:start]+s[start:].replace('      return;','      return false;',1);p.write_text(s)
    for axis in 'xyz':
        edit(lidar,f'double d{axis} = point.{axis} - pose_.position.{axis};',f'double d{axis} = point.{axis} - sensor.{axis}();',count=2)
    # No approximate +/-12 degree gates remain in coverage/viewpoint tests.
    utils='src/utils/misc_utils.cpp'
    signature='double vertical_fov_ratio, double range, double xy_dist_threshold, double z_diff_threshold, bool print)\n{'
    edit(utils,'#include "../include/utils/misc_utils.h"','#include "../include/utils/misc_utils.h"\n#include <utils/benchmark_sensor_model.hpp>')
    edit(utils,signature,signature+'\n  return tare_benchmark::visible(point_position,viewpoint_position);\n')
    manager='src/viewpoint_manager/viewpoint_manager.cpp'
    for sig in ['bool ViewPointManager::InFOV(', 'bool ViewPointManager::InFOVAndRange(']:
        p=target/manager;s=p.read_text();changes.setdefault(manager,s)
        i=s.index('{',s.index(sig))+1
        s=s[:i]+'\n  return tare_benchmark::visible(point_position,viewpoint_position);\n'+s[i:];p.write_text(s)
    edit(manager,'kDiffZMax = kSensorRange * kVerticalFOVRatio;','kDiffZMax = kSensorRange;')
    planning='src/planning_env/planning_env.cpp'
    edit(planning,'double diff_z_max = sensor_range * vertical_fov_ratio;','double diff_z_max = sensor_range;')
    controller='src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp'
    edit(controller,'  pd_.robot_yaw_ = yaw;','  pd_.robot_yaw_ = yaw;\n  tare_benchmark::update(state_estimation_msg->pose.pose);')
    # Expose existing stopped_ state; exploration_finished_ means START return.
    edit(controller,'  exploration_finish_pub_.publish(exploration_finished_msg);',
        '''  exploration_finish_pub_.publish(exploration_finished_msg);
  static ros::Publisher benchmark_stopped_pub = ros::NodeHandle().advertise<std_msgs::Bool>("/benchmark/tare_stopped",1,true);
  std_msgs::Bool benchmark_stopped; benchmark_stopped.data=stopped_;
  benchmark_stopped_pub.publish(benchmark_stopped);''')
    # Guard an upstream zero-distance waypoint normalization, not a new goal.
    edit(controller,'if (r < extend_dist && pp_.kExtendWayPoint)','if (r > 1e-6 && r < extend_dist && pp_.kExtendWayPoint)')
    # Physical ray origin, never the base center.
    header='include/planning_env/planning_env.h'
    edit(header,'rolling_occupancy_grid_->RayTrace(robot_position_);','rolling_occupancy_grid_->RayTrace(tare_benchmark::origin(robot_position_));')
    # Preserve finite far-return prefixes as FREE evidence only. They must not
    # enter the terrain, keypose graph, surface gain, or occupied endpoint map.
    edit(header,'  void UpdateRegisteredCloud(typename pcl::PointCloud<PCLPointType>::Ptr& cloud)',
        '  void UpdateRegisteredCloud(typename pcl::PointCloud<PCLPointType>::Ptr& cloud)')
    p=target/header;s=p.read_text();anchor='  template <class PCLPointType>\n  void UpdateRegisteredCloud'
    s=s.replace(anchor,'''  void UpdateBenchmarkFree(const pcl::PointCloud<pcl::PointXYZI>& cloud) {
    rolling_occupancy_grid_->UpdateMeasuredFree(cloud,tare_benchmark::measured_origin);
  }
'''+anchor);p.write_text(s)
    grid='include/rolling_occupancy_grid/rolling_occupancy_grid.h'
    edit(grid,'  void RayTrace(const Eigen::Vector3d& origin);',
        '''  void RayTrace(const Eigen::Vector3d& origin);
  void UpdateMeasuredFree(const pcl::PointCloud<pcl::PointXYZI>& cloud,const Eigen::Vector3d& origin) {
    if(!initialized_)return;
    const Eigen::Vector3i start=occupancy_array_->Pos2Sub(origin);
    if(!occupancy_array_->InRange(start))return;
    for(const auto& point:cloud.points) {
      Eigen::Vector3d diff=Eigen::Vector3d(point.x,point.y,point.z)-origin;
      if(!std::isfinite(diff.norm())||diff.norm()<4.)continue;
      const Eigen::Vector3i end=occupancy_array_->Pos2Sub(origin+diff.normalized()*4.);
      if(!occupancy_array_->InRange(end))continue;
      std::vector<Eigen::Vector3i> cells;RayTraceHelper(start,end,cells);
      for(const auto& sub:cells) {
        const int ind=rolling_grid_->GetArrayInd(occupancy_array_->Sub2Ind(sub));
        if(occupancy_array_->GetCellValue(ind)==OCCUPIED)break;
        occupancy_array_->SetCellValue(ind,FREE);
      }
    }
  }''')
    edit(controller,'  pcl::fromROSMsg(*registered_scan_msg, *registered_scan_tmp);',
        '''  tare_benchmark::frame_origin(*registered_scan_msg);
  pcl::PointCloud<pcl::PointXYZI> benchmark_frame, benchmark_free;
  pcl::fromROSMsg(*registered_scan_msg,benchmark_frame);
  for(const auto& point:benchmark_frame.points) {
    if(point.intensity<0)benchmark_free.push_back(point);
    else {pcl::PointXYZ hit;hit.x=point.x;hit.y=point.y;hit.z=point.z;registered_scan_tmp->push_back(hit);}
  }
  if(registered_scan_tmp->empty()) {
    pd_.planning_env_->UpdateBenchmarkFree(benchmark_free);return;
  }''')
    edit(controller,'  pd_.planning_env_->UpdateRegisteredCloud<pcl::PointXYZI>(pd_.registered_cloud_->cloud_);',
        '''  pd_.planning_env_->UpdateRegisteredCloud<pcl::PointXYZI>(pd_.registered_cloud_->cloud_);
  pd_.planning_env_->UpdateBenchmarkFree(benchmark_free);''')
    edit(header,'rolling_occupancy_grid_->RayTrace(tare_benchmark::origin(robot_position_));',
        'rolling_occupancy_grid_->RayTrace(tare_benchmark::measured_origin);')
    diff=''.join(''.join(difflib.unified_diff(before.splitlines(True),(target/name).read_text().splitlines(True),
        fromfile='a/'+name,tofile='b/'+name)) for name,before in changes.items())
    (base/'tare_interface.patch').write_text(diff)
    manifest=dict(upstream_commit=lock['commit'],patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),
        stage='interface_validation',scope='physical_single45_sensor_and_native_stopped_feedback',
        candidate_heading_assumption='current-to-candidate bearing; no yaw decision added to native TARE',
        pending=['sensor model synthetic and live qualification','complete exploration and return trial'],
        files={name:hashlib.sha256((target/name).read_bytes()).hexdigest() for name in changes})
    (target.parent/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))


if __name__=='__main__':main()
