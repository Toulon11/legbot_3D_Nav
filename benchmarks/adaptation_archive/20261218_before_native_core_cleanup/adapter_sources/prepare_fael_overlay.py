#!/usr/bin/env python3
"""Reproducible FAEL transport/diagnostic fixes on a copy, never upstream.

The overlay connects the existing native status publisher, adds admission
diagnostics and adapts viewpoint visibility to the actual physical sensor.
Its native completion predicate, map, roadmap and tour solver are retained.
The generated diff and hashes must accompany all adapted benchmark results.
"""
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def main():
    base=Path(__file__).resolve().parent
    upstream=base/'upstream/FAEL'
    locked=next(s for s in json.loads((base/'upstream_lock.json').read_text())['sources']
                if s['method']=='FAEL')['commit']
    actual=subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()
    if actual!=locked:raise ValueError('FAEL source revision differs from lock')
    original=upstream/'fael_planner/planner'
    target=base/'runtime/workspace/fael_overlay/planner'
    if target.exists():shutil.rmtree(target)
    shutil.copytree(original,target)
    changed={}

    def edit(name, old, new):
        p=target/name
        before=p.read_text()
        if before.count(old)!=1:raise ValueError('patch anchor changed: '+name)
        changed.setdefault(name,before)
        p.write_text(before.replace(old,new))

    cpp='src/topo_planner/topo_planner.cpp'
    edit(cpp,'        planner_action_server_.start();', '''        planner_goal_id_ = 0;
        msgs_timer_ = nh_private_.createTimer(ros::Duration(0.2),
            [this](const ros::TimerEvent &) { topo_planner_msgs_publish(); });
        planner_action_server_.start();''')
    edit(cpp,'        //update before planning', '''        planner_goal_id_ = goal->iteration_id;
        //update before planning''')
    edit(cpp,'        control_planner_interface::ExplorerPlannerResult result;', '''        ROS_INFO_THROTTLE(1.0,
            "[baseline audit] frontiers=%zu samples=%zu attached_views=%zu tour_points=%zu max_gain=%.6f",
            elements_->frontier_map_->getFrontiers().size(),
            elements_->viewpoint_manager_->representative_points_.size(),
            elements_->viewpoint_manager_->viewpoints_attached_frontiers_.size(),
            planner_->tour_points_.size(), planner_->max_gain_);
        control_planner_interface::ExplorerPlannerResult result;''')
    edit(cpp,'        control_planner_interface::PlannerMsgs msg;', '''        // No completion before the first real planning update. The upstream
        // helper existed but was never scheduled by this locked source version.
        if (!preprocess_inited_) {
            planner_->planner_mutex_.unlock();
            elements_->elements_update_mutex_.unlock();
            elements_->map_2d_manager_->map_2d_update_mutex_.unlock();
            elements_->frontier_map_->map_mutex_.unlock();
            return;
        }
        control_planner_interface::PlannerMsgs msg;''')
    header='include/preprocess/viewpoint_manager.h'
    edit(header,'#include <utils/viewpoint.h>','#include <utils/viewpoint.h>\n#include <utils/benchmark_sensor_model.hpp>')
    edit(header,'        double viewpoint_gain_thre_;', '''        double viewpoint_gain_thre_;
        bool benchmark_sensor_model_ = false;
        fael_benchmark::SensorModel benchmark_sensor_;''')
    view='src/preprocess/viewpoint_manager.cpp'
    edit(view,'        getParamsFromRos();', '''        getParamsFromRos();
        nh_private_.param("BenchmarkSensor/enabled",benchmark_sensor_model_,false);
        nh_private_.param("BenchmarkSensor/mount_x",benchmark_sensor_.mount_x,.15);
        nh_private_.param("BenchmarkSensor/mount_y",benchmark_sensor_.mount_y,0.);
        nh_private_.param("BenchmarkSensor/mount_roll",benchmark_sensor_.roll,0.);
        nh_private_.param("BenchmarkSensor/mount_pitch",benchmark_sensor_.pitch,.7853981633974483);
        nh_private_.param("BenchmarkSensor/mount_yaw",benchmark_sensor_.yaw,0.);
        nh_private_.param("BenchmarkSensor/min_range",benchmark_sensor_.minimum,.7);
        nh_private_.param("BenchmarkSensor/max_range",benchmark_sensor_.maximum,4.);
        nh_private_.param("BenchmarkSensor/elevation_min",benchmark_sensor_.elevation_min,-.122173);
        nh_private_.param("BenchmarkSensor/elevation_max",benchmark_sensor_.elevation_max,.907571);
        nh_private_.param("BenchmarkSensor/horizontal_half_angle",benchmark_sensor_.horizontal_half_angle,3.141592653589793);''')
    edit(view,'                    distance = frontier_coord.distanceXY(sensor_point);', '''                    const double heading = std::atan2(point.y()-current_position_.y(),
                                                       point.x()-current_position_.x());
                    if (benchmark_sensor_model_) {
                        const auto origin=benchmark_sensor_.origin({point.x(),point.y(),point.z()},heading);
                        sensor_point.x()=origin[0];sensor_point.y()=origin[1];sensor_point.z()=origin[2];
                    }
                    distance = frontier_coord.distanceXY(sensor_point);''')
    edit(view,'                        fabs(frontier_coord.z() - sensor_point.z()) / distance < tan(M_PI * 15 / 180) &&', '''                        (benchmark_sensor_model_ ? benchmark_sensor_.visible(
                            {sensor_point.x(),sensor_point.y(),sensor_point.z()},
                            {frontier_coord.x(),frontier_coord.y(),frontier_coord.z()},heading) :
                            fabs(frontier_coord.z()-sensor_point.z())/distance < tan(M_PI*15/180)) &&''')
    name='include/utils/benchmark_sensor_model.hpp'
    changed[name]=''
    (target/name).write_bytes((base/'fael_sensor_model.hpp').read_bytes())
    diff=''
    for name,before in changed.items():
        diff+=''.join(difflib.unified_diff(before.splitlines(True),(target/name).read_text().splitlines(True),
            fromfile='a/planner/'+name,tofile='b/planner/'+name))
    (base/'fael_interface.patch').write_text(diff)
    manifest=dict(upstream_commit=locked,patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),
        scope='connect_native_completion_and_configurable_physical_lidar_FOV',
        native_planner_unchanged=False,
        changed_logic='Viewpoint visibility uses actual mount/FOV/range; defaults to upstream gate when disabled. Native occupancy, roadmap, scoring and tour solver retained.',
        files={name:hashlib.sha256((target/name).read_bytes()).hexdigest()
            for name in changed})
    (target.parent/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))


if __name__=='__main__':main()
