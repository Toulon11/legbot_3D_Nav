#!/usr/bin/env python3
"""Preserve native FAEL core; wire its existing completion/diagnostics only."""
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
    diff=''
    for name,before in changed.items():
        diff+=''.join(difflib.unified_diff(before.splitlines(True),(target/name).read_text().splitlines(True),
            fromfile='a/planner/'+name,tofile='b/planner/'+name))
    (base/'fael_interface.patch').write_text(diff)
    manifest=dict(upstream_commit=locked,patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),
        scope='native_core_v1_existing_completion_and_diagnostics_only',
        native_core_unchanged=True, native_source_unchanged=False,
        changed_logic='Only existing status publication, iteration identity and diagnostics; candidate sensor model, map, roadmap, score and tour solver match upstream.',
        files={name:hashlib.sha256((target/name).read_bytes()).hexdigest()
            for name in changed})
    (target.parent/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))


if __name__=='__main__':main()
