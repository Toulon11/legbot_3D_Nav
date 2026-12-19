"""Inspect configuration propagation without starting ROS nodes or simulation."""
import copy
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from legbot_exploration.comparison_metrics import load_protocol,parameter_audit,protocol_digest

ROOT=Path(__file__).resolve().parents[1]


def module(name,bringup=False):
    root=ROOT.parent/'legbot_bringup' if bringup else ROOT
    if (bringup and (name.startswith('scan') or name=='pct_cross_floor_demo.launch.py')) or not bringup and name in ('paper_benchmark.launch.py','online_scan.launch.py'):
        root=ROOT.parent/'legbot_scan_bringup'
    elif bringup and name=='ego.launch.py':
        root=ROOT.parent/'legbot_ego_bringup'
    elif name=='exploration_flat_demo.launch.py':
        root=ROOT.parent/'legbot_scan_bringup';name='scan_flat_exploration.launch.py'
    return runpy.run_path(str(root/'launch'/name))


def context(mod,arguments):
    c=LaunchContext();c.launch_configurations.update(arguments)
    for action in mod['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(c)
    return c


def arguments(include,c):
    return {key:perform_substitutions(c,normalize_to_list_of_substitutions(value)) for key,value in include.launch_arguments}


def included(actions,suffix):
    for action in actions:
        if isinstance(action,TimerAction):
            try:return included(action.actions,suffix)
            except LookupError:pass
        if isinstance(action,IncludeLaunchDescription):
            source=action.launch_description_source
            path=perform_substitutions(LaunchContext(),source._LaunchDescriptionSource__location)
            if path.endswith(suffix):return action
    raise LookupError(suffix)


class BenchmarkConfigurationTest(unittest.TestCase):
    def test_ego_protocol_target_height_and_home_reach_controller_through_all_launches(self):
        paper=runpy.run_path(str(ROOT.parent/'legbot_ego_bringup/launch/ego_exploration.launch.py'))
        original=load_protocol(ROOT.parent/'legbot_ego_bringup/config/paper_benchmark.json')
        for height in (0.,2.75):
            p=copy.deepcopy(original);p.update(floors=[dict(name='configured',height=height)],target_floor='configured')
            p['spawn_ground']=[-11.,6.,height]
            with tempfile.TemporaryDirectory() as tmp:
                f=Path(tmp)/'p.json';f.write_text(json.dumps(p));c=context(paper,dict(protocol_file=str(f)))
                args=arguments(paper['navigation'](c,str(f),p,1,{})[0],c)
                cross=module('cross_layer_test.launch.py');c=context(cross,args)
                args=arguments(included(cross['generate_launch_description']().entities,'multi_layer_exploration_demo.launch.py'),c)
                multi=module('multi_layer_exploration_demo.launch.py');c=context(multi,args)
                args=arguments(included(multi['generate_launch_description']().entities,'exploration_demo.launch.py'),c)
                demo=module('exploration_demo.launch.py');c=context(demo,args)
                args=arguments(included(demo['setup'](c),'exploration.launch.py'),c)
                explore=module('exploration.launch.py');c=context(explore,args)
                nodes=[a for a in explore['setup'](c) if isinstance(a,Node)]
                overlay=evaluate_parameters(c,nodes[-1]._Node__parameters)[-1]
                try:
                    scoped=yaml.safe_load(Path(overlay).read_text())
                    self.assertEqual(scoped['/legbot_explorer']['ros__parameters']['mission_target_height'],height)
                    self.assertEqual(scoped['/legbot_explorer']['ros__parameters']['mission_home'],p['spawn_ground'])
                finally:Path(overlay).unlink(missing_ok=True)

    def test_trial_id_comes_from_config_and_cli_override_is_optional(self):
        p=load_protocol(ROOT.parent/'legbot_scan_bringup/config/paper_benchmark.json');p['trial_id']=2
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'protocol.json';path.write_text(json.dumps(p))
            paper=module('paper_benchmark.launch.py')
            for override,expected in [({},'2'),({'trial_id':'3'},'3')]:
                c=context(paper,dict(protocol_file=str(path),**override))
                self.assertEqual(arguments(paper['setup'](c)[0],c)['metrics_trial_id'],expected)
        self.assertEqual(protocol_digest(p),protocol_digest(dict(p,trial_id=3)))
        self.assertNotEqual(protocol_digest(p),protocol_digest(dict(p,scan_max_vel=.7)))

    def test_modified_protocol_reaches_recorder_map_scan_and_mission(self):
        p=load_protocol(ROOT.parent/'legbot_scan_bringup/config/paper_benchmark.json')
        p.update(map_resolution=.30,scan_map_resolution=.12,metric_resolution=.25,scan_max_vel=.70,scan_max_acc=.22,
                 scan_robot_radius=.41,robot_reference_height=.36,return_home=False,
                 spawn_ground=[-6.0,9.0,0.],spawn_yaw=-1.,spawn_body_z=.55,
                 map_traversability_kernel_size=3,map_inflation_kernel_size=5,
                 floors=[dict(name='lower',height=0.),dict(name='upper',height=2.)],target_floor='upper')
        with tempfile.TemporaryDirectory() as tmp:
            f=Path(tmp)/'protocol.json';f.write_text(json.dumps(p))
            paper=module('paper_benchmark.launch.py');c=context(paper,{'protocol_file':str(f)})
            inc=paper['setup'](c)[0];args=arguments(inc,c)
            cross=module('cross_layer_test.launch.py');c=context(cross,args)
            inc=included(cross['generate_launch_description']().entities,'multi_layer_exploration_demo.launch.py');args=arguments(inc,c)
            multi=module('multi_layer_exploration_demo.launch.py');c=context(multi,args)
            inc=included(multi['generate_launch_description']().entities,'exploration_demo.launch.py');args=arguments(inc,c)
            demo=module('exploration_demo.launch.py');c=context(demo,args);actions=demo['setup'](c)
            record=next(a for a in actions if isinstance(a,Node))
            params=evaluate_parameters(c,record._Node__parameters)[-1]
            self.assertEqual(params['metric_resolution'],.25)
            self.assertEqual(params['robot_reference_height'],.36)
            self.assertEqual(params['spawn_ground'],(-6.,9.,0.))
            self.assertEqual(json.loads(params['floor_definitions_json']),p['floors'])
            self.assertEqual(params['target_floor'],'upper')
            sim=arguments(included(actions,'simulation.launch.py'),c)
            self.assertEqual(float(sim['x']),-6.);self.assertEqual(float(sim['z']),.55)
            self.assertEqual(float(sim['command_max_vx']),.7)
            simulation=module('simulation.launch.py',bringup=True);simc=context(simulation,sim)
            simnodes=[a for a in simulation['setup'](simc) if isinstance(a,Node)]
            actuator=next(a for a in simnodes if a.node_executable=='go2_command_adapter')
            final=evaluate_parameters(simc,actuator._Node__parameters)[-1]
            self.assertEqual(final['max_vx'],.7)
            self.assertEqual(final['max_vy'],p.get('scan_max_lateral_vel',p['scan_max_vel']))
            self.assertEqual(final['max_yaw_rate'],p.get('scan_max_yaw_rate',1.0))
            scan_args=arguments(included(actions,'scan.launch.py'),c)
            scan=module('scan.launch.py',bringup=True);sc=context(scan,scan_args)
            nodes=[a for a in scan['generate_launch_description']().entities if isinstance(a,Node)]
            planner=evaluate_parameters(sc,nodes[0]._Node__parameters)[-1]
            adapter=evaluate_parameters(sc,nodes[1]._Node__parameters)[-1]
            self.assertNotIn('grid_map.predict_occlusion',planner)
            self.assertNotIn('grid_map.require_free_evidence',planner)
            self.assertEqual(adapter['max_vy'],final['max_vy'])
            self.assertEqual(adapter['max_vyaw'],final['max_yaw_rate'])
            self.assertEqual(planner['manager.max_vel'],.7)
            self.assertEqual(planner['optimization.max_vel'],.7)
            self.assertEqual(planner['grid_map.resolution'],.12)
            self.assertEqual(adapter['max_vx'],.7)
            explore_args=arguments(included(actions,'exploration.launch.py'),c)
            explore=module('exploration.launch.py');ec=context(explore,explore_args)
            nodes=[a for a in explore['setup'](ec) if isinstance(a,Node)]
            overlay=evaluate_parameters(ec,nodes[-1]._Node__parameters)[-1]
            try:
                self.assert_ros_parameter_file(overlay)
                scoped=yaml.safe_load(Path(overlay).read_text())
                for name in ('/legbot_explorer','/online_layer_map'):
                    v=scoped[name]['ros__parameters']
                    self.assertEqual(v['xy_resolution'],.3)
                    self.assertEqual(v['robot_reference_height'],.36)
                    self.assertEqual(v['robot_radius'],.41)
                    self.assertFalse(v['mission_return_home'])
                    self.assertEqual(v['pct_inflation_kernel_size'],5)
            finally:Path(overlay).unlink(missing_ok=True)

    def test_ordinary_launch_does_not_shadow_mapping_yaml_with_defaults(self):
        mod=module('exploration.launch.py');c=context(mod,{'layer_map_in_process':'true'})
        node=next(a for a in mod['setup'](c) if isinstance(a,Node))
        overlay=evaluate_parameters(c,node._Node__parameters)[-1]
        try:
            self.assert_ros_parameter_file(overlay)
            v=yaml.safe_load(Path(overlay).read_text())['/online_layer_map']['ros__parameters']
            self.assertNotIn('xy_resolution',v);self.assertNotIn('pct_traversability_kernel_size',v)
        finally:Path(overlay).unlink(missing_ok=True)

    def assert_ros_parameter_file(self,path):
        # PyYAML accepts aliases; ROS's native parser does not. Exercise rcl
        # argument parsing without creating nodes, publishers or robot actions.
        script='import rclpy,sys; rclpy.init(args=["--ros-args","--params-file",sys.argv[1]]); rclpy.shutdown()'
        result=subprocess.run([sys.executable,'-c',script,str(path)],capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_nested_shared_values_do_not_emit_ros_unsupported_aliases(self):
        mod=module('exploration.launch.py')
        shared=dict(numbers=[.1,.2],enabled=True)
        text=yaml.dump({'/a':{'ros__parameters':shared},'/b':{'ros__parameters':shared}},Dumper=mod['RosParameterDumper'])
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'shared.yaml';path.write_text(text)
            self.assert_ros_parameter_file(path)

    def test_scan_launch_defaults_follow_yaml(self):
        mod=module('scan.launch.py',bringup=True)
        real_open=open
        def configured(path,*args,**kwargs):
            if str(path).endswith('/config/scan.yaml'):
                import io
                with real_open(path) as handle:p=yaml.safe_load(handle)
                v=p['scan_planner_node']['ros__parameters']
                v.update({'manager.max_vel':.83,'manager.max_acc':.27,'grid_map.resolution':.24})
                return io.StringIO(yaml.safe_dump(p))
            return real_open(path,*args,**kwargs)
        with patch('builtins.open',side_effect=configured):c=context(mod,{})
        self.assertEqual(float(c.launch_configurations['max_vel']),.83)
        self.assertEqual(float(c.launch_configurations['max_acc']),.27)
        self.assertEqual(float(c.launch_configurations['map_resolution']),.24)

    def test_legacy_entry_keeps_original_yaml_and_execution_profile(self):
        demo=module('exploration_demo.launch.py');c=context(demo,{})
        actions=demo['setup'](c)
        args=arguments(included(actions,'scan.launch.py'),c)
        self.assertEqual(c.launch_configurations['scan_execution_profile'],'legacy')
        native=module('scan.launch.py',bringup=True);nc=context(native,args)
        self.assertEqual(float(nc.launch_configurations['map_resolution']),.1)
        self.assertEqual(c.launch_configurations['scan_map_resolution'],'')

    def test_initialization_limits_use_config_and_allow_execution_config_override(self):
        mod=module('scan.launch.py',bringup=True)
        def planner_parameters(c):
            node=next(a for a in mod['generate_launch_description']().entities if isinstance(a,Node))
            result={}
            for layer in evaluate_parameters(c,node._Node__parameters):
                if isinstance(layer,dict):result.update(layer)
                else:
                    data=yaml.safe_load(Path(layer).read_text())
                    result.update(data.get('scan_planner_node',{}).get('ros__parameters',{}))
            return result
        c=context(mod,{})
        params=planner_parameters(c)
        self.assertEqual(params['manager.initialization_max_iterations'],32)
        self.assertEqual(params['manager.initialization_max_samples'],4096)
        self.assertEqual(params['manager.initialization_timeout'],.05)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'execution.yaml'
            path.write_text(yaml.safe_dump({'scan_planner_node':{'ros__parameters':{
                'manager.initialization_max_iterations':64,'manager.initialization_timeout':.2}}}))
            c=context(mod,{'execution_config':str(path)})
            params=planner_parameters(c)
            self.assertEqual(params['manager.initialization_max_iterations'],64)
            self.assertEqual(params['manager.initialization_timeout'],.2)

    def test_adaptive_boundary_speed_comes_from_yaml_and_accepts_launch_override(self):
        mod=module('scan.launch.py',bringup=True)
        real_open=open
        def configured(path,*args,**kwargs):
            if str(path).endswith('/config/go2_execution.yaml'):
                import io
                with real_open(path) as handle:p=yaml.safe_load(handle)
                p['scan_go2_cmd_adapter']['ros__parameters']['arrival_boundary_speed']=.12
                return io.StringIO(yaml.safe_dump(p))
            return real_open(path,*args,**kwargs)
        with patch('builtins.open',side_effect=configured):
            for extra,expected in (({},.12),({'arrival_boundary_speed':'.08'},.08)):
                c=context(mod,dict(finish_dist='.21',**extra))
                nodes=[a for a in mod['generate_launch_description']().entities if isinstance(a,Node)]
                planner=evaluate_parameters(c,nodes[0]._Node__parameters)[-1]
                adapter=evaluate_parameters(c,nodes[1]._Node__parameters)[-1]
                self.assertEqual(adapter['arrival_boundary_speed'],expected)
                self.assertEqual(adapter['finish_dist'],.21)
                self.assertEqual(planner['fsm.finish_dist'],.21)

    def test_normal_stop_parameters_and_shared_acceleration_are_forwarded(self):
        mod=module('scan.launch.py',bringup=True)
        c=context(mod,dict(normal_stop_deceleration='.18',normal_stop_stable_seconds='.35',
                           normal_stop_timeout='4.5',max_acc='.12'))
        nodes=[a for a in mod['generate_launch_description']().entities if isinstance(a,Node)]
        planner=evaluate_parameters(c,nodes[0]._Node__parameters)[-1]
        adapter=evaluate_parameters(c,nodes[1]._Node__parameters)[-1]
        self.assertEqual(adapter['normal_stop_deceleration'],.18)
        self.assertEqual(adapter['normal_stop_stable_seconds'],.35)
        self.assertEqual(adapter['normal_stop_timeout'],4.5)
        self.assertEqual(adapter['manager.max_acc'],.12)
        self.assertEqual(planner['manager.max_acc'],.12)

    def test_unified_motion_parameters_are_configurable(self):
        mod=module('scan.launch.py',bringup=True)
        c=context(mod,dict(cmd_jerk_limit='.65',cmd_yaw_jerk_limit='2.5',
                           reference_lead_distance='.42',progress_timeout='3.0',
                           progress_max_retries='3',terminal_brake_margin_ratio='.7'))
        nodes=[a for a in mod['generate_launch_description']().entities if isinstance(a,Node)]
        adapter=evaluate_parameters(c,nodes[1]._Node__parameters)[-1]
        for name,expected in dict(cmd_jerk_limit=.65,cmd_yaw_jerk_limit=2.5,
                                  reference_lead_distance=.42,progress_timeout=3.,
                                  progress_max_retries=3,terminal_brake_margin_ratio=.7).items():
            self.assertEqual(adapter[name],expected)


    def test_scan_is_the_only_public_task_gateway_in_official_launch(self):
        mod=module('scan.launch.py',bringup=True);c=context(mod,{})
        nodes=[a for a in mod['generate_launch_description']().entities if isinstance(a,Node)]
        planner=evaluate_parameters(c,nodes[0]._Node__parameters)[-1]
        self.assertTrue(planner['hierarchical_execution'])
        remaps={perform_substitutions(c,a):perform_substitutions(c,b)
                for a,b in nodes[1]._Node__remappings}
        for name in mod['EXECUTOR_TOPICS']:
            self.assertEqual(remaps['/scan/'+name],'/scan/executor/'+name)
        self.assertEqual(remaps['/initial_path'],'/scan/executor/unused_initial_path')
        self.assertEqual(remaps['/cmd_vel'],'/cmd_vel')

    def test_independent_resolution_is_validated_and_older_protocols_keep_their_values(self):
        p=load_protocol(ROOT.parent/'legbot_scan_bringup/config/paper_benchmark.json')
        self.assertEqual(p['scan_map_resolution'],.1)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'protocol.json'
            for bad in (0.,-.1,float('nan'),True):
                p['scan_map_resolution']=bad;path.write_text(json.dumps(p))
                with self.assertRaisesRegex(ValueError,'scan_map_resolution'):load_protocol(path)
            p.pop('scan_map_resolution');p['map_resolution']=.23;path.write_text(json.dumps(p))
            self.assertEqual(load_protocol(path)['scan_map_resolution'],.23)

    def test_scan_resolution_does_not_follow_pct_grid(self):
        for mapping,local in ((.05,.1),(.2,.1),(.3,.15)):
            demo=module('exploration_demo.launch.py')
            c=context(demo,{'mapping_resolution':str(mapping),'scan_map_resolution':str(local)})
            args=arguments(included(demo['setup'](c),'scan.launch.py'),c)
            self.assertEqual(float(args['map_resolution']),local)
            self.assertEqual(float(c.launch_configurations['mapping_resolution']),mapping)



if __name__=='__main__':unittest.main()


def test_single_sensor_contract_propagates_through_all_entry_wrappers():
    paper=runpy.run_path(str(ROOT.parent/'legbot_ego_bringup/launch/ego_exploration.launch.py'))
    c=context(paper,{'protocol_file':str(ROOT.parent/'legbot_ego_bringup/config/paper_benchmark_single_lidar.json')})
    with patch('legbot_exploration.reference_preparation.prepare_actions',
               side_effect=lambda **kwargs:kwargs['on_ready'](dict(ground='/tmp/frozen_ground.npz',voxel='/tmp/frozen_voxel.npz'))) as build:
        args=arguments(paper['setup'](c)[0],c)
    from legbot_exploration.evaluation_runtime import evaluation_python
    from legbot_exploration.benchmark_metrics import default_result_root
    assert build.call_args.kwargs['cache']==default_result_root()/'.reference_cache'
    for name,next_file in (('cross_layer_test.launch.py','multi_layer_exploration_demo.launch.py'),
                           ('multi_layer_exploration_demo.launch.py','exploration_demo.launch.py')):
        mod=module(name);c=context(mod,args)
        args=arguments(included(mod['generate_launch_description']().entities,next_file),c)
    demo=module('exploration_demo.launch.py');c=context(demo,args);actions=demo['setup'](c)
    from legbot_exploration.evaluation_runtime import evaluation_python
    import shlex
    recorder=next(a for a in actions if isinstance(a,Node) and a.node_executable=='record_exploration_metrics')
    assert perform_substitutions(c,recorder.process_description.prefix)==shlex.quote(evaluation_python())
    simulation=arguments(included(actions,'simulation.launch.py'),c)
    profile=json.loads(simulation['sensor_profile_json'])
    assert simulation['enable_ground_lidar']=='false'
    assert float(simulation['localization_max_range'])==40.
    import math
    assert profile['mount_rpy'][1]==math.pi/4
    assert profile['max_range']==4.
    sim=module('simulation.launch.py',bringup=True);sc=context(sim,simulation)
    transforms=[a for a in sim['setup'](sc) if isinstance(a,Node) and a.node_executable=='cloud_transform']
    free=next(evaluate_parameters(sc,a._Node__parameters)[-1] for a in transforms
              if evaluate_parameters(sc,a._Node__parameters)[-1].get('publish_free_only'))
    assert free['input_topic']=='/livox/points_raw'
    assert free['output_topic']=='/slam/global_free_rays'
    assert free['pose_topic']=='/slam/free_ray_origin' and free['target_frame']=='map'
    assert free['lidar_max_range']==4.
    localization=next(evaluate_parameters(sc,a._Node__parameters)[-1] for a in transforms
                      if evaluate_parameters(sc,a._Node__parameters)[-1].get('filter_only'))
    assert localization['lidar_max_range']==40. and localization['lidar_min_range']==.7
    assert not any(evaluate_parameters(sc,a._Node__parameters)[-1].get('input_topic')==
                   '/ground_lidar/points_raw' for a in transforms)
    lio=arguments(included(actions,'fastlio.launch.py'),c)
    assert lio['input_cloud_topic']=='/livox/points_filtered' and lio['dense_publish']=='true'
    assert float(lio['observation_min_range'])==.7 and float(lio['observation_max_range'])==4.
    assert lio['alignment_mode']=='spawn_pose' and lio['alignment_wait_for_stand']=='true'
    assert lio['alignment_use_imu_gravity']=='true'
    control=arguments(included(actions,'go2_demo_control.launch.py'),c)
    assert control['odom_topic']=='/slam/startup_odometry_base'
    ego=arguments(included(actions,'ego_native.launch.py'),c)
    assert ego['support_cloud_topic']==''
    explore=module('exploration.launch.py');ec=context(explore,arguments(included(actions,'exploration.launch.py'),c))
    node=next(a for a in explore['setup'](ec) if isinstance(a,Node))
    overlay=evaluate_parameters(ec,node._Node__parameters)[-1]
    try:
        for name in ('/online_layer_map','/legbot_explorer'):
            v=yaml.safe_load(Path(overlay).read_text())[name]['ros__parameters']
            assert v['ground_lidar_pitch']==profile['mount_rpy'][1]
            assert v['ground_lidar_max_range']==4.
            assert v['planner_raw_occupancy_body_resolution']==.1
            if name=='/online_layer_map':
                assert v['free_ray_cloud_topic']=='/slam/global_free_rays'
                assert v['free_ray_origin_topic']=='/slam/free_ray_origin'
    finally:Path(overlay).unlink(missing_ok=True)


def test_default_gazebo_contract_keeps_physical_single_sensor_and_separate_fastlio_protocol():
    paper=runpy.run_path(str(ROOT.parent/'legbot_ego_bringup/launch/ego_exploration.launch.py'))
    config=ROOT.parent/'legbot_ego_bringup/config'
    p=load_protocol(config/'paper_benchmark.json')
    estimated=load_protocol(config/'paper_benchmark_fastlio.json')
    assert p['localization_source']=='gazebo' and estimated['localization_source']=='fastlio'
    assert p['protocol_id']!=estimated['protocol_id']
    assert p==load_protocol(config/'paper_benchmark_gazebo.json')
    assert p['map_resolution']==.2 and p['ego_map_resolution']==.1 and p['ego_max_vel']==1.
    assert not p['enable_ground_lidar'] and p['sensor_max_range']==4.
    assert p['execution_parameters']['/global_navigation_adapter']['source']=='gazebo'
    assert '/laser_mapping' not in p['runtime_parameter_nodes']
    c=context(paper,{'protocol_file':str(config/'paper_benchmark.json')})
    with patch('legbot_exploration.reference_preparation.prepare_actions',
               side_effect=lambda **kw:kw['on_ready'](dict(ground='/tmp/ground.npz',voxel='/tmp/voxel.npz'))):
        args=arguments(paper['setup'](c)[0],c)
    for name,next_file in (('cross_layer_test.launch.py','multi_layer_exploration_demo.launch.py'),
                           ('multi_layer_exploration_demo.launch.py','exploration_demo.launch.py')):
        mod=module(name);c=context(mod,args)
        args=arguments(included(mod['generate_launch_description']().entities,next_file),c)
    demo=module('exploration_demo.launch.py');c=context(demo,args);actions=demo['setup'](c)
    simulation=arguments(included(actions,'simulation.launch.py'),c)
    assert simulation['navigation_source']=='ground_truth'
    assert simulation['enable_ground_lidar']=='false' and simulation['publish_ground_truth']=='true'
    assert float(simulation['localization_max_range'])==4.
    sim=module('simulation.launch.py',bringup=True);sc=context(sim,simulation)
    adapter=next(a for a in sim['setup'](sc) if isinstance(a,Node) and
                 a.node_executable=='global_navigation_adapter')
    adapter_parameters=evaluate_parameters(sc,adapter._Node__parameters)[-1]
    assert adapter_parameters['source']=='gazebo'
    assert adapter_parameters['observation_min_range']==.7 and adapter_parameters['observation_max_range']==4.
    assert not any(isinstance(a,IncludeLaunchDescription) and 'fastlio.launch.py' in
        str(a.launch_description_source.location) for a in actions)
    control=arguments(included(actions,'go2_demo_control.launch.py'),c)
    assert control['odom_topic']=='/slam/global_odometry_base'


def test_dual_sensor_contract_restores_auxiliary_support_and_estimated_registration():
    paper=runpy.run_path(str(ROOT.parent/'legbot_ego_bringup/launch/ego_exploration.launch.py'))
    c=context(paper,{'protocol_file':str(ROOT.parent/'legbot_ego_bringup/config/paper_benchmark_dual_lidar.json')})
    with patch('legbot_exploration.reference_preparation.prepare_actions',
               side_effect=lambda **kwargs:kwargs['on_ready'](dict(ground='/tmp/frozen_ground.npz',voxel='/tmp/frozen_voxel.npz'))) as build:
        args=arguments(paper['setup'](c)[0],c)
    from legbot_exploration.evaluation_runtime import evaluation_python
    from legbot_exploration.benchmark_metrics import default_result_root
    assert build.call_args.kwargs['cache']==default_result_root()/'.reference_cache'
    for name,next_file in (('cross_layer_test.launch.py','multi_layer_exploration_demo.launch.py'),
                           ('multi_layer_exploration_demo.launch.py','exploration_demo.launch.py')):
        mod=module(name);c=context(mod,args)
        args=arguments(included(mod['generate_launch_description']().entities,next_file),c)
    demo=module('exploration_demo.launch.py');c=context(demo,args);actions=demo['setup'](c)
    from legbot_exploration.evaluation_runtime import evaluation_python
    import shlex
    recorder=next(a for a in actions if isinstance(a,Node) and a.node_executable=='record_exploration_metrics')
    assert perform_substitutions(c,recorder.process_description.prefix)==shlex.quote(evaluation_python())
    simulation=arguments(included(actions,'simulation.launch.py'),c)
    profile=json.loads(simulation['sensor_profile_json']);aux=profile['auxiliary']
    assert simulation['enable_ground_lidar']=='true'
    assert simulation['navigation_source']=='fastlio'
    assert aux['mount_rpy'][1]==.6108652381980153 and aux['max_range']==4.
    ego=arguments(included(actions,'ego_native.launch.py'),c)
    assert ego['support_cloud_topic']=='/ground_lidar/points_registered'
    sim=module('simulation.launch.py',bringup=True);sc=context(sim,simulation)
    nodes=[a for a in sim['setup'](sc) if isinstance(a,Node)]
    auxiliary=next(a for a in nodes if a.node_executable=='cloud_transform' and
        evaluate_parameters(sc,a._Node__parameters)[-1].get('input_topic')=='/ground_lidar/points_raw')
    params=evaluate_parameters(sc,auxiliary._Node__parameters)[-1]
    assert params['target_frame']=='map' and params['lidar_max_range']==4.
    # Runtime truth-registration node must not exist for navigation.
    assert not any(a.node_executable=='global_navigation_adapter' for a in nodes)
    from legbot_bringup.sensor_profile import observation_parameters
    assert observation_parameters(profile)['ground_lidar_pitch']==aux['mount_rpy'][1]
