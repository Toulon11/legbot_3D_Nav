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
