"""Resolve launch actions and final node parameters without starting a robot."""
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest.mock import patch
import yaml
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from test_benchmark_configuration import module, context, arguments, included
from legbot_exploration.local_backend_limits import load_speed_limits
from legbot_exploration.comparison_metrics import load_protocol,parameter_audit

ROOT=Path(__file__).resolve().parents[2]
EGO=ROOT/'legbot_ego_bringup'
SCAN=ROOT/'legbot_bringup/config/scan.yaml'
NATIVE=EGO/'config/native.yaml'


def ego_module(name):
    return runpy.run_path(str(EGO/'launch'/name))


def exploration_actions(overrides):
    cross=module('cross_layer_test.launch.py');c=context(cross,overrides)
    inc=included(cross['generate_launch_description']().entities,'multi_layer_exploration_demo.launch.py')
    multi=module('multi_layer_exploration_demo.launch.py');c=context(multi,arguments(inc,c))
    inc=included(multi['generate_launch_description']().entities,'exploration_demo.launch.py')
    demo=module('exploration_demo.launch.py');c=context(demo,arguments(inc,c))
    return c,demo['setup'](c)


class BackendSpeedIsolationTest(unittest.TestCase):
    def assert_bottom(self,actions,c,expected):
        sim=module('simulation.launch.py',bringup=True)
        sc=context(sim,arguments(included(actions,'simulation.launch.py'),c))
        nodes=[n for n in sim['setup'](sc) if isinstance(n,Node)]
        node=next(n for n in nodes if n.node_executable=='go2_command_adapter')
        params=evaluate_parameters(sc,node._Node__parameters)[-1]
        for key,value in zip(('max_vx','max_vy','max_yaw_rate'),expected):
            self.assertEqual(params[key],value)

    def test_ego_full_chain_reuses_original_launch_and_ignores_scan_overrides(self):
        requested=dict(ego_max_vel='.81',ego_max_acc='.37',ego_max_vy='.29',ego_max_yaw_rate='.63')
        # Invalid parameters on an unused backend must not affect admission.
        c,actions=exploration_actions(dict(local_backend='ego',scan_max_vel='nan',
            scan_max_acc='-1',scan_max_vy='99',scan_max_yaw_rate='88',**requested))
        self.assert_bottom(actions,c,(.81,.29,.63))
        native=ego_module('ego_native.launch.py')
        nc=context(native,arguments(included(actions,'ego_native.launch.py'),c))
        native_actions=native['setup'](nc)
        self.assertCountEqual([n.node_executable for n in native_actions if isinstance(n,Node)],
                              ['ego_task_gateway','local_recovery_owner'])
        # The wrapper must include the original EGO launcher, not duplicate its nodes.
        original=module('ego.launch.py',bringup=True)
        oc=context(original,arguments(included(native_actions,'ego.launch.py'),nc))
        nodes=[n for n in original['generate_launch_description']().entities if isinstance(n,Node)]
        server=evaluate_parameters(oc,nodes[0]._Node__parameters)[-1]
        planner=evaluate_parameters(oc,nodes[1]._Node__parameters)[-1]
        self.assertEqual(server['traj_server.max_command_speed'],.81)
        for prefix in ('manager','optimization'):
            self.assertEqual(planner[prefix+'.max_vel'],.81)
            self.assertEqual(planner[prefix+'.max_acc'],.37)
        self.assertEqual(planner['bspline.limit_vel'],.81)
        self.assertEqual(planner['bspline.limit_acc'],.37)
        with self.assertRaises(LookupError):included(actions,'scan.launch.py')

    def test_scan_full_chain_ignores_ego_and_preserves_each_command_cap(self):
        c,actions=exploration_actions(dict(local_backend='scan',scan_max_vel='.71',
            scan_max_acc='.27',scan_max_vy='.19',scan_max_yaw_rate='.83',ego_max_vel='nan'))
        self.assert_bottom(actions,c,(.71,.19,.83))
        scan=module('scan.launch.py',bringup=True)
        sc=context(scan,arguments(included(actions,'scan.launch.py'),c))
        nodes=[n for n in scan['generate_launch_description']().entities if isinstance(n,Node)]
        planner=evaluate_parameters(sc,nodes[0]._Node__parameters)[-1]
        adapter=evaluate_parameters(sc,nodes[1]._Node__parameters)[-1]
        self.assertEqual(planner['manager.max_vel'],.71)
        self.assertEqual(planner['manager.max_acc'],.27)
        for key,value in [('max_vx',.71),('max_vy',.19),('max_vyaw',.83)]:self.assertEqual(adapter[key],value)
        with self.assertRaises(LookupError):included(actions,'ego_native.launch.py')

    def test_each_default_reads_only_selected_backend_yaml(self):
        for backend,path in [('ego',NATIVE),('scan',SCAN)]:
            expected=load_speed_limits(backend,{},path)
            c,actions=exploration_actions(dict(local_backend=backend))
            self.assert_bottom(actions,c,tuple(float(expected[k]) for k in ('max_vel','max_vy','max_yaw_rate')))
        changed=yaml.safe_load(NATIVE.read_text());changed['native'].update(max_vel=.91,max_acc=.43,max_vy=.31,max_yaw_rate=.73)
        with tempfile.TemporaryDirectory() as directory:
            file=Path(directory)/'native.yaml';file.write_text(yaml.safe_dump(changed))
            self.assertEqual(load_speed_limits('ego',dict(scan_max_vel='1.7'),file)['max_vel'],'0.91')
        for backend,path in [('ego',NATIVE),('scan',SCAN)]:
            for invalid in ('nan','inf','0','-1'):
                with self.assertRaises(ValueError):load_speed_limits(backend,{backend+'_max_acc':invalid},path)

    def test_ego_paper_entry_and_all_explicit_overrides(self):
        mod=ego_module('ego_exploration.launch.py')
        protocol=load_protocol(EGO/'config/paper_benchmark.json')
        self.assertEqual(protocol['ego_max_vel'],1.)
        self.assertEqual(protocol['map_resolution'],.2)
        self.assertFalse(any(k.startswith('scan_') for k in protocol))
        for supplied in ({},dict(max_vel='.82',max_acc='.34',max_vy='.26',max_yaw_rate='.62')):
            c=context(mod,supplied)
            args=arguments(mod['setup'](c)[0],c)
            self.assertNotIn('scan_max_vel',args)
            for key in ('max_vel','max_acc','max_vy','max_yaw_rate'):
                self.assertEqual(args['ego_'+key],supplied.get(key,str(protocol['ego_'+key])))
            self.assertEqual(args['metrics_resolution'],'0.2')
            self.assertEqual(args['mission_return_home'],'true')
            self.assertTrue(args['metrics_protocol_file'].endswith('legbot_ego_bringup/config/paper_benchmark.json'))
            ec,actions=exploration_actions(args)
            recorder=next(a for a in actions if isinstance(a,Node))
            recorded=evaluate_parameters(ec,recorder._Node__parameters)[-1]
            self.assertEqual(recorded['comparison_protocol_file'],args['metrics_protocol_file'])
            self.assertEqual(recorded['metric_resolution'],.2)
            self.assertEqual(recorded['method_label'],'legbot_online_pct_ego_native')
            self.assertEqual(args['mapping_resolution'],'0.2')
            limits=load_speed_limits('ego',args,NATIVE)
            self.assert_bottom(actions,ec,tuple(float(limits[k]) for k in ('max_vel','max_vy','max_yaw_rate')))

    def test_ego_paper_parameter_audit_checks_real_backend_and_mapping(self):
        p=load_protocol(EGO/'config/paper_benchmark.json')
        snapshots={
            '/ego_planner_node':{'manager.max_vel':1.,'optimization.max_vel':1.,'bspline.limit_vel':1.,
                'manager.max_acc':.5,'optimization.max_acc':.5,'bspline.limit_acc':.5,'grid_map.resolution':.1},
            '/traj_server':{'traj_server.max_command_speed':1.},
            '/go2_command_adapter':{'max_vx':1.,'max_vy':1.,'max_yaw_rate':1.},
            '/online_layer_map':{'xy_resolution':.2,'robot_radius':.35,'robot_reference_height':.32,
                'pct_traversability_kernel_size':5,'pct_inflation_kernel_size':7}}
        for node,parameters in p['execution_parameters'].items():
            snapshots.setdefault(node,{}).update(parameters)
        self.assertTrue(parameter_audit(p,snapshots,'legbot_online_pct_ego_native')['valid'])
        snapshots['/ego_planner_node']['manager.max_vel']=.5
        audit=parameter_audit(p,snapshots,'legbot_online_pct_ego_native')
        self.assertFalse(audit['valid']);self.assertEqual(len(audit['mismatches']),1)
        self.assertFalse(audit['missing_nodes'])
        snapshots['/ego_planner_node']['manager.max_vel']=1.
        snapshots['/legbot_explorer']['reference_geometry_optimization']=True
        audit=parameter_audit(p,snapshots,'legbot_online_pct_ego_native')
        self.assertFalse(audit['valid'])
        self.assertEqual(audit['mismatches'][0]['parameter'],'reference_geometry_optimization')
        snapshots['/legbot_explorer']['reference_geometry_optimization']=False
        snapshots['/legbot_explorer']['pct_distance_band_first_acceptable']=False
        audit=parameter_audit(p,snapshots,'legbot_online_pct_ego_native')
        self.assertFalse(audit['valid'])
        self.assertEqual(audit['mismatches'][0]['parameter'],'pct_distance_band_first_acceptable')

    def test_standalone_ego_demo_uses_same_independent_caps(self):
        mod=ego_module('ego_native_demo.launch.py');c=context(mod,dict(max_vel='.9',max_vy='.33',max_yaw_rate='.77'))
        self.assert_bottom(mod['setup'](c),c,(.9,.33,.77))

    def test_ego_launch_never_reads_scan_configuration(self):
        mod=module('exploration_demo.launch.py');c=context(mod,dict(local_backend='ego',mapping_resolution='.2'))
        real_open=open
        def guarded(path,*args,**kwargs):
            if str(path).endswith('/scan.yaml'):raise AssertionError('EGO read SCAN config')
            return real_open(path,*args,**kwargs)
        with patch('builtins.open',side_effect=guarded):mod['setup'](c)


if __name__=='__main__':unittest.main()
