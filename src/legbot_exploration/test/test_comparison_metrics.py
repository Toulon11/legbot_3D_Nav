"""Common evaluation must not borrow algorithm maps or count partial success."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from legbot_exploration.comparison_metrics import ComparisonTrial, SensorPairs, load_protocol, digest, protocol_digest, parameter_audit
from legbot_exploration.benchmark_metrics import ExperimentMetrics, ResultWriter

PROTOCOL=Path(__file__).resolve().parents[2]/'legbot_scan_bringup/config/paper_benchmark.json'


class ComparisonTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.p=load_protocol(PROTOCOL)
        self.ref=Path(self.tmp.name)/'ref.npz'
        self.xyz=np.asarray([[x,0.,f['height']] for f in self.p['floors'] for x in (0.,.2)])
        np.savez(self.ref,xyz=self.xyz,resolution=.2)
        self.trial=ComparisonTrial(self.p,self.ref)

    def test_parameters_are_explicit_and_bad_ranges_fail(self):
        self.assertEqual(self.p['metric_resolution'],.2);self.assertEqual(self.p['map_resolution'],.2)
        self.assertEqual(self.p['scan_map_resolution'],.1)
        self.assertEqual(self.p['scan_max_vel'],.5)
        p=copy.deepcopy(self.p);p['sensor_min_range']=p['sensor_max_range']
        f=Path(self.tmp.name)/'bad.json';f.write_text(json.dumps(p))
        with self.assertRaises(ValueError):load_protocol(f)

    def test_repetitions_and_paired_seeds_do_not_split_condition_groups(self):
        p=copy.deepcopy(self.p);q=copy.deepcopy(self.p)
        p.update(trial_id=1,random_seed=17,random_seed_schedule=[17,23])
        q.update(trial_id=2,random_seed=23,random_seed_schedule=[17,23])
        self.assertEqual(protocol_digest(p),protocol_digest(q))
        q['sensor_max_range']+=1
        self.assertNotEqual(protocol_digest(p),protocol_digest(q))

    def test_parameter_audit_keeps_pct_and_scan_resolution_independent(self):
        p=self.p
        snapshots={
            '/scan_planner_node':{'manager.max_vel':p['scan_max_vel'],'grid_map.require_free_evidence':p.get('scan_require_free_evidence',False),'grid_map.predict_occlusion':p.get('scan_predict_occlusion',False),
                'optimization.max_vel':p['scan_max_vel'],'manager.max_acc':p['scan_max_acc'],
                'optimization.max_acc':p['scan_max_acc'],'grid_map.resolution':.1,
                'grid_map.double_cylinder_radius':p['scan_robot_radius']},
            '/scan_go2_cmd_adapter':{'max_vx':p['scan_max_vel'],'max_vy':p.get('scan_max_lateral_vel',p['scan_max_vel']),'max_vyaw':p.get('scan_max_yaw_rate',1.0)},
            '/go2_command_adapter':{'max_vx':p['scan_max_vel'],'max_vy':p.get('scan_max_lateral_vel',p['scan_max_vel']),'max_yaw_rate':p.get('scan_max_yaw_rate',1.0)},
            '/online_layer_map':{'xy_resolution':.2,'robot_radius':p['scan_robot_radius'],
                'robot_reference_height':p['robot_reference_height'],
                'pct_traversability_kernel_size':p['map_traversability_kernel_size'],
                'pct_inflation_kernel_size':p['map_inflation_kernel_size']}}
        for field in ('terminal_stand_parameters','execution_parameters'):
            for node,values in p.get(field,{}).items():snapshots.setdefault(node,{}).update(values)
        self.assertTrue(parameter_audit(p,snapshots,'legbot_online_pct')['valid'])
        snapshots['/scan_go2_cmd_adapter']['navigation_activation_required']=False
        self.assertFalse(parameter_audit(p,snapshots,'legbot_online_pct')['valid'])
        snapshots['/scan_go2_cmd_adapter']['navigation_activation_required']=True
        snapshots['/scan_planner_node']['grid_map.resolution']=.2
        result=parameter_audit(p,snapshots,'legbot_online_pct')
        self.assertFalse(result['valid']);self.assertTrue(result['mismatches'])

    def test_hits_need_correct_height_range_and_start(self):
        t=self.trial;t.observe('main',1,self.xyz,[0,0,1],1)
        self.assertFalse(t.coverage.seen.any())
        t.start(2,10)
        t.observe('main',1,self.xyz,[0,0,1],2);self.assertFalse(t.coverage.seen.any())
        t.observe('main',3,[[0,0,.1],[.2,0,0],[0,0,1.46],[0,0,2.96]],[0,0,0],3)
        self.assertEqual(t.coverage.seen.tolist(),[False,False,True,False,True,False,False,False])
        t.observe('ground',4,self.xyz,[0,0,100],4)
        self.assertEqual(t.coverage.seen.sum(),2)

    def test_occupied_volume_uses_only_matched_poststart_inrange_hits(self):
        t=self.trial
        t.observe('main',1,[[1,0,0]],[0,0,0],1)
        self.assertEqual(t.occupied_hits.volume,0.)
        t.start(2,2)
        for name in ('main','ground'):
            t.observe(name,3,[[1.01,0,0],[1.02,0,0],[10,0,0],[.01,0,0]],[0,0,0],3)
        t.finish(4,4)
        r=t.summary()
        self.assertEqual(r['occupied_hit_voxels'],1)
        self.assertAlmostEqual(r['occupied_hit_volume_m3'],.008)
        self.assertAlmostEqual(r['occupied_hit_efficiency_m3_per_sim_s'],.004)
        self.assertEqual(r['curve'][-1]['occupied_hit_volume_m3'],r['occupied_hit_volume_m3'])
        self.assertIsNone(r['raem_reference_coverage_ratio'])

    def test_nearest_surface_match_is_identical_to_scalar(self):
        from legbot_exploration.benchmark_metrics import SurfaceCoverage
        rng=np.random.default_rng(7)
        points=np.tile(self.xyz,(20,1))+rng.normal(0,.025,(160,3))
        scalar=SurfaceCoverage(.2,.05,self.ref);scalar.observe(points)
        self.trial.start(0,0)
        self.trial.observe('main',1,points,[-1,0,1],1)
        np.testing.assert_array_equal(self.trial.coverage.seen,scalar.seen)
        self.trial.observe('main',2,[[100,100,2],[float('nan'),0,0]],[0,0,1],2)
        np.testing.assert_array_equal(self.trial.coverage.seen,scalar.seen)

    def test_exact_sensor_pairing_does_not_cross_sensors_or_timestamps(self):
        result=[];pairs=SensorPairs(self.p['sensors'],2,lambda *args:result.append(args))
        pairs.put('main',0,10,'cloud');pairs.put('ground',1,10,'wrong-origin')
        pairs.put('main',1,11,'wrong-stamp');self.assertFalse(result)
        pairs.put('main',1,10,'correct-origin')
        self.assertEqual(result[0][2:],('cloud','correct-origin'))
        pairs.put('main',0,10,'duplicate');self.assertEqual(len(result),1)
        for i in range(4):pairs.put('ground',0,20+i,'unpaired')
        self.assertGreater(pairs.summary()['ground_unpaired_cloud'],0)

    def test_all_floor_visit_and_stationary_return_are_independent(self):
        t=self.trial;t.start(0,0)
        t.observe('main',1,self.xyz,[-1,0,1],1)
        t.observe('ground',1,self.xyz,[-1,0,1],1)
        for i,floor in enumerate(self.p['floors']):t.odometry([0,0,floor['height']+.32],i+1,i+1)
        home=np.asarray(self.p['spawn_ground'])+[0,0,.32]
        t.mark_return_start(6)
        t.odometry(home,6,6,speed=.2);self.assertFalse(t.home)
        for i in (7,8,9):t.odometry(home,i,i,speed=0,angular_speed=0)
        self.assertTrue(t.home);t.finish(9,9)
        self.assertTrue(t.summary()['success']);self.assertEqual(t.summary()['elapsed_sim_seconds'],9)
        self.assertEqual(t.summary()['coverage_threshold_sim_seconds']['0.95'],1)

    def test_return_does_not_require_visiting_every_floor(self):
        t=self.trial;t.start(0,0)
        t.odometry([0,0,.32],.1,.1)
        home=np.asarray(self.p['spawn_ground'])+[0,0,.32]
        for i in (1,2,3):t.odometry(home,i,i,speed=0,angular_speed=0)
        self.assertFalse(t.home,'initial stationary spawn is not a return attempt')
        t.mark_return_start(4)
        for i in (4,5,6,7):t.odometry(home,i,i,speed=0,angular_speed=0)
        self.assertTrue(t.home)
        t.finish(7,7);r=t.summary()
        self.assertTrue(r['return_attempted'])
        self.assertEqual(sum(f['visited'] for f in r['floors']),1)
        self.assertFalse(r['success'],'return alone cannot imply complete exploration')

    def test_missing_sensor_or_clock_reset_invalidates_measurement(self):
        t=self.trial;t.start(5,5);t.observe('main',6,self.xyz,[-1,0,1],6)
        t.sample(6,6);t.sample(0,7);t.finish(1,8)
        r=t.summary();self.assertFalse(r['measurement_valid']);self.assertFalse(r['success'])
        self.assertEqual(r['data_quality']['clock_reset'],1)

    def test_exploration_window_excludes_return_and_does_not_imply_success(self):
        t=self.trial;t.start(0,0)
        t.observe('main',1,[[1,0,0]],[0,0,0],1)
        t.odometry([0,0,.32],1,1)
        t.mark_exploration_end(2,2,'controller_begin_return')
        before=dict(t.exploration_phase)
        t.observe('main',3,[[2,0,0]],[0,0,0],3)
        t.odometry([.2,0,.32],3,3)
        t.mark_exploration_end(4,4,'controller_complete')
        t.finish(5,5)
        self.assertEqual(t.exploration_phase,before)
        self.assertEqual(t.summary()['exploration_phase']['elapsed_sim_seconds'],2)
        self.assertEqual(t.summary()['elapsed_sim_seconds'],5)
        self.assertGreater(t.summary()['occupied_hit_volume_m3'],before['occupied_hit_volume_m3'])
        self.assertFalse(t.summary()['success'])

    def test_path_ignores_jitter_and_jumps_but_counts_motion(self):
        t=self.trial;t.start(0,0)
        for i,x in enumerate((0,.005,.1,.2,40,.3)):
            t.odometry([x,0,.32],i*.1,i*.1)
        self.assertAlmostEqual(t.path_xy,.2);self.assertEqual(t.quality['position_jump'],2)

    def test_result_keeps_protocol_hardware_curve_and_diagnostics(self):
        t=self.trial;t.start(0,0);t.observe('main',1,self.xyz,[-1,0,1],1);t.finish(2,2)
        model=ExperimentMetrics();model.start(0,0);model.finish('manual_finish',2,2)
        writer=ResultWriter(self.tmp.name,dict(comparison_protocol=self.p,comparison_protocol_sha256=digest(self.p),
            platform='fixture',config_snapshot={'test':'value'}))
        result=writer.snapshot(model.summary(),dict(comparison_metrics=t.summary(),runtime_parameters={'/test':{'r':.2}},resources={'rss':1},pct_planning_metrics={'requests':0}))
        self.assertEqual(result['metadata']['platform'],'fixture')
        self.assertEqual(result['comparison_metrics']['curve'][-1]['sim_seconds'],2)
        self.assertEqual(result['runtime_parameters']['/test']['r'],.2)
        self.assertEqual(result['diagnostics']['resources']['rss'],1)
        self.assertEqual(result['pct_planning_metrics']['requests'],0)


if __name__=='__main__':unittest.main()
