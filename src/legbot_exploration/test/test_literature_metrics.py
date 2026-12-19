import math
import csv
import json
from pathlib import Path
import runpy
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
import unittest
import numpy as np
from legbot_exploration.literature_metrics import OccupiedHits,path_geometry,pct_summary
from legbot_exploration.benchmark_metrics import ExperimentMetrics
from legbot_exploration.paper_tables import export_tables


class LiteratureMetricsTest(unittest.TestCase):
    def test_success_interval_does_not_treat_no_trials_as_zero_percent(self):
        from legbot_exploration.comparison_summary import binomial_summary
        self.assertIsNone(binomial_summary(0,0)['rate'])
        self.assertIsNone(binomial_summary(0,0)['ci95'])
        a=binomial_summary(20,20);b=binomial_summary(0,20)
        self.assertAlmostEqual(a['ci95'][0],.83887484,places=7)
        self.assertAlmostEqual(a['ci95'][1],1.)
        self.assertAlmostEqual(b['ci95'][0],0.)
        self.assertAlmostEqual(b['ci95'][1],1-a['ci95'][0])
        self.assertEqual(binomial_summary(10,20)['rate'],.5)
    def test_strict_mission_cannot_borrow_return_coverage(self):
        from legbot_exploration.literature_metrics import mission_outcomes
        protocol=dict(floors=[dict(name='floor_1'),dict(name='floor_2')],success_coverage_ratio=.95,return_home=True)
        common=dict(finalized=True,measurement_valid=True,return_attempted=True,returned_home=True,
            exploration_phase=dict(physically_visited_floors=['floor_1','floor_2'],
                floor_coverage_ratio=dict(floor_1=.98,floor_2=.96)))
        voxel=dict(measurement_valid=True,coverage_ratio=.99,
            exploration_phase=dict(coverage_ratio=.90,sensor_window_valid=True))
        r=mission_outcomes(common,voxel,protocol)
        self.assertTrue(r['return_success']);self.assertFalse(r['exploration_3d_success'])
        self.assertFalse(r['strict_task_success'])
        voxel['exploration_phase']['coverage_ratio']=.96
        self.assertTrue(mission_outcomes(common,voxel,protocol)['strict_task_success'])
        common['exploration_phase']['floor_coverage_ratio']['floor_2']=.90
        r=mission_outcomes(common,voxel,protocol)
        self.assertTrue(r['exploration_3d_success']);self.assertFalse(r['strict_task_success'])

    def test_return_and_phase_floor_visits_are_separate(self):
        from legbot_exploration.literature_metrics import mission_outcomes
        p=dict(floors=[dict(name='floor_1'),dict(name='floor_2')],success_coverage_ratio=.95,return_home=True)
        c=dict(finalized=True,measurement_valid=True,return_attempted=True,returned_home=True,
            exploration_phase=dict(physically_visited_floors=['floor_1'],floor_coverage_ratio=dict(floor_1=1.,floor_2=1.)))
        v=dict(measurement_valid=True,exploration_phase=dict(coverage_ratio=1.,sensor_window_valid=True))
        r=mission_outcomes(c,v,p)
        self.assertTrue(r['return_success']);self.assertFalse(r['strict_task_success'])
        self.assertFalse(r['per_floor_exploration_success']['floor_2'])
        c['return_attempted']=False
        self.assertFalse(mission_outcomes(c,v,p)['return_success'])
        c['finalized']=False
        self.assertIsNone(mission_outcomes(c,v,p)['strict_task_success'])

    def test_invalid_or_missing_phase_never_passes(self):
        from legbot_exploration.literature_metrics import mission_outcomes
        p=dict(floors=[dict(name='floor_1')],success_coverage_ratio=.95,return_home=False)
        c=dict(finalized=True,measurement_valid=True,exploration_phase=dict(
            physically_visited_floors=['floor_1'],floor_coverage_ratio=dict(floor_1=1.)))
        v=dict(measurement_valid=True,exploration_phase=dict(coverage_ratio=1.,sensor_window_valid=True))
        self.assertTrue(mission_outcomes(c,v,p)['strict_task_success'])
        v['exploration_phase']['sensor_window_valid']=False
        self.assertFalse(mission_outcomes(c,v,p)['strict_task_success'])
        v.pop('exploration_phase')
        self.assertFalse(mission_outcomes(c,v,p)['strict_task_success'])

    def test_occupied_union_is_unique_and_handles_negative_coordinates(self):
        hits=OccupiedHits(.2)
        hits.observe([[.01,0,0],[.19,0,0],[-.01,0,0],[float('nan'),0,0]])
        hits.observe([[.01,0,0]])
        self.assertEqual(len(hits.keys),2)
        self.assertAlmostEqual(hits.volume,.016)

    def test_line_and_duplicates(self):
        g=path_geometry([[0,0,0],[0,0,0],[1,0,0],[3,0,0]])
        self.assertEqual(g['length_xyz_m'],3.)
        self.assertEqual(g['mean_curvature_m_inv'],0.)
        self.assertIsNone(path_geometry([[0,0,0]])['mean_curvature_m_inv'])

    def test_circle_has_inverse_radius_curvature(self):
        a=np.linspace(0,math.pi,501)
        g=path_geometry(np.column_stack([2*np.cos(a),2*np.sin(a),np.zeros(len(a))]))
        self.assertAlmostEqual(g['length_xyz_m'],2*math.pi,places=4)
        self.assertAlmostEqual(g['mean_curvature_m_inv'],.5,places=3)

    def test_failure_and_partial_remain_in_denominator(self):
        events=[dict(planner='layer',usable=True,partial=False,planning_ms=10.,
                    route_xyz=[[0,0,0],[1,0,0]],backend={'anchor_search':{'attempts':[
                        {'search_ms':2.,'search_nodes':3},{'search_ms':3.,'search_nodes':4}]}}),
                dict(planner='layer',usable=True,partial=True,planning_ms=20.),
                dict(planner='layer',usable=False,reason='pct_planning_timeout',planning_ms=30.),
                dict(planner='scan_direct',usable=True,planning_ms=1.)]
        r=pct_summary(events)
        self.assertEqual(r['requests'],3)
        self.assertEqual(r['complete_success_rate'],1/3)
        self.assertEqual(r['query_total_ms']['mean'],20.)
        self.assertEqual(r['search_only_ms']['mean'],5.)
        self.assertEqual(r['native_discovered_nodes']['mean'],7.)
        self.assertEqual(r['complete_path_length_xyz_m']['mean'],1.)
        self.assertEqual(r['partial_usable'],1)
        self.assertIsNone(r['trajectory_optimization_ms'])

    def test_planning_duplicates_compute_geometry_once_and_keep_failure(self):
        m=ExperimentMetrics()
        event=dict(goal_id=1,attempt_id=1,planner='layer',usable=True,
            planning_ms=5.,route_xyz=[[0,0,0],[1,0,0],[2,0,0]])
        with patch('legbot_exploration.literature_metrics.path_geometry',wraps=path_geometry) as calculate:
            m.planning_result(event);m.planning_result(event)
            pct_summary(m.plans.values());pct_summary(m.plans.values())
            self.assertEqual(calculate.call_count,1)
        self.assertNotIn('route_xyz',next(iter(m.plans.values())))
        self.assertEqual(pct_summary(m.plans.values())['complete_path_length_xyz_m']['mean'],2.)

    def test_csv_does_not_hide_invalid_or_incomplete_trials(self):
        with tempfile.TemporaryDirectory() as root:
            export_tables([dict(metadata={'run_id':'bad','trial_id':1},finalized=False,
                comparison_conditions={'valid':False},comparison_metrics={'success':False,
                'measurement_valid':False,'occupied_hit_volume_m3':.1,
                'curve':[dict(sim_seconds=1.,occupied_hit_volume_m3=.1,floor_coverage_ratio={'floor_2':.5})]},
                pct_planning_metrics={'requests_detail':[dict(reason='timeout',complete=False)]})],root)
            def read(name):
                with (Path(root)/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
            self.assertEqual(read('paper_trials.csv')[0]['conditions_valid'],'False')
            self.assertEqual(read('paper_curves.csv')[0]['floor_2_coverage_ratio'],'0.5')
            self.assertEqual(read('pct_requests.csv')[0]['reason'],'timeout')

    def test_csv_keeps_native_return_and_phase_floor_results(self):
        with tempfile.TemporaryDirectory() as root:
            export_tables([dict(metadata={'comparison_protocol':{'native_return_supported':False}},finalized=True,
                comparison_metrics=dict(return_attempted=False,floors=[dict(name='floor_1',visited=True)],
                    exploration_phase=dict(physically_visited_floors=['floor_1'],floor_coverage_ratio={'floor_1':.9})),
                voxel_metrics=dict(strict_task_success=False,per_floor_exploration_success={'floor_1':False}))],root)
            with (Path(root)/'paper_trials.csv').open(encoding='utf-8-sig') as f:row=next(csv.DictReader(f))
            self.assertEqual(row['native_return_supported'],'False')
            self.assertEqual(row['return_attempted'],'False')
            self.assertEqual(row['floor_1_exploration_coverage_ratio'],'0.9')
            self.assertEqual(row['floor_1_exploration_visited'],'True')
            self.assertEqual(row['floor_1_exploration_success'],'False')

    def test_fixed_query_benchmark_preserves_failures_excludes_warmup(self):
        from legbot_exploration.fixed_layer_map import MapSettings
        script=Path(__file__).resolve().parents[3]/'tools/benchmark_pct_routes.py'
        benchmark=runpy.run_path(str(script))
        class Adapter:
            def __init__(self,root):self.map=SimpleNamespace(compute=SimpleNamespace(report=lambda:{'cuda_ready':False}))
            def configure(self,settings):self.map.settings=MapSettings(**settings)
            def integrate(self,*args,**kwargs):pass
            def prepare(self,*args):pass
            def plan_navigation(self,buffer,version,start,target,options):
                assert not options['allow_partial']
                return ('ok',[start,target],{}) if target[0]>0 else ('pct_route_disconnected',[],{})
        data=dict(settings={'resolution':.2,'compute_backend':'cpu'},queries=[
            dict(id='success',start=[0,0,.32],target=[1,0,.32]),
            dict(id='blocked',start=[0,0,.32],target=[-1,0,.32])])
        with patch('legbot_exploration.online_pct.OnlinePct',Adapter):
            r=benchmark['run'](data,np.zeros((1,3),np.float32),np.array([0,1]),None,'unused',2,1,0)
        self.assertEqual(r['planning']['requests'],4)
        self.assertEqual(r['planning']['complete_success_rate'],.5)
        self.assertEqual(r['warmup_queries'],2)
        self.assertEqual(len(r['query_order']),6)

    def test_fixed_query_dataset_rejects_broken_frames(self):
        benchmark=runpy.run_path(str(Path(__file__).resolve().parents[3]/'tools/benchmark_pct_routes.py'))
        with tempfile.TemporaryDirectory() as root:
            root=Path(root)
            data=dict(schema_version=1,points_file='cloud.npz',settings={'resolution':.2},
                queries=[dict(id='a',start=[0,0,.32],target=[1,0,.32])])
            file=root/'dataset.json';file.write_text(json.dumps(data))
            np.savez(root/'cloud.npz',points=np.zeros((2,3)),frame_offsets=[0,2])
            self.assertEqual(len(benchmark['load_dataset'](file)[2]),2)
            np.savez(root/'cloud.npz',points=np.zeros((2,3)),frame_offsets=[0,1])
            with self.assertRaises(ValueError):benchmark['load_dataset'](file)

    def test_summary_separates_evaluator_versions_and_keeps_failures(self):
        from legbot_exploration.comparison_summary import summarize_common
        def trial(number,success,schema='v1'):
            return dict(metadata=dict(trial_id=number,measurement_schema=schema,
                comparison_protocol={'success_coverage_ratio':.95}),finalized=True,
                comparison_conditions={'valid':True},comparison_metrics=dict(started=True,measurement_valid=True,
                    success=success,floors=[],occupied_hit_volume_m3=2.,
                    exploration_phase=dict(elapsed_sim_seconds=3.)))
        rows=summarize_common([trial(1,True),trial(2,False),trial(3,True,'v2')])
        self.assertEqual(len(rows),2)
        first=next(r for r in rows if r['measurement_schema']=='v1')
        self.assertEqual(first['valid_trials'],2)
        self.assertEqual(first['success_rate'],.5)
        self.assertEqual(first['per_run_metrics']['occupied_hit_volume_m3']['mean'],2.)
        self.assertEqual(first['exploration_phase_per_run']['elapsed_sim_seconds']['mean'],3.)

    def test_interface_validation_is_visible_but_never_ranked(self):
        from legbot_exploration.comparison_summary import summarize_common
        def trial(stage,number,success):
            return dict(metadata=dict(trial_id=number,comparison_protocol_sha256=stage,
                comparison_protocol=dict(experiment_stage=stage,success_coverage_ratio=.95)),
                finalized=True,comparison_conditions={'valid':True},
                comparison_metrics=dict(started=True,measurement_valid=True,
                    success=success,floors=[],path_length_xy_m=10.))
        rows=summarize_common([trial('interface_validation',1,True),
            trial('pipeline_validation',1,True),trial('preexperiment',1,True),
            trial('formal',1,True),trial('formal',2,False)])
        diagnostic=next(r for r in rows if r['experiment_stage']=='interface_validation')
        formal=next(r for r in rows if r['experiment_stage']=='formal')
        self.assertEqual(diagnostic['finished_runs'],1)
        self.assertEqual(diagnostic['interface_validation_finished_runs'],1)
        self.assertEqual(diagnostic['valid_trials'],0)
        self.assertIsNone(diagnostic['success_rate'])
        self.assertIsNone(diagnostic['per_run_metrics']['path_length_xy_m']['mean'])
        self.assertEqual(formal['valid_trials'],2)
        self.assertEqual(formal['success_rate'],.5) # Retain real algorithm failures.
        for stage in ('pipeline_validation','preexperiment'):
            row=next(r for r in rows if r['experiment_stage']==stage)
            self.assertEqual(row['valid_trials'],0)
            self.assertFalse(row['formal_comparison_eligible'])
        self.assertTrue(formal['formal_comparison_eligible'])

    def test_only_invalid_measurement_can_be_replaced_without_cherry_picking(self):
        from legbot_exploration.comparison_summary import summarize_common
        def trial(number,valid,success):
            return dict(metadata=dict(trial_id=number,comparison_protocol=dict(
                experiment_stage='formal',success_coverage_ratio=.95)),finalized=True,
                comparison_conditions={'valid':True},comparison_metrics=dict(
                    started=True,measurement_valid=valid,success=success,floors=[]))
        result=summarize_common([trial(1,False,False),trial(1,True,True),
            trial(2,True,False),trial(2,True,True)])[0]
        self.assertEqual(result['valid_trials'],1)
        self.assertEqual(result['duplicate_trial_ids'],[1,2])
        self.assertEqual(result['ambiguous_valid_trial_ids'],[2])
        self.assertEqual(result['invalid_or_duplicate_finished_runs'],3)


if __name__=='__main__':unittest.main()
