"""Reporting invariants: partial floors, censoring, duplicates and return."""
from copy import deepcopy
import unittest

from legbot_exploration.raem_comparison import summarize_raem, trial_row


def trial(method='ours', index=1, elapsed=100., volume=10., stage='preexperiment'):
    common = dict(elapsed_sim_seconds=elapsed, path_length_xy_m=elapsed/2,
        physically_visited_floors=['floor_1'], floor_coverage_ratio={'floor_1': .98,'floor_2': .1})
    voxel = dict(elapsed_sim_seconds=elapsed, occupied_volume_m3=volume,
        sensor_stamp=elapsed+20, boundary_stamp=elapsed+20, coverage_ratio=.4, sensor_window_valid=True)
    return dict(finalized=True, settlement_state='complete', termination='baseline_native_finish',
        metadata=dict(method=method, run_id=f'{method}-{index}', trial_id=index, world_sha256='world',
            reference_sha256='reference', common_assets_sha256='assets', measurement_schema='public',
            source_sha256='frozen-'+method, config_sha256='configuration', comparison_protocol_sha256=method,
            comparison_protocol=dict(quantification={'schema':'raem_style_v1'}, quantification_method=method,
                quantification_batch_id='fixture', experiment_stage=stage, world='building.sdf',
                repetitions=3, native_return_supported=method in ('ours','TARE'),
                success_coverage_ratio=.95, floors=[dict(name='floor_1'),dict(name='floor_2')])),
        comparison_conditions=dict(valid=True), comparison_metrics=dict(started=True,measurement_valid=True,
            exploration_phase=common, **{k:v for k,v in common.items() if k!='physically_visited_floors'},
            returned_home=False, return_attempted=False,
            floors=[dict(name='floor_1',visited=True,coverage_ratio=.98),dict(name='floor_2',visited=False,coverage_ratio=.1)],
            curve=[dict(sim_seconds=0,path_length_xy_m=0),dict(sim_seconds=50,path_length_xy_m=25),
                   dict(sim_seconds=elapsed,path_length_xy_m=elapsed/2)]),
        voxel_metrics=dict(measurement_valid=True,exploration_phase=voxel,**voxel,
            strict_task_success=False, curve=[dict(sensor_stamp=20,occupied_volume_m3=1.,coverage_ratio=.1),
                dict(sensor_stamp=70,occupied_volume_m3=volume/2,coverage_ratio=.2),
                dict(sensor_stamp=elapsed+20,occupied_volume_m3=volume,coverage_ratio=.4),
                dict(sensor_stamp=elapsed+25,occupied_volume_m3=volume*2,coverage_ratio=.9)]))


class RaemComparisonTest(unittest.TestCase):
    def test_partial_floor_and_failed_return_remain_in_table(self):
        r=summarize_raem([trial('TARE')])['tables'][0]
        self.assertEqual(r['valid_trials'],1)
        self.assertEqual(r['floor_success_counts'],{'floor_1':1,'floor_2':0})
        self.assertEqual(r['return_success_count'],0)
        self.assertEqual(r['return_denominator'],1)
        self.assertFalse(r['formal_comparison_eligible'])

    def test_no_return_implementation_is_not_zero_percent(self):
        r=summarize_raem([trial('FAEL')])['tables'][0]
        self.assertIsNone(r['return_success_count'])
        self.assertIsNone(r['return_denominator'])

    def test_return_attempt_required_even_if_initial_pose_is_home(self):
        r=trial('TARE');r['comparison_metrics']['returned_home']=True
        self.assertFalse(trial_row(r)['independent_return_success'])
        r['comparison_metrics']['return_attempted']=True
        self.assertTrue(trial_row(r)['independent_return_success'])

    def test_timeout_preserves_endpoint_without_completion_time(self):
        r=trial('TARE');r['termination']='time_limit'
        r['comparison_metrics']['exploration_phase']=None;r['voxel_metrics']['exploration_phase']=None
        row=trial_row(r)
        self.assertTrue(row['valid']);self.assertFalse(row['native_exploration_finished'])
        self.assertIsNone(row['exploration_time_s']);self.assertEqual(row['observed_time_s'],100.)
        self.assertEqual(row['occupied_volume_m3'],10.)

    def test_invalid_measurements_are_listed_but_excluded(self):
        r=trial();r['voxel_metrics']['measurement_valid']=False
        out=summarize_raem([r])
        self.assertEqual(out['tables'][0]['valid_trials'],0)
        self.assertIn('invalid_voxel_measurement',out['trials'][0]['invalid_reasons'])

    def test_duplicate_valid_outcomes_are_ambiguous(self):
        r=trial();s=deepcopy(r);s['metadata']['run_id']='second'
        out=summarize_raem([r,s]);self.assertEqual(out['tables'][0]['valid_trials'],0)

    def test_nearest_mean_not_best_and_one_common_denominator(self):
        rows=[trial(index=1,elapsed=80,volume=10),trial(index=2,elapsed=100,volume=20),
              trial(index=3,elapsed=150,volume=30),trial('FAEL',elapsed=100,volume=40)]
        out=summarize_raem(rows)
        ours=next(t for t in out['tables'] if t['method']=='ours')
        self.assertEqual(ours['representative_run_id'],'ours-2')
        self.assertTrue(all(t['relative_coverage_reference_volume_m3']==20 for t in out['tables']))
        curves=[c for c in out['representative_curves'] if c['method']=='FAEL']
        self.assertEqual(curves[-1]['relative_occupied_coverage'],2.)
        self.assertLessEqual(max(c['elapsed_sim_seconds'] for c in curves),100.)
        self.assertEqual(curves[-1]['actual_xy_distance_m'],50.)

    def test_missing_reference_never_normalizes_with_a_baseline_or_timeout(self):
        out=summarize_raem([trial('FAEL')])
        self.assertTrue(all(c['relative_occupied_coverage'] is None for c in out['representative_curves']))

    def test_scenes_and_native_versions_never_pool(self):
        r=trial(index=2);r['metadata']['comparison_protocol']['world']='another.sdf'
        s=trial(index=3);s['metadata']['source_sha256']='changed'
        self.assertEqual(len(summarize_raem([trial(),r,s])['tables']),3)

    def test_late_boundary_and_manual_interruption_are_not_ranked(self):
        r=trial();r['voxel_metrics']['exploration_phase']['sensor_window_valid']=False
        self.assertFalse(trial_row(r)['valid'])
        r=trial();r['termination']='interrupted'
        self.assertFalse(trial_row(r)['valid'])

    def test_preexperiment_never_becomes_formal_even_when_successful(self):
        out=summarize_raem([trial(index=i) for i in (1,2,3)])
        self.assertFalse(out['tables'][0]['formal_comparison_eligible'])

    def test_wrong_home_is_configuration_failure_not_algorithm_failure(self):
        r=trial();r['metadata']['comparison_protocol'].update(return_home=True,spawn_ground=[-11.,6.,0.])
        r['runtime_parameters']={'/legbot_explorer':{'mission_home':[-6.75,9.6,0.]}}
        row=trial_row(r)
        self.assertFalse(row['valid'])
        self.assertIn('return_target_differs_from_protocol_spawn',row['invalid_reasons'])

    def test_missing_phase_snapshot_cannot_borrow_return_measurement(self):
        r=trial();r['voxel_metrics']['exploration_phase']=None
        self.assertFalse(trial_row(r)['valid'])


if __name__=='__main__':unittest.main()
