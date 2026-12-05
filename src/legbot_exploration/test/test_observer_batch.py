"""Cross-cluster prefilters must preserve scalar admission and task ordering."""
from dataclasses import replace
import importlib.util
import math
import unittest
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation

from legbot_exploration.fixed_layer_map import FixedLayerMap, MapSettings
from legbot_exploration.batch_compute import BatchCompute


def mapping(mode='cpu', resolution=.1):
    s=MapSettings(compute_backend=mode,resolution=resolution,maturity_min_points=1,
        robot_radius=.1,safety_margin=0.,traversability_kernel_size=3,inflation_kernel_size=1,
        floor_observer_batch_enabled=True,gpu_min_observer_pairs=1)
    m=FixedLayerMap(s)
    m.integrate([(x*resolution,y*resolution,z) for x in range(-20,21) for y in range(-20,21)
                 for z in (0.,2.8)],sensor_origin=(0.,0.,.32))
    m.build()
    return m


class ObserverBatchCpuTest(unittest.TestCase):
    def test_paired_view_math_matches_individual_views(self):
        batch=BatchCompute(MapSettings(compute_backend='cpu'))
        rng=np.random.default_rng(4)
        origins=rng.uniform(-2.,2.,(4,3));matrices=Rotation.random(4,random_state=rng).as_matrix()
        targets=rng.uniform(-3.,3.,(17,3));rows=rng.integers(0,4,len(targets),dtype=np.int32)
        mask,edge=batch.paired_fields(origins,matrices,targets,rows,.15)
        for n,(target,row) in enumerate(zip(targets,rows)):
            expected,near=batch.field_of_view(origins[row:row+1],matrices[row:row+1],target[None],.15)
            self.assertEqual(mask[n],expected[0,0]);self.assertEqual(edge[n],near[0])

    def test_small_cpu_batches_do_not_prime_or_change_admission(self):
        m=mapping();engine=m.frontier_index.observation_model.pose_search
        targets=np.array([(.5,y,0.) for y in (-.3,0.,.3)])
        engine.prime_observers([[(np.array((-.7,0.,.32)),targets)]],.15)
        self.assertFalse(engine.observer_batch_stats['prepared'])
        self.assertFalse(engine._observer_fields)

    def test_invalid_batch_limits_are_rejected(self):
        for kwargs in (dict(gpu_min_observer_pairs=0),dict(floor_observer_batch_poses=0),
                       dict(floor_observer_batch_clusters=9),dict(floor_observer_batch_budget_fraction=.9)):
            with self.assertRaises(ValueError):MapSettings(**kwargs)

    def test_preparation_budget_expired_does_not_issue_device_work(self):
        m=mapping();engine=m.frontier_index.observation_model.pose_search
        with patch.object(m.compute,'paired_fields',side_effect=AssertionError('deadline ignored')):
            engine.prime_observers([[(np.array((-.7,0.,.32)),np.zeros((100,3)))]],.15,deadline=0.)
        self.assertFalse(engine.observer_batch_stats['prepared'])


class ObserverBatchCudaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if importlib.util.find_spec('cupy') is None:raise unittest.SkipTest('CuPy unavailable')
        import cupy as cp
        try:
            if cp.cuda.runtime.getDeviceCount()<1:raise unittest.SkipTest('CUDA device unavailable')
        except cp.cuda.runtime.CUDARuntimeError as error:
            if error.status in (35,100,803):raise unittest.SkipTest(str(error))
            raise
        cls.compute=BatchCompute(MapSettings(compute_backend='cuda'))

    def test_ragged_cuda_view_pairs_equal_cpu_and_keep_edges(self):
        rng=np.random.default_rng(3)
        origins=rng.uniform(-1.,1.,(16,3));matrices=Rotation.random(16,random_state=rng).as_matrix()
        targets=rng.uniform(-3.,3.,(20000,3));rows=rng.integers(0,16,len(targets),dtype=np.int32)
        for cpu,gpu in zip(BatchCompute(MapSettings(compute_backend='cpu')).paired_fields(
                origins,matrices,targets,rows,.15),self.compute.paired_fields(origins,matrices,targets,rows,.15)):
            np.testing.assert_array_equal(cpu,gpu)
        settings=self.compute.settings
        targets=np.array([[settings.ground_lidar_min_range+.15,0.,0.],
                          [(settings.ground_lidar_max_range-.15)*math.cos(settings.ground_lidar_elevation_min),0.,
                           (settings.ground_lidar_max_range-.15)*math.sin(settings.ground_lidar_elevation_min)]])
        _,edge=self.compute.paired_fields(np.zeros((1,3)),np.eye(3)[None],targets,np.zeros(2,np.int32),.15)
        self.assertTrue(edge.all())

    def test_shared_obstacle_upload_matches_scalar_ray_policy(self):
        m=mapping('cuda');model=m.frontier_index.observation_model
        m.integrate([(0.,y*.1,z*.1) for y in range(-6,7) for z in range(16)]);m.build()
        rng=np.random.default_rng(6);origins=rng.uniform(-1.5,1.5,(500,3));origins[:,2]=.7
        targets=rng.uniform(-1.5,1.5,(500,3));targets[:,2]=0.
        dependencies={}
        actual=m.compute.paired_occlusion(origins,targets,np.ones(500,bool),model,dependencies)
        expected=np.array([not model.ray_blocked(a,b) for a,b in zip(origins,targets)])
        np.testing.assert_array_equal(actual,expected)
        self.assertTrue(dependencies)
        self.assertTrue(all(model.ray_evidence(key)==value for key,value in dependencies.items()))

    def test_full_public_admission_matches_and_map_changes_invalidate_prefilter(self):
        for resolution in (.1,.2):
            m=mapping('cuda',resolution);engine=m.frontier_index.observation_model.pose_search
            targets=np.array([(.4,y,0.) for y in np.arange(-.6,.61,.1)])
            poses=[np.array((-.8,y,.32)) for y in (-.3,0.,.3)]
            def query():
                return [engine.observation_poses(p,(0.,0.,0.),targets,stances=[(p,0,True)],
                        tolerance=.15,diagnostics=True) for p in poses]
            expected=query();engine._cache.clear();engine.model.visibility_cache.clear()
            engine.prime_observers([[(p,targets) for p in poses]],.15)
            self.assertTrue(engine.observer_batch_stats['prepared'])
            with patch.object(engine,'_arrival_area',wraps=engine._arrival_area) as final_safety:
                actual=query()
            self.assertTrue(final_safety.called)
            for before,after in zip(expected,actual):
                self.assertEqual(before['poses'],after['poses'])
                self.assertEqual(before['rejections'],after['rejections'])
            generation=engine._observer_stamp
            m.integrate([(0.,0.,z*.1) for z in range(16)]);m.build()
            self.assertNotEqual(generation,engine._observer_generation())
            invalidated=query();engine._observer_fields={};uncached=query()
            for a,b in zip(invalidated,uncached):self.assertEqual(a['poses'],b['poses'])

    def test_real_frontier_query_prefetch_matches_cpu_cluster_and_pose_selection(self):
        def query(mode):
            s=MapSettings(compute_backend='cpu',resolution=.2,maturity_min_points=1,
                robot_radius=.1,safety_margin=0.,traversability_kernel_size=3,inflation_kernel_size=1,
                floor_observation_band_search=True,floor_observer_batch_enabled=True,
                gpu_min_observer_pairs=1,gpu_min_observer_ray_pairs=1,
                floor_observer_batch_budget_fraction=.5,floor_direction_search_timeout=4.)
            m=FixedLayerMap(s)
            holes={(x,y) for x in (-5,5) for center in (-5,5) for y in range(center-2,center+3)}
            m.integrate([(x*.2,y*.2,z) for x in range(-16,17) for y in range(-16,17)
                         if (x,y) not in holes for z in (0.,2.8)],sensor_origin=(0.,0.,.32))
            m.build()
            m.settings=replace(m.settings,compute_backend=mode);m.compute=BatchCompute(m.settings)
            index=m.frontier_index;engine=index.observation_model.pose_search
            excluded=set();selected=[]
            for _ in range(3):
                result=index.query((0.,0.,0.),floor=(0.,.08),minimum_distance=0.,query_budget=0.,
                    excluded_clusters=excluded,
                    floor_selection=(engine.observation_poses,engine._arrival_geometry,.15,4.,4.,.2))
                selected.append([(row['id'],row['cells'],row['observations'],row.get('observation_yaws'),
                                  row.get('floor_failure')) for row in result['clusters']])
                excluded.update(row['id'] for row in result['clusters'] if row['observations'])
            return selected,result,m.compute.report()
        expected,_,_=query('cpu');actual,result,compute=query('cuda')
        self.assertEqual(expected,actual)
        self.assertTrue(result['observer_batch']['prepared'])
        self.assertGreaterEqual(result['observer_batch']['jobs'],1)
        self.assertGreater(compute['totals']['observer_fields']['cuda_calls'],0)

    def test_pool_reuses_valid_numeric_fields_without_reissuing_gpu_work(self):
        m=mapping('cuda');engine=m.frontier_index.observation_model.pose_search
        jobs=[(np.array((-.8,0.,.32)),np.array([(.4,y,0.) for y in (-.4,0.,.4)]))]
        engine.pool_observers(1,jobs,.15)
        count=m.compute.report()['totals']['observer_fields']['calls']
        with patch.object(m.compute,'paired_fields',side_effect=AssertionError('recomputed valid pool')):
            engine.pool_observers(1,jobs,.15)
        self.assertTrue(engine.observer_batch_stats['reused'])
        self.assertEqual(m.compute.report()['totals']['observer_fields']['calls'],count)
        m.integrate([(1.5,1.5,0.)]);m.build()
        engine.pool_observers(1,jobs,.15)
        self.assertGreater(m.compute.report()['totals']['observer_fields']['calls'],count)

    def test_pool_eviction_bounds_numeric_cache_to_configured_clusters(self):
        m=mapping('cuda');m.settings=replace(m.settings,floor_observer_batch_clusters=2)
        engine=m.frontier_index.observation_model.pose_search
        for cluster in range(4):
            job=[(np.array((-.8,cluster*.1,.32)),np.array([(.4,y,0.) for y in (-.4,0.,.4)]))]
            engine.pool_observers(cluster,job,.15)
            if cluster==1:self.assertEqual(engine.observer_batch_stats['jobs'],2)
        self.assertEqual(len(engine._observer_jobs),2)
        self.assertLessEqual(len(engine._observer_fields),2)

    def test_finished_scalar_poses_are_removed_from_cross_cluster_device_queue(self):
        m=mapping('cuda');engine=m.frontier_index.observation_model.pose_search
        targets=np.array([(.4,0.,0.)])
        jobs=[(np.array((-.8,y,.32)),targets) for y in (0.,.2)]
        engine.pool_observers(1,jobs,.15)
        engine.retire_observer_jobs(1,{(-.8,0.,0.)})
        self.assertEqual(len(engine._observer_jobs[1]),1)
        engine.retire_observer_jobs(1,{(-.8,.2,0.)})
        self.assertNotIn(1,engine._observer_jobs)


if __name__=='__main__':unittest.main()
