"""Current interval semantics: compare CUDA batches against the native CPU map."""
from dataclasses import replace
import importlib.util
import unittest
import threading
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from legbot_exploration.fixed_layer_map import MapSettings, CELL_DTYPE
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.batch_compute import BatchCompute, _Device


class BatchCpuTest(unittest.TestCase):
    def test_close_waits_for_existing_warmup_without_starting_another(self):
        entered=threading.Event();release=threading.Event();closed=threading.Event()
        def pending():
            entered.set();release.wait()
        worker=threading.Thread(target=pending)
        worker.start();self.assertTrue(entered.wait(1.))
        closer=None
        try:
            with patch.object(_Device,'thread',worker,create=True),patch.object(
                    _Device,'warm',side_effect=AssertionError('close started a CUDA device')):
                closer=threading.Thread(target=lambda:(BatchCompute.close(),closed.set()))
                closer.start()
                self.assertFalse(closed.wait(.02))
                release.set();closer.join(1.)
                self.assertTrue(closed.is_set())
        finally:
            release.set();worker.join(1.)
            if closer is not None:closer.join(1.)

    def test_close_without_warmup_does_not_initialize_cuda(self):
        with patch.object(_Device,'thread',None,create=True),patch.object(
                _Device,'warm',side_effect=AssertionError('close started a CUDA device')):
            BatchCompute.close()

    def test_grouping_preserves_every_hit_and_stable_column_order(self):
        rng=np.random.default_rng(12)
        points=rng.normal(size=(3000,3)).astype(np.float32)
        points[:30,:2]=points[0,:2]
        batch=BatchCompute(MapSettings(compute_backend='cpu'))
        xy,keys,order,bounds=batch.group_points(points,[1.3,-2.7],.1)
        reference=np.floor((points[:,:2]-[1.3,-2.7])/.1+.5).astype(np.int64)
        expected,inv=np.unique(reference,axis=0,return_inverse=True)
        np.testing.assert_array_equal(xy,reference)
        np.testing.assert_array_equal(keys,expected)
        np.testing.assert_array_equal(order,np.argsort(inv,kind='stable'))
        np.testing.assert_array_equal(bounds,np.r_[0,np.cumsum(np.bincount(inv))])

    def test_stop_reduction_distinguishes_unknown_and_unsafe(self):
        batch=BatchCompute(MapSettings(compute_backend='cpu'))
        np.testing.assert_array_equal(batch.reduce_stops(np.array([0,1,2,2,1,0],np.int8),
                                      np.array([0,2,5,6])),[[0,1],[2,1],[0,0]])

    def test_configuration_rejects_invalid_backend_or_budget(self):
        for options in (dict(compute_backend='gpu'),dict(gpu_memory_mb=0),dict(gpu_min_points=-1)):
            with self.assertRaises(ValueError):MapSettings(**options)

    def test_auto_device_failure_preserves_cpu_map_results(self):
        settings=MapSettings(compute_backend='cpu',maturity_min_points=1,slice_update_workers=1)
        maps=[IntervalLayerMap(settings),IntervalLayerMap(settings)]
        points=np.array([(x*.1,y*.1,z) for x in range(-16,17) for y in range(-16,17)
                         for z in ((.12 if x>0 else 0.),1.5)],np.float32)
        for mapping in maps:mapping.integrate(points)
        maps[0].build();candidate=maps[1];candidate.compute.mode='auto'
        with patch.object(candidate.compute,'_use_cuda',return_value=True),patch.object(
                candidate.compute,'_cuda_costs',side_effect=RuntimeError('injected_device_failure')):
            candidate.build()
        self.assertGreater(candidate.compute.report()['failures'],0)
        self.assertIn('injected_device_failure',candidate.compute.report()['last_error'])
        self.assertEqual(maps[0].counts,candidate.counts)
        for key,block in maps[0].blocks.items():
            for field in CELL_DTYPE.names:
                np.testing.assert_array_equal(block[field],candidate.blocks[key][field])

    def test_native_record_cache_reuses_and_invalidates_real_planning_records(self):
        from test_goal_progress import GoalProgressTest
        fixture=GoalProgressTest();a=fixture.adapter();fixture.patch(a,-20,40,1)
        request=(b'',1,(-1.,0.,.32),(3.,0.,.32))
        reason,path,meta=a.plan_navigation(*request)
        self.assertEqual(reason,'ok',meta)
        reason,path,meta=a.plan_navigation(*request)
        self.assertGreater(meta['anchor_search']['native_records']['hits'],0)
        extension=np.array([(x*.1,y*.1,z) for x in range(-50,-40) for y in range(-12,13)
                            for z in (-1.,.5)],np.float32)
        a.integrate(extension.tobytes());a.prepare(b'',2)
        reason,shifted,meta=a.plan_navigation(b'',2,*request[2:])
        self.assertEqual(reason,'ok',meta)
        np.testing.assert_allclose(shifted,path)
        self.assertGreater(meta['anchor_search']['native_records']['hits'],0)
        wall=np.array([(1.5,y*.1,z) for y in range(-12,13) for z in np.arange(0,1.51,.05)],np.float32)
        a.integrate(wall.tobytes());a.prepare(b'',3)
        reason,path,meta=a.plan_navigation(b'',3,(-1.,0.,.32),(3.,0.,.32))
        self.assertNotEqual(reason,'ok',meta)
        self.assertTrue(not path or max(p[0] for p in path)<1.5)

    def test_native_records_never_reuse_another_floor_filter(self):
        from test_goal_progress import GoalProgressTest
        fixture=GoalProgressTest();a=fixture.adapter()
        points=np.array([(x*.1,y*.1,z) for x in range(-20,41) for y in range(-12,13)
                         for z in ((.1 if 8<=x<=12 else 0.),1.5)],np.float32)
        a.integrate(points.tobytes());a.prepare(b'',1)
        args=(b'',1,(-1.,0.,.32),(3.,0.,.32))
        self.assertEqual(a.plan_surface(*args)[0],'ok')
        self.assertNotEqual(a.plan_surface(*args,floor=(0.,.02))[0],'ok')
        self.assertEqual(a.plan_surface(*args)[0],'ok')


class BatchCudaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if importlib.util.find_spec('cupy') is None:raise unittest.SkipTest('CuPy unavailable')
        import cupy as cp
        try:
            if cp.cuda.runtime.getDeviceCount()<1:raise unittest.SkipTest('CUDA device unavailable')
        except cp.cuda.runtime.CUDARuntimeError as error:
            if error.status in (35,100,803):raise unittest.SkipTest(str(error))
            raise
        cls.cpu=BatchCompute(MapSettings(compute_backend='cpu'))
        cls.cuda=BatchCompute(MapSettings(compute_backend='cuda'))

    def test_grouping_matches_cpu_at_negative_origins_and_half_cells(self):
        rng=np.random.default_rng(51);p=rng.uniform(-8,8,(40000,3)).astype(np.float32)
        p[:20,:2]=np.asarray([[i*.1+.05,-i*.1-.05] for i in range(20)])
        for cpu,gpu in zip(self.cpu.group_points(p,[.13,-1.2],.1),
                           self.cuda.group_points(p,[.13,-1.2],.1)):
            np.testing.assert_array_equal(cpu,gpu)

    def test_fov_and_stopping_batches_match_cpu(self):
        rng=np.random.default_rng(8);origins=rng.normal(size=(32,3));targets=rng.normal(size=(600,3))
        matrix=Rotation.from_euler('xyz',rng.normal(size=(32,3))).as_matrix()
        for cpu,gpu in zip(self.cpu.field_of_view(origins,matrix,targets,.15),
                           self.cuda.field_of_view(origins,matrix,targets,.15)):
            np.testing.assert_array_equal(cpu,gpu)
        states=rng.integers(0,3,20000,dtype=np.int8);offset=np.arange(0,20001,100,dtype=np.int64)
        np.testing.assert_array_equal(self.cpu.reduce_stops(states,offset),self.cuda.reduce_stops(states,offset))

    def test_interval_costs_all_fields_match_after_growth_walls_and_new_treads(self):
        cpu=IntervalLayerMap(MapSettings(compute_backend='cpu',maturity_min_points=1,slice_update_workers=1))
        gpu=IntervalLayerMap(replace(cpu.settings,compute_backend='cuda'))
        self.assertIsNotNone(cpu._cost_kernel,'native CPU oracle must be available')
        frames=[np.array([(x*.1,y*.1,z) for x in range(-36,37) for y in range(-36,37)
                          for z in ((0. if x<0 else .12),1.7)],np.float32),
                np.array([(x*.1,y*.1,z) for x in range(-5,6) for y in range(-6,7)
                          for z in (.24,1.7)],np.float32),
                np.array([(1.7,y*.1,z) for y in range(-12,13) for z in np.arange(0,1.71,.05)],np.float32)]
        for frame in frames:
            for m in (cpu,gpu):m.integrate(frame);m.build()
            self.assertEqual(cpu.blocks.keys(),gpu.blocks.keys())
            self.assertEqual(cpu.counts,gpu.counts)
            for key,block in cpu.blocks.items():
                other=gpu.blocks[key]
                for field in CELL_DTYPE.names:
                    if block[field].dtype.kind=='f':
                        np.testing.assert_allclose(block[field],other[field],atol=1e-10,rtol=1e-12,
                                                   equal_nan=True,err_msg=str((key,field)))
                    else:np.testing.assert_array_equal(block[field],other[field],err_msg=str((key,field)))
        self.assertGreater(gpu.compute.stats['totals']['costs']['cuda_calls'],0)

    def test_open_clearance_and_nondefault_stencil_match_cpu(self):
        settings=MapSettings(compute_backend='cpu',block_size=16,maturity_min_points=1,
                             traversability_kernel_size=5,inflation_kernel_size=5,slice_update_workers=1)
        maps=[IntervalLayerMap(settings),IntervalLayerMap(replace(settings,compute_backend='cuda'))]
        for mapping in maps:
            for x in range(-12,13):
                for y in range(-12,13):
                    mapping.integrate([(x*.1,y*.1,0.)],sensor_origin=(x*.1,y*.1,.8),body_height=.32)
            mapping.build()
        self.assertGreater(maps[1].compute.stats['totals']['costs']['cuda_calls'],0)
        for key,block in maps[0].blocks.items():
            for field in CELL_DTYPE.names:
                if block[field].dtype.kind=='f':
                    np.testing.assert_allclose(block[field],maps[1].blocks[key][field],atol=1e-10,
                                               rtol=1e-12,equal_nan=True,err_msg=str((key,field)))
                else:np.testing.assert_array_equal(block[field],maps[1].blocks[key][field])

    def test_neighbor_slice_ground_comparison_matches_cpu(self):
        settings=MapSettings(compute_backend='cpu',resolution=.2,maturity_min_points=1,
                             slice_update_workers=1,gpu_min_cost_cells=1)
        for origin in (0.,.1):
            maps=[IntervalLayerMap(replace(settings,origin_z=origin)),
                  IntervalLayerMap(replace(settings,origin_z=origin,compute_backend='cuda'))]
            points=np.array([(x*.2,y*.2,z) for x in range(-12,13) for y in range(-12,13)
                             for z in (2.86,3.02 if (x,y)==(0,0) else 2.98,4.34)],np.float32)
            for mapping in maps:mapping.integrate(points);mapping.build()
            self.assertGreater(maps[1].compute.stats['totals']['costs']['cuda_calls'],0)
            self.assertEqual(maps[0].blocks.keys(),maps[1].blocks.keys())
            for key,block in maps[0].blocks.items():
                for field in CELL_DTYPE.names:
                    np.testing.assert_allclose(block[field],maps[1].blocks[key][field],
                        atol=1e-10,rtol=1e-12,equal_nan=True,err_msg=str((origin,key,field)))
            for mapping in maps:
                key=(min(mapping.column_layers[(0,0)]),0,0)
                self.assertEqual(mapping.planning_state(key)[1],'ready')

    def test_batched_arrivals_keep_exact_support_and_failure_semantics(self):
        from legbot_exploration.pct_observation import ObservationModel
        m=IntervalLayerMap(MapSettings(compute_backend='cuda',maturity_min_points=1,slice_update_workers=1))
        p=np.array([(x*.1,y*.1,z) for x in range(-22,23) for y in range(-22,23)
                    for z in (0.,1.5) if not (0<=x<3 and 0<=y<3)],np.float32)
        m.integrate(p);m.build()
        search=m.frontier_index.observation_model.pose_search
        poses=[np.array((x*.1,.2,.32)) for x in range(-15,16)]
        reference={tuple(p):search._arrival_stop(p,.4) for p in poses}
        batched=search._arrival_stops(poses,.4)
        for key,old in reference.items():
            self.assertEqual(old[2],batched[key][2]);self.assertEqual(old[1],batched[key][1])
        targets=np.array([(x*.1,1.4,0.) for x in range(-8,9)])
        stances=[(pose,0,True) for pose in poses];headings=(0.,.6,-.6)
        fields=search._batch_fields(stances,(.03,-.04,.1),targets,headings,None,.15)
        self.assertTrue(fields)
        for (index,heading),actual in fields.items():
            pose=poses[index];ground=pose-[0.,0.,search.reference_height]
            expected=search.model.visible(ground,heading,targets,True,
                sensor_pose=search._sensor_pose(pose,.03,-.04,heading),range_margin=.15)
            np.testing.assert_array_equal(actual,expected)

    def test_batched_rays_match_open_ray_and_column_edge_rules(self):
        m=IntervalLayerMap(MapSettings(compute_backend='cuda',maturity_min_points=1,slice_update_workers=1))
        points=[(x*.1,y*.1,z) for x in range(-16,17) for y in range(-16,17) for z in (0.,1.5)]
        points += [(0.,y*.1,z) for y in range(-6,7) for z in np.arange(0.,1.51,.05)]
        m.integrate(np.asarray(points,np.float32));m.build();model=m.frontier_index.observation_model
        origins=np.array([[-1.,0.,.7],[-.05,.05,.7],[.05,-.05,.7],[1.,1.,.7]])
        rng=np.random.default_rng(6);targets=rng.uniform(-1.5,1.5,(140,3));targets[:,2]=0.
        targets[:4]=[[1.,0.,0.],[-1.,0.,0.],[.05,.05,.2],[-.05,-.05,.2]]
        mask=np.ones((len(origins),len(targets)),dtype=bool)
        dependencies={}
        actual=m.compute.occlusion_filter(origins,targets,mask,model,dependencies)
        reference=np.array([[not model.ray_blocked(origin,target) for target in targets] for origin in origins])
        np.testing.assert_array_equal(actual,reference)
        self.assertTrue(dependencies)
        self.assertTrue(all(model.ray_evidence(key)==value for key,value in dependencies.items()))


if __name__=='__main__':unittest.main()
