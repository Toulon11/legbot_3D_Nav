"""Measured free evidence must match native CPU traversal, including boundaries."""
import importlib.util
import unittest
from unittest.mock import patch
import numpy as np
from _legbot_layer_kernels import trace_free_columns,compress_free_voxels
from legbot_exploration.batch_compute import BatchCompute,_Device
from legbot_exploration.fixed_layer_map import MapSettings,CELL_DTYPE
from legbot_exploration.interval_map import IntervalLayerMap


class NativeCompressionTest(unittest.TestCase):
    def test_ordered_indices_compress_without_filling_gaps(self):
        actual=compress_free_voxels(np.array([0,1,3,4,8,11],np.int64),(-2,3,-1),(2,2,3),20)
        self.assertEqual(actual,{(-2,3):[(-1,0)],(-2,4):[(-1,0)],(-1,3):[(1,1)],(-1,4):[(1,1)]})

    def test_invalid_order_capacity_and_overflow_are_rejected(self):
        for indices,low,shape,limit in (
            ([1,1],(0,0,0),(2,2,2),10),([2,1],(0,0,0),(2,2,2),10),
            ([8],(0,0,0),(2,2,2),10),([0,1],(0,0,0),(2,2,2),1),
            ([],(0,0,0),(2**31-1,)*3,10),([],(2**31-1,0,0),(2,2,2),10)):
            with self.subTest(indices=indices,shape=shape):
                with self.assertRaises(ValueError):compress_free_voxels(np.array(indices,np.int64),low,shape,limit)


class CudaRayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if importlib.util.find_spec('cupy') is None:raise unittest.SkipTest('CuPy unavailable')
        import cupy as cp
        try:
            if cp.cuda.runtime.getDeviceCount()<1:raise unittest.SkipTest('CUDA unavailable')
        except cp.cuda.runtime.CUDARuntimeError as error:
            if error.status in (35,100,803):raise unittest.SkipTest(str(error))
            raise
        cls.cuda=BatchCompute(MapSettings(compute_backend='cuda'))

    def compare(self,points,origin,resolution,offset=(0.,0.,0.),reach=2.,limit=1_000_000,batch=None):
        args=(np.asarray(points,np.float32).reshape(-1,3),origin,resolution,*offset,reach,limit)
        expected=trace_free_columns(*args)
        actual=(batch or self.cuda).trace_free_columns(trace_free_columns,*args)
        self.assertEqual(actual,expected)
        return actual

    def test_random_rays_negative_origins_and_nondefault_resolution(self):
        rng=np.random.default_rng(72)
        for resolution in (.05,.1,.2,.37):
            for origin in ((0.,0.,0.),(-.35,.15,-.4),(.13,-.27,.71)):
                with self.subTest(resolution=resolution,origin=origin):
                    self.compare(rng.uniform(-4,4,(700,3)),origin,resolution,(.03,-.07,.02))

    def test_grazing_edges_corners_endpoint_cells_and_invalid_points(self):
        for resolution in (.1,.2,.37):
            origin=np.array([-.5*resolution,-.5*resolution,0.])
            points=[origin,origin+[1e-12,0,0]]
            for x in (-2,-1,0,1,2):
                for y in (-2,-1,0,1,2):
                    for z in (-2,0,2):
                        endpoint=np.asarray([x,y,z],float)*resolution+origin
                        points.extend((endpoint,np.nextafter(endpoint.astype(np.float32),np.float32(np.inf))))
            points.extend(([np.nan,0,0],[np.inf,0,0]))
            self.compare(points,origin,resolution,reach=1.13)

    def test_duplicate_hits_empty_input_and_unique_capacity(self):
        self.compare([],(-.1,.2,.3),.2)
        points=np.repeat([[.8,.3,-.2]],10000,axis=0)
        self.compare(points,(0.,0.,.7),.1)
        with self.assertRaisesRegex(ValueError,'pct_free_voxel_limit'):
            self.compare(points,(0.,0.,.7),.1,limit=1)

    def test_workspace_budget_uses_canonical_cpu_instead_of_partial_gpu_data(self):
        small=BatchCompute(MapSettings(compute_backend='cuda',gpu_memory_mb=1))
        self.compare([[1,1,1],[-1,-1,-1]],(.1,.2,.3),.05,reach=5.,batch=small)
        phase=small.report()['phases']['trace_free_columns']
        self.assertEqual(phase['backend'],'cpu')
        self.assertEqual(phase['fallback'],'ray_workspace_budget')

    def test_near_numeric_threshold_uses_canonical_cpu(self):
        self.compare([[1.,0.,0.]],[-.05-1e-9,0.,0.],.1,reach=2.)
        phase=self.cuda.report()['phases']['trace_free_columns']
        self.assertEqual(phase['backend'],'cpu')
        self.assertEqual(phase['fallback'],'ray_numerical_boundary')

    def test_auto_failure_falls_back_and_forced_cuda_reports_error(self):
        args=(np.array([[1,1,1],[-1,-1,-1]],np.float32),[.1,.2,.3],.2,0.,0.,0.,2.,10000)
        expected=trace_free_columns(*args)
        auto=BatchCompute(MapSettings(compute_backend='auto',gpu_min_ray_points=1))
        with patch.object(_Device,'ray_module') as module:
            module.get_function.side_effect=RuntimeError('injected_ray_failure')
            self.assertEqual(auto.trace_free_columns(trace_free_columns,*args),expected)
            with self.assertRaisesRegex(RuntimeError,'injected_ray_failure'):
                self.cuda.trace_free_columns(trace_free_columns,*args)
        self.assertEqual(auto.report()['failures'],1)

    def test_full_maps_preserve_physical_evidence_and_frontiers(self):
        settings=MapSettings(compute_backend='cpu',resolution=.2,maturity_min_points=3,slice_update_workers=1)
        cpu,gpu=IntervalLayerMap(settings),IntervalLayerMap(settings)
        origin=(.13,-.27,.71)
        frames=[np.array([(x*.2,y*.2,z) for x in range(-12,13) for y in range(-10,11)
                          for z in (0.,1.7)],np.float32)]*3
        frames=frames+[np.array([(0.,y*.2,z) for y in range(-5,6) for z in np.arange(0,1.6,.1)],np.float32)]
        for points in frames:
            cpu.integrate(points,sensor_origin=origin)
            gpu.compute.mode='cuda';gpu.integrate(points,sensor_origin=origin);gpu.compute.mode='cpu'
            for mapping in (cpu,gpu):mapping.set_frontier_query_height(origin[2]);mapping.build()
            self.assertEqual(cpu._free_columns,gpu._free_columns)
            self.assertEqual(cpu._column_known_intervals,gpu._column_known_intervals)
            self.assertEqual(cpu.counts,gpu.counts)
            self.assertEqual(set(cpu.blocks),set(gpu.blocks))
            for key in cpu.blocks:
                for field in CELL_DTYPE.names:np.testing.assert_array_equal(cpu.blocks[key][field],gpu.blocks[key][field])
            self.assertEqual({k:(v.height,v.sources,v.layer) for k,v in cpu.frontier_index.nodes.items()},
                             {k:(v.height,v.sources,v.layer) for k,v in gpu.frontier_index.nodes.items()})
            self.assertEqual({frozenset(c['members']) for c in cpu.frontier_index.clusters.values()},
                             {frozenset(c['members']) for c in gpu.frontier_index.clusters.values()})
        self.assertGreater(gpu.compute.report()['totals']['trace_free_columns']['cuda_calls'],0)

if __name__=='__main__':unittest.main()
