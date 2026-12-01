"""Original fixed-cut GPU extrema vs an independent NumPy oracle.

Production interval nodes have different semantics and are checked separately
by test_batch_compute. This gate does not compare unlike map representations.
"""
from pathlib import Path
from copy import deepcopy
import sys
import numpy as np
from legbot_exploration.online_pct import OnlinePct,_load


def main():
    project=Path(__file__).resolve().parents[3]
    root=project/'install/pct_planner/share/pct_planner'
    backend=OnlinePct(str(root))  # Preloads project-local CUDA libraries.
    backend.configure(dict(maturity_min_points=1,surface_noise_tolerance=0.))  # Compare original extrema with noise handling disabled.
    try:
        import cupy as cp
        if cp.cuda.runtime.getDeviceCount()<1: return 77
    except Exception as error:
        print('SKIP original GPU G/C comparison:',error);return 77
    _load('_test_gc_config',root/'tomography/config/__init__.py',True)
    cfg=deepcopy(_load('_test_gc_config.scene_go2',root/'tomography/config/scene_go2.py').SceneGo2)
    sys.path.insert(0,str(root/'tomography/scripts'))
    original=_load('_test_gc_mapper',root/'tomography/scripts/tomogram.py').Tomogram
    # Use cell centres and non-boundary Z values so this comparison tests
    # measured extrema independently from CPU/GPU half-cell rounding ties.
    rng=np.random.default_rng(21)
    frames=[np.column_stack((rng.integers(-b,b,(2000,2))*.1,rng.uniform(-.3,z,2000))).astype('float32')
            for b,z in ((10,1.5),(30,2.5),(35,3.5))]
    for version,frame in enumerate(frames,1):
        points=np.vstack(frames[:version]);dims=(80,80);layers=8;first=-.5
        mapper=original(cfg)
        mapper.initMappingEnv([0.,0.],*dims,layers,first)
        mapper.point2map(points)
        expected_g=np.full((layers,*dims),-1e6,np.float32)
        expected_c=np.full_like(expected_g,1e6)
        xy=np.rint(points[:,:2]/cfg.map.resolution).astype(int)+np.array(dims)//2
        for k in range(layers):
            below=points[:,2]<=first+k*cfg.map.slice_dh
            np.maximum.at(expected_g[k],(xy[below,0],xy[below,1]),points[below,2])
            np.minimum.at(expected_c[k],(xy[~below,0],xy[~below,1]),points[~below,2])
        np.testing.assert_allclose(mapper.layers_g.get(),expected_g,atol=1e-6)
        np.testing.assert_allclose(mapper.layers_c.get(),expected_c,atol=1e-6)
        print('PASS original fixed-cut GPU G/C vs independent CPU oracle, frame',version)
    return 0


if __name__=='__main__':sys.exit(main())
