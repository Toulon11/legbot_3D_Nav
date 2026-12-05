"""End-to-end observer admission timings; never publishes motion commands."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import statistics
import sys
import time
import numpy as np

from legbot_exploration.fixed_layer_map import FixedLayerMap,MapSettings
from legbot_exploration.batch_compute import BatchCompute


def fixture(mode,blocked,resolution):
    settings=MapSettings(compute_backend=mode,resolution=resolution,maturity_min_points=1,
        robot_radius=.1,safety_margin=0.,traversability_kernel_size=3,inflation_kernel_size=1,
        gpu_min_observer_pairs=32768)
    m=FixedLayerMap(settings)
    points=[(x*resolution,y*resolution,z) for x in range(-30,31) for y in range(-30,31) for z in (0.,2.8)]
    if blocked:points.extend((0.,y*resolution,z*.1) for y in range(-15,16) for z in range(16))
    m.integrate(points,sensor_origin=(-1.,0.,.5));m.build()
    return m


def run(m,poses_per_cluster,targets_per_cluster,batched):
    engine=m.frontier_index.observation_model.pose_search
    engine._cache.clear();engine.model.visibility_cache.clear();engine._observer_fields={}
    jobs=[]
    for cluster in range(4):
        targets=np.array([(.5,y,0.) for y in np.linspace(-1.2+cluster*.2,1.2+cluster*.2,targets_per_cluster)])
        poses=[np.array((-1.,y,.32)) for y in np.linspace(-.8,.8,poses_per_cluster)]
        jobs.append([(pose,targets) for pose in poses])
    began=time.perf_counter()
    if batched:engine.prime_observers(jobs,.15)
    results=[]
    for job in jobs:
        for pose,targets in job:
            r=engine.observation_poses(pose,(0.,0.,0.),targets,stances=[(pose,0,True)],tolerance=.15,diagnostics=True)
            results.append((r['poses'],r['rejections']))
    return dict(total_ms=1000*(time.perf_counter()-began),batch=engine.observer_batch_stats.copy() if batched else {},
                result=results)


def main():
    p=argparse.ArgumentParser();p.add_argument('--json',type=Path,required=True)
    p.add_argument('--repeats',type=int,default=3);args=p.parse_args()
    BatchCompute(MapSettings(compute_backend='cuda'))
    rows=[]
    for resolution in (.1,.2):
        for blocked in (False,True):
            for poses,targets in ((1,8),(8,64),(16,256)):
                m=fixture('auto',blocked,resolution)
                # Warm every numerical path before comparing cache-cold searches.
                for batched in (False,True):run(m,poses,targets,batched)
                paired={False:[],True:[]}
                for trial in range(args.repeats):
                    outputs={}
                    for batched in ((False,True) if trial%2==0 else (True,False)):
                        outputs[batched]=run(m,poses,targets,batched)
                        paired[batched].append(outputs[batched]['total_ms'])
                    assert outputs[False]['result']==outputs[True]['result'],(resolution,blocked,poses,targets)
                row=dict(resolution=resolution,blocked=blocked,clusters=4,poses_per_cluster=poses,
                    targets_per_cluster=targets,before_ms=statistics.median(paired[False]),
                    after_ms=statistics.median(paired[True]),batch=outputs[True]['batch'],compute=m.compute.report())
                rows.append(row);print(json.dumps({k:v for k,v in row.items() if k not in ('compute',)},ensure_ascii=False),flush=True)
    args.json.write_text(json.dumps(rows,indent=2))
    BatchCompute.close()


if __name__=='__main__':main()
