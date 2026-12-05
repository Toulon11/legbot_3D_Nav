"""Complete frontier-query comparison, including band geometry and validation."""
import argparse
import gc
from dataclasses import replace
import json
from pathlib import Path
import statistics
import time
import numpy as np
from legbot_exploration.fixed_layer_map import FixedLayerMap,MapSettings
from legbot_exploration.batch_compute import BatchCompute


def fixture(enabled,blocked,resolution):
    scale=round(.2/resolution)
    s=MapSettings(compute_backend='auto',resolution=resolution,maturity_min_points=1,robot_radius=.1,
        safety_margin=0.,traversability_kernel_size=3,inflation_kernel_size=1,
        floor_observation_band_search=True,floor_observer_batch_enabled=enabled,
        floor_direction_search_timeout=30.)
    m=FixedLayerMap(s)
    holes={(x*scale,y) for x in (-15,-5,5,15) for y in range(-16*scale,16*scale+1)}
    points=[(x*resolution,y*resolution,z) for x in range(-25*scale,25*scale+1) for y in range(-25*scale,25*scale+1)
            if (x,y) not in holes for z in (0.,2.8)]
    if blocked:points.extend((0.,y*resolution,z*.1) for y in range(-20*scale,20*scale+1) for z in range(16))
    m.integrate(points,sensor_origin=(-1.,0.,.5));m.build()
    return m


def query(m):
    index=m.frontier_index;engine=index.observation_model.pose_search
    # Repeated offline map construction must not charge old-map reclamation
    # to the next selection. Production keeps one long-lived owner map.
    gc.collect()
    began=time.perf_counter()
    selected=[];batches=[];excluded=set()
    for _ in range(4):
        result=index.query((-.5,0.,0.),floor=(0.,.08),minimum_distance=0.,query_budget=0.,excluded_clusters=excluded,
            floor_selection=(engine.observation_poses,engine._arrival_geometry,.15,30.,30.,.2))
        selected.append([(row['id'],row['cells'],row['observations'],row['observation_yaws'],
                          row.get('floor_failure')) for row in result['clusters']])
        batches.append(result.get('observer_batch',{}))
        excluded.update(row['id'] for row in result['clusters'] if row['observations'])
    elapsed=1000*(time.perf_counter()-began)
    return elapsed,selected,batches


def main():
    p=argparse.ArgumentParser();p.add_argument('--json',type=Path,required=True)
    p.add_argument('--repeats',type=int,default=3);args=p.parse_args()
    BatchCompute(MapSettings(compute_backend='cuda'))
    records=[]
    # New map per timed query avoids pre-populating only one side's caches;
    # mapping itself happens outside the measured selection interval.
    for resolution,blocked in ((.2,False),(.2,True),(.1,False),(.1,True)):
        query(fixture(False,blocked,resolution));query(fixture(True,blocked,resolution))
        times={False:[],True:[]};batches=[]
        for trial in range(args.repeats):
            outputs={}
            for enabled in ((False,True) if trial%2==0 else (True,False)):
                m=fixture(enabled,blocked,resolution)
                elapsed,selected,batch=query(m)
                outputs[enabled]=selected;times[enabled].append(elapsed)
                if enabled:batches.append(batch)
            assert outputs[False]==outputs[True],('selection changed',blocked)
        row=dict(blocked=blocked,resolution=resolution,before_ms=statistics.median(times[False]),
                 after_ms=statistics.median(times[True]),batch=batches)
        records.append(row);print(json.dumps(row),flush=True)
    args.json.write_text(json.dumps(records,indent=2));BatchCompute.close()


if __name__=='__main__':main()
