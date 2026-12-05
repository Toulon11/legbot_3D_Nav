"""Paired replay against an isolated copy of the pre-optimization package.

--reference-root contains a package named reference_mapping, copied from the
same source revision with only the optimization changes reverted. No ROS nodes
or robot commands are used. Assertion failures prevent writing success results.
"""
import argparse
import gc
import importlib
import json
from pathlib import Path
import statistics
import sys
import time
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings,CELL_DTYPE
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.batch_compute import BatchCompute


def run(factory,settings,mode,size,trial,sensor_rays=False,resolution=.1):
    m=factory(settings(compute_backend=mode,maturity_min_points=1,slice_update_workers=1,resolution=resolution))
    frames=[np.asarray([(x*.1,y*.1,z) for x in range(-size//2,size//2)
                        for y in range(-size//2,size//2) for z in ((0. if x<0 else .12),1.7)],np.float32),
            np.asarray([(x*.1,y*.1,z) for x in range(8,16) for y in range(-4,5) for z in (.24,1.7)],np.float32)]
    rows=[]
    for frame in range(3):
        began=time.perf_counter()
        if frame<2:
            if sensor_rays:
                origin=np.array([.13,-.27,.71]);points=frames[frame]
                nearby=np.linalg.norm(points-origin,axis=1)<=m.settings.reliable_observation_range
                m.integrate(points[nearby],sensor_origin=origin,free_rays=points[~nearby])
            else:m.integrate(frames[frame])
        m.set_frontier_query_height(.71 if frame<2 else 1.7)
        integrated=time.perf_counter();m.build();ended=time.perf_counter()
        rows.append(dict(mode=mode,size=size,trial=trial,frame=frame,
            total_ms=1000*(ended-began),integrate_ms=1000*(integrated-began),
            work=dict(m.last_work),compute=m.compute.report(),frontier=dict(m.frontier_index.last_work)))
        # Retain immutable observable state; never issue safety queries during
        # timing or alter the following frame's cache population.
        state=dict(blocks={key:block.copy() for key,block in m.blocks.items()},counts=dict(m.counts),
            intervals=dict(m._column_known_intervals),supports=dict(m._support_columns),
            targets=dict(m.support_targets.columns),frontiers={key:(value.height,value.sources,value.layer) for key,value in m.frontier_index.nodes.items()},
            clusters={frozenset(c['members']) for c in m.frontier_index.clusters.values()},
            changed=set(m.geometry_changed),connectivity={key:a.copy() for key,a in m.connectivity.tiles.items()},
            free_columns=dict(m._free_columns),
            evidence={xy:(column.sequence,column.next_id,column._obstacle_samples,column.obstacle_intervals,
                tuple((r.id,r.height,r.count,r.low,r.high,r.mature_at,tuple(r.pending),r.last_seen,
                       r.orientation,r.footprint,r.top_cm,r.support_hit_z) for r in column.values()))
                for xy,column in m.columns.items()})
        rows[-1]['_state']=state
    return rows


def main():
    p=argparse.ArgumentParser();p.add_argument('--reference-root',type=Path,required=True)
    p.add_argument('--repeats',type=int,default=9);p.add_argument('--json',type=Path,required=True)
    p.add_argument('--sensor-rays',action='store_true',help='trace measured endpoints, including range-truncated rays')
    p.add_argument('--resolution',type=float,default=.1)
    args=p.parse_args()
    if args.repeats<1:p.error('--repeats must be positive')
    if not np.isfinite(args.resolution) or args.resolution<=0:p.error('positive finite --resolution required')
    sys.path.insert(0,str(args.reference_root.resolve()))
    reference=importlib.import_module('reference_mapping.interval_map')
    ref_settings=importlib.import_module('reference_mapping.fixed_layer_map').MapSettings
    ref_batch=importlib.import_module('reference_mapping.batch_compute').BatchCompute
    BatchCompute(MapSettings(compute_backend='cuda'));ref_batch(ref_settings(compute_backend='cuda'))
    factories={'before':(reference.IntervalLayerMap,ref_settings),'after':(IntervalLayerMap,MapSettings)}
    # Warm each code path before recording; no cold CuPy compilation in samples.
    for factory,settings in factories.values():run(factory,settings,'auto',96,-1,args.sensor_rays,args.resolution)
    records=[];equal_frames=0
    for mode,size,repeats in [('auto',96,args.repeats),('cpu',96,3),('auto',192,3)]:
        for trial in range(repeats):
            paired={}
            for variant in (('before','after') if trial%2==0 else ('after','before')):
                factory,settings=factories[variant]
                paired[variant]=run(factory,settings,mode,size,trial,args.sensor_rays,args.resolution)
                gc.collect()
            for before,after in zip(paired['before'],paired['after']):
                a,b=before.pop('_state'),after.pop('_state')
                assert set(a['blocks'])==set(b['blocks'])
                for key in a['blocks']:
                    for field in CELL_DTYPE.names:np.testing.assert_array_equal(a['blocks'][key][field],b['blocks'][key][field])
                for key in ('counts','intervals','supports','targets','frontiers','clusters','changed','free_columns','evidence'):assert a[key]==b[key],key
                assert set(a['connectivity'])==set(b['connectivity'])
                for key in a['connectivity']:np.testing.assert_array_equal(a['connectivity'][key],b['connectivity'][key])
                equal_frames+=1
                records.extend([dict(before,variant='before'),dict(after,variant='after')])
            print(f'{mode} size={size} pair={trial+1}/{repeats} equal',flush=True)
    summary=[]
    for mode,size in [('auto',96),('cpu',96),('auto',192)]:
        for frame in range(3):
            row=dict(mode=mode,size=size,frame=frame)
            for variant in factories:
                r=[a for a in records if a['mode']==mode and a['size']==size and a['frame']==frame and a['variant']==variant]
                row[variant]=dict(median_ms=statistics.median(a['total_ms'] for a in r),
                    p95_ms=float(np.percentile([a['total_ms'] for a in r],95)),
                    cost_median_ms=statistics.median(a['work']['cost_update_ms'] for a in r),
                    frontier_median_ms=statistics.median(a['work']['frontier_update_ms'] for a in r))
            row['reduction_percent']=100*(1-row['after']['median_ms']/row['before']['median_ms'])
            summary.append(row)
    result=dict(protocol='Alternating paired prewarmed package versions in one process; same inputs; no robot motion.',
                sensor_rays=args.sensor_rays,resolution=args.resolution,
                equal_frames=equal_frames,summary=summary,records=records)
    args.json.parent.mkdir(parents=True,exist_ok=True);args.json.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
