"""Repeatable interval-map replay; reports end-to-end and component timings."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.batch_compute import BatchCompute


def native_replay(repeats):
    from legbot_exploration.online_pct import OnlinePct
    root=Path(__file__).resolve().parents[1]/'install/pct_planner/share/pct_planner'
    adapter=OnlinePct(str(root))
    adapter.configure(dict(compute_backend='cpu',robot_radius=.15,safety_margin=0.,
                           maturity_min_points=1,slice_update_workers=1))
    cloud=[(x*.1,y*.1,z) for x in range(-40,51) for y in range(-18,19) for z in (0.,1.5)]
    cloud += [(0.,y*.1,z) for y in range(-18,9) for z in np.arange(0.,1.51,.05)]
    adapter.integrate(np.asarray(cloud,np.float32).tobytes());adapter.prepare(b'',1)
    request=(b'',1,(-3.,0.,.32),(4.,0.,.32))
    first=time.perf_counter();reason,path,meta=adapter.plan_navigation(*request)
    cold=1000*(time.perf_counter()-first)
    if reason!='ok':raise RuntimeError(('benchmark route not complete',reason,meta))
    cache=adapter.planner._record_cache
    if cache is None:raise RuntimeError('native record cache extension unavailable')
    records=[]
    for mode in ('native_records','python_reader_cache'):
        if mode=='python_reader_cache':adapter.planner._record_cache=None
        for trial in range(repeats):
            began=time.perf_counter();reason,actual,meta=adapter.plan_navigation(*request)
            elapsed=1000*(time.perf_counter()-began)
            if reason!='ok':raise RuntimeError((reason,meta))
            np.testing.assert_allclose(actual,path,atol=1e-10,rtol=0)
            records.append(dict(mode=mode,trial=trial,total_ms=elapsed,
                native_records=meta['anchor_search'].get('native_records',{})))
    return dict(cold_complete_ms=cold,path_points=len(path),records=records,
        median_ms={mode:float(np.median([r['total_ms'] for r in records if r['mode']==mode]))
                   for mode in ('native_records','python_reader_cache')})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--size',type=int,default=96)
    parser.add_argument('--repeats',type=int,default=3)
    parser.add_argument('--json',type=Path)
    parser.add_argument('--navigation',action='store_true',help='also compare native A* cache; source ROS first')
    args=parser.parse_args()
    if args.size<24 or args.repeats<1:parser.error('size >= 24 and repeats >= 1 required')
    frames=[np.asarray([(x*.1,y*.1,z) for x in range(-args.size//2,args.size//2)
                        for y in range(-args.size//2,args.size//2)
                        for z in ((0. if x<0 else .12),1.7)],np.float32),
            np.asarray([(x*.1,y*.1,z) for x in range(8,16) for y in range(-4,5)
                        for z in (.24,1.7)],np.float32)]
    records=[]
    # Warm CUDA/JIT separately, as the ROS auto backend does in the background.
    began=time.perf_counter();BatchCompute(MapSettings(compute_backend='cuda'))
    cold=1000*(time.perf_counter()-began)
    for mode in ('cpu','cuda','auto'):
        for trial in range(args.repeats):
            m=IntervalLayerMap(MapSettings(compute_backend=mode,maturity_min_points=1,slice_update_workers=1))
            for frame_id,frame in enumerate(frames):
                started=time.perf_counter();m.integrate(frame);m.set_frontier_query_height(.71)
                integrated=time.perf_counter();m.build()
                ended=time.perf_counter()
                records.append(dict(backend=mode,trial=trial,frame=frame_id,input_points=len(frame),
                    integrate_ms=1000*(integrated-started),build_ms=1000*(ended-integrated),
                    total_ms=1000*(ended-started),compute=m.compute.report(),work=dict(m.last_work)))
    summaries=[]
    for mode in ('cpu','cuda','auto'):
        for frame in (0,1):
            r=[x for x in records if x['backend']==mode and x['frame']==frame]
            summaries.append(dict(backend=mode,frame=frame,**{
                k:dict(median=float(np.median([x[k] for x in r])),p95=float(np.percentile([x[k] for x in r],95)))
                for k in ('integrate_ms','build_ms','total_ms')}))
    output=dict(cuda_cold_start_ms=cold,size=args.size,repeats=args.repeats,summary=summaries,replays=records,
        limits='Synthetic same-input replay. Process warm-up may reuse disk compilation cache. Does not measure robot motion or Gazebo GPU contention.')
    if args.navigation:output['navigation']=native_replay(args.repeats)
    if args.json:
        args.json.parent.mkdir(parents=True,exist_ok=True);args.json.write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps(dict(cuda_cold_start_ms=cold,summary=summaries,navigation=output.get('navigation')),indent=2))


if __name__=='__main__':main()
