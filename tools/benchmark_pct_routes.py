"""Fixed-query native online-PCT benchmark, no ROS nodes or robot commands.

Input JSON names an NPZ (points [N,3], optional frame_offsets [F+1],
sensor_origins [F,3]) plus explicit MapSettings and fixed start/target pairs.
This measures this project's ONLINE PCT; not a reproduction of the paper's
offline map/trajectory optimizer. Query failures remain in the denominator.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import time
import numpy as np
from legbot_exploration.literature_metrics import MEASUREMENT_SCHEMA,path_geometry,pct_summary,statistics


def digest_file(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_dataset(path):
    path=Path(path);data=json.loads(path.read_text())
    if data.get('schema_version')!=1:raise ValueError('dataset schema_version must be 1')
    cloud=(path.parent/data['points_file']).resolve()
    with np.load(cloud,allow_pickle=False) as archive:
        points=np.asarray(archive['points'],dtype=np.float32)
        offsets=np.asarray(archive['frame_offsets']) if 'frame_offsets' in archive else np.array([0,len(points)])
        origins=np.asarray(archive['sensor_origins'],dtype=float) if 'sensor_origins' in archive else None
    if points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(points).all():raise ValueError('finite points [N,3] required')
    if offsets.ndim!=1 or len(offsets)<2 or offsets.dtype.kind not in 'iu' or offsets[0]!=0 or offsets[-1]!=len(points) or (np.diff(offsets)<=0).any():
        raise ValueError('frame_offsets must partition all points into nonempty frames')
    if origins is not None and (origins.shape!=(len(offsets)-1,3) or not np.isfinite(origins).all()):raise ValueError('invalid sensor origins')
    queries=data['queries']
    if not queries or len({q['id'] for q in queries})!=len(queries):raise ValueError('unique nonempty query IDs required')
    for q in queries:
        for name in ('start','target'):
            a=np.asarray(q[name],dtype=float)
            if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('finite body XYZ required')
    if not isinstance(data.get('settings'),dict) or data['settings'].get('resolution')!=.2:
        raise ValueError('explicit MapSettings with resolution=0.2 required for this paper profile')
    tolerance=data.get('xy_tolerance',.15)
    if isinstance(tolerance,bool) or not isinstance(tolerance,(int,float)) or not np.isfinite(tolerance) or tolerance<=0:
        raise ValueError('invalid xy_tolerance')
    return data,cloud,points,offsets,origins


def run(data,points,offsets,origins,pct_root,repeats,warmup,seed,compare_geometry=False):
    from legbot_exploration.online_pct import OnlinePct
    initialized=time.perf_counter()
    adapter=OnlinePct(str(pct_root));adapter.configure(data['settings'])
    initialization_ms=1000*(time.perf_counter()-initialized)
    def sync():
        # Include completed GPU work and transfers, not just asynchronous launch.
        if adapter.map.compute.report()['cuda_ready'] and adapter.map.settings.compute_backend!='cpu':
            import cupy
            cupy.cuda.runtime.deviceSynchronize()
    mapping=[]
    for i,(lo,hi) in enumerate(zip(offsets[:-1],offsets[1:])):
        sync();start=time.perf_counter()
        adapter.integrate(np.ascontiguousarray(points[lo:hi]).tobytes(),sensor_origin=None if origins is None else origins[i])
        sync();integrated=time.perf_counter()
        adapter.prepare(b'',i+1)
        sync();end=time.perf_counter()
        mapping.append(dict(frame=i,integration_ms=1000*(integrated-start),
            map_build_ms=1000*(end-integrated),total_ms=1000*(end-start)))
    records=[];pairs=[];paths={};rng=np.random.default_rng(seed)
    for repeat in range(-warmup,repeats):
        for index in rng.permutation(len(data['queries'])):
            q=data['queries'][index]
            sync();began=time.perf_counter()
            reason,path,metadata=adapter.plan_navigation(b'',len(offsets)-1,tuple(q['start']),tuple(q['target']),
                dict(allow_partial=False,xy_tolerance=data.get('xy_tolerance',.15)))
            sync();elapsed=1000*(time.perf_counter()-began)
            complete=reason=='ok' and bool(path)
            row=dict(planner='layer',goal_id=q['id'],attempt_id=repeat,usable=complete,partial=False,
                reason=reason,planning_ms=elapsed,backend=metadata,
                route_geometry=path_geometry(path) if complete else None,repeat=repeat,warmup=repeat<0)
            records.append(row)
            if compare_geometry and repeat>=0:
                pair=dict(query_id=q['id'],repeat=repeat,native_complete=complete)
                if complete:
                    from legbot_exploration.reference_geometry_comparison import compare_geometry as compare
                    pair.update(compare(adapter,len(offsets)-1,tuple(q['start']),path,
                        data.get('geometry_options'),data.get('reference_preparation')))
                    # Keep representative geometry once per fixed query, not
                    # dense duplicates for every repeated timing measurement.
                    routes={k:pair.pop(k) for k in ('baseline_route','optimized_route')}
                    paths.setdefault(q['id'],routes)
                else:pair['skip_reason']=reason
                pairs.append(pair)
    measured=[r for r in records if not r['warmup']]
    return dict(schema=MEASUREMENT_SCHEMA,adapter_initialization_ms=initialization_ms,
        settings=asdict(adapter.map.settings),map_frames=mapping,
        map_integration_ms=statistics([r['integration_ms'] for r in mapping]),
        map_build_ms=statistics([r['map_build_ms'] for r in mapping]),
        compute=adapter.map.compute.report(),planning=pct_summary(measured),
        cold_first_query=records[0],warmup_queries=len(records)-len(measured),
        geometry_comparison=(None if not compare_geometry else dict(pairs=pairs,representative_routes=paths,
            native_complete_pairs=sum(p['native_complete'] for p in pairs),
            accepted_refinements=sum(p.get('refinement',{}).get('accepted',False) for p in pairs),
            refinement_ms=statistics([p['refinement']['elapsed_ms'] for p in pairs if p.get('refinement')]))),
        query_order=[dict(id=r['goal_id'],repeat=r['repeat'],reason=r['reason']) for r in records],
        scopes=dict(dataset='fixed point-cloud frames; sensor ray evidence only when origins are provided',
            mapping='input integration and map build are distinct online stages; not paper-exact Tp/Te',
            optimization='no independent PCT optimizer; To is null',
            cache='same committed map; native/cache reuse retained; warmup recorded and excluded',
            time='wall perf_counter; CUDA synchronized at stage boundaries; no RViz or robot motion'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--repeats',type=int,default=20)
    parser.add_argument('--warmup',type=int,default=1)
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--pct-root',type=Path)
    parser.add_argument('--compare-geometry',action='store_true',help='same-map baseline/refinement comparison; no robot motion')
    args=parser.parse_args()
    if args.repeats<1 or args.warmup<0:parser.error('positive repeats and nonnegative warmup required')
    root=args.pct_root
    if root is None:
        from ament_index_python.packages import get_package_share_directory
        root=Path(get_package_share_directory('pct_planner'))
    data,cloud,points,offsets,origins=load_dataset(args.dataset)
    result=run(data,points,offsets,origins,root,args.repeats,args.warmup,args.seed,args.compare_geometry)
    result.update(dataset_sha256=digest_file(args.dataset),points_sha256=digest_file(cloud),
        script_sha256=digest_file(__file__),platform=platform.platform(),repeats=args.repeats,seed=args.seed,
        cpu=platform.processor(),logical_cpus=os.cpu_count(),
        process_peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024.)
    try:
        gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version,memory.total',
            '--format=csv,noheader'],text=True,stderr=subprocess.DEVNULL,timeout=2)
        result['gpu']=gpu.strip().splitlines()
    except (OSError,subprocess.SubprocessError):result['gpu']=None
    import legbot_exploration
    package=Path(legbot_exploration.__file__).resolve().parent
    result['source_hashes']={p.name:digest_file(p) for p in sorted(package.glob('*.py'))}
    result['native_library_hashes']={str(p.relative_to(root)):digest_file(p)
        for p in sorted(root.rglob('*.so'))}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(args.output)


if __name__=='__main__':main()
