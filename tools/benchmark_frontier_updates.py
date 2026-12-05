"""Paired cluster update replay; --reference-root owns a frozen reference_mapping package.

This is a synthetic CPU benchmark, never a robot-motion or task-time result.
Representatives, identities, members, physical aliases and invalidated spatial
buckets are compared after every update. No profiler runs inside timed sections.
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
from legbot_exploration.fixed_layer_map import FixedLayerMap, MapSettings
from legbot_exploration.pct_frontier_index import Boundary


def replay(factory, settings, boundary, size, scenario):
    m=factory(settings(compute_backend='cpu',resolution=.2,block_size=32))
    catalog=m.frontier_index;layer=catalog.add_slice(0)
    timings=[];states=[];work=[]
    if scenario=='split_merge':
        initial={(x,y):0. for x in range(-size//2,size//2) for y in (0,1)}
        updates=[{(0,0):None,(0,1):None},{(0,0):0.},{(0,1):0.}]
    else:
        initial={(x,0):0. for x in range(-size//2,size//2)}
        end=size//2
        updates=[{(end,0):0.},{(3,0):.2},{(5,0):0.},{(end,0):None}]
    for step,changes in enumerate([initial,*updates]):
        layer.revision+=1;layer.changed_clusters=set();layer.stale_observers=set()
        identity=2 if scenario=='small_changes' and step==3 else 1
        replacements={xy:{} if h is None else {
            (0,*xy,(100,100,1)):boundary(h,((100,100,h,identity),))} for xy,h in changes.items()}
        began=time.perf_counter()
        counters,changed,_,_=layer._replace_boundaries(replacements)
        layer.last_work.update(counters)
        catalog.commit([(layer,(changed,set(),set()))])
        timings.append(1000*(time.perf_counter()-began));work.append(dict(counters))
        # Frozen public state, outside the measured interval.
        states.append(dict(
            nodes=dict(layer.nodes),membership=dict(catalog.membership),
            clusters={cid:{key:c[key] for key in ('members','tiles','revision','frontier','cell','gain','cells','display')}
                      for cid,c in catalog.clusters.items()},
            fragments={frozenset(nodes) for nodes in layer.components.fragments.values()},
            stale_fragments={frozenset(previous_fragments[fid]) for fid,_ in layer.stale_observers
                             if fid in previous_fragments} if step else set(),
            spatial={tile:set(ids) for tile,ids in catalog.physical_tasks()[1].items()},
            aliases=dict(catalog.duplicate_groups)))
        previous_fragments={fid:set(nodes) for fid,nodes in layer.components.fragments.items()}
    return timings,states,work


def main():
    p=argparse.ArgumentParser();p.add_argument('--reference-root',type=Path,required=True)
    p.add_argument('--sizes',type=int,nargs='+',default=[1000,8000,32000])
    p.add_argument('--repeats',type=int,default=3);p.add_argument('--json',type=Path,required=True)
    args=p.parse_args()
    if args.repeats<1 or any(n<16 or n%2 for n in args.sizes):p.error('positive repeats and even sizes >=16 required')
    sys.path.insert(0,str(args.reference_root.resolve()))
    old_map=importlib.import_module('reference_mapping.fixed_layer_map')
    old_boundary=importlib.import_module('reference_mapping.pct_frontier_index').Boundary
    factories={'before':(old_map.FixedLayerMap,old_map.MapSettings,old_boundary),
               'after':(FixedLayerMap,MapSettings,Boundary)}
    # Dataclass classes belong to independent packages; compare their values.
    def comparable(state):
        return dict(state,nodes={k:(v.height,v.sources,v.layer) for k,v in state['nodes'].items()})
    records=[];equal_frames=0
    for size in args.sizes:
        for scenario in ('small_changes','split_merge'):
            for trial in range(args.repeats):
                paired={}
                for variant in (('before','after') if trial%2==0 else ('after','before')):
                    gc.collect();paired[variant]=replay(*factories[variant],size,scenario)
                for step,(a,b) in enumerate(zip(paired['before'][1],paired['after'][1])):
                    a,b=comparable(a),comparable(b)
                    for key in a:
                        assert a[key]==b[key],(size,scenario,trial,step,key)
                    equal_frames+=1
                    records.append(dict(size=size,scenario=scenario,trial=trial,step=step,
                        before_ms=paired['before'][0][step],after_ms=paired['after'][0][step],
                        work=paired['after'][2][step]))
            print(f'equal size={size} scenario={scenario}',flush=True)
    summary=[]
    for size in args.sizes:
        for scenario in ('small_changes','split_merge'):
            for step in sorted({r['step'] for r in records if r['scenario']==scenario}):
                rows=[r for r in records if r['size']==size and r['scenario']==scenario and r['step']==step]
                before=statistics.median(r['before_ms'] for r in rows);after=statistics.median(r['after_ms'] for r in rows)
                summary.append(dict(size=size,scenario=scenario,step=step,before_ms=before,after_ms=after,
                                    reduction_percent=100*(1-after/before)))
    result=dict(scope='CPU synthetic cluster update plus catalog commit; no cProfile or motion; timings include initial construction.',
                equal_frames=equal_frames,summary=summary,records=records)
    args.json.parent.mkdir(parents=True,exist_ok=True);args.json.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
