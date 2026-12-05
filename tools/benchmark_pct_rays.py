"""Paired real-ray traversal: include device transfer and native compression."""
import argparse,json,time
from pathlib import Path
import numpy as np
from _legbot_layer_kernels import trace_free_columns
from legbot_exploration.batch_compute import BatchCompute
from legbot_exploration.fixed_layer_map import MapSettings

def main():
    p=argparse.ArgumentParser();p.add_argument('--json',type=Path,required=True)
    p.add_argument('--repeats',type=int,default=5);args=p.parse_args()
    if args.repeats<1:p.error('positive repeats required')
    rng=np.random.default_rng(812);origin=np.array([.13,-.27,.71]);records=[];summary=[]
    backends={mode:BatchCompute(MapSettings(compute_backend=mode)) for mode in ('cpu','cuda','auto')}
    for resolution in (.1,.2):
        for size in (128,1024,8192,32768,100000):
            directions=rng.normal(size=(size,3));directions/=np.linalg.norm(directions,axis=1)[:,None]
            points=(origin+directions*rng.uniform(.1,12.,(size,1))).astype(np.float32)
            inputs=(points,origin,resolution,.03,-.07,.02,5.,2_000_000)
            expected=trace_free_columns(*inputs)
            for batch in backends.values():assert batch.trace_free_columns(trace_free_columns,*inputs)==expected
            for trial in range(args.repeats):
                modes=('cpu','cuda','auto') if trial%2==0 else ('auto','cuda','cpu')
                for mode in modes:
                    begin=time.perf_counter();result=backends[mode].trace_free_columns(trace_free_columns,*inputs)
                    elapsed=1000*(time.perf_counter()-begin)
                    assert result==expected,(resolution,size,mode)
                    records.append(dict(resolution=resolution,size=size,trial=trial,mode=mode,total_ms=elapsed,
                        phase=backends[mode].report()['phases']['trace_free_columns']))
            row=dict(resolution=resolution,rays=size,columns=len(expected))
            for mode in backends:
                values=[r['total_ms'] for r in records if r['resolution']==resolution and r['size']==size and r['mode']==mode]
                row[mode]=dict(median_ms=float(np.median(values)),p95_ms=float(np.percentile(values,95)))
            summary.append(row);print(json.dumps(row),flush=True)
    output=dict(protocol='Prewarmed alternating CPU/CUDA/auto; same measured endpoints, full result equality; includes compression and transfers.',
                repeats=args.repeats,summary=summary,records=records)
    args.json.parent.mkdir(parents=True,exist_ok=True);args.json.write_text(json.dumps(output,indent=2)+'\n')
if __name__=='__main__':main()
