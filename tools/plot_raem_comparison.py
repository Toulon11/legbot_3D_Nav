#!/usr/bin/env python3
"""Scientific coverage/time and coverage/distance plots from frozen CSV exports."""
import argparse
import csv
from collections import defaultdict
import json
import os
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('summary',type=Path)
    p.add_argument('--output',type=Path)
    args=p.parse_args();out=args.output or args.summary/'figures';out.mkdir(parents=True,exist_ok=True)
    os.environ.setdefault('MPLCONFIGDIR',str(Path('/tmp')/'legbot_raem_matplotlib'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    with (args.summary/'raem_representative_curves.csv').open(encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    summary=json.loads((args.summary/'raem_comparison.json').read_text())
    scenes={(t['condition_sha256'],t['experiment_stage']):t['scene'] for t in summary['tables']}
    groups=defaultdict(list)
    for r in rows:groups[(r['condition_sha256'],r['experiment_stage'])].append(r)
    report=[]
    for (condition,stage),data in sorted(groups.items()):
        for ykey,label in [('relative_occupied_coverage','Relative occupied volume (%)'),
                           ('fixed_reference_3d_coverage','3D surface coverage (%)')]:
            fig,axes=plt.subplots(1,2,figsize=(10,4),constrained_layout=True)
            plotted=False;used={}
            for method in ('ours','TARE','FAEL','HPHS'):
                samples=[r for r in data if r['method']==method and r.get(ykey)]
                samples.sort(key=lambda r:float(r['elapsed_sim_seconds']))
                if not samples:continue
                used[method]=samples[0]['run_id'];plotted=True
                for axis,xkey in zip(axes,('elapsed_sim_seconds','actual_xy_distance_m')):
                    points=[r for r in samples if r.get(xkey)]
                    axis.plot([float(r[xkey]) for r in points],
                              [100*float(r[ykey]) for r in points],label=method,linewidth=1.6)
            if plotted:
                for axis,xlabel in zip(axes,('Exploration time (simulation s)','Actual XY travel distance (m)')):
                    axis.set_xlabel(xlabel);axis.set_ylabel(label);axis.grid(alpha=.25)
                    axis.legend();axis.set_xlim(left=0);axis.set_ylim(bottom=0)
                scene=scenes[(condition,stage)]
                fig.suptitle(f'{Path(scene).stem} / {stage}: representative trials',fontsize=10)
                filename=f'{condition[:12]}_{stage}_{ykey}'
                for suffix in ('png','pdf'):fig.savefig(out/(filename+'.'+suffix),dpi=180)
                report.append(dict(condition_sha256=condition,stage=stage,coverage=ykey,
                                   scene=scene,source_run_ids=used,file_stem=filename))
            plt.close(fig)
    (out/'plot_manifest.json').write_text(json.dumps(dict(figures=report,
        status='generated' if report else 'no_eligible_representative_curves',
        rule='no best-run selection, fabricated completion, extrapolation or 100-percent clipping'),indent=2)+'\n')
    print(json.dumps(dict(figures=len(report),output=str(out.resolve()))))


if __name__=='__main__':main()
