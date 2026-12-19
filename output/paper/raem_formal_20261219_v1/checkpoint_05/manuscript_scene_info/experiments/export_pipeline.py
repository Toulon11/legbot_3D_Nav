"""Publish only finalized, valid measured data; never repair a failed trial."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import tempfile
import numpy as np


def main():
    parser=argparse.ArgumentParser();parser.add_argument('result',type=Path);args=parser.parse_args()
    data=json.loads(args.result.read_text());g=data['comparison_metrics'];v=data['voxel_metrics'];p=data['pct_planning_metrics']
    assert data['finalized'] and data['settlement_state']=='complete'
    assert g['measurement_valid'] and data['comparison_conditions']['valid']
    assert v['measurement_valid'] and v['evaluator_dropped_frames']==0
    e=g['exploration_phase'];ve=v['exploration_phase']
    assert ve['sensor_window_valid'] and ve['geometry_status']=='complete' and v['geometry_status']=='complete'
    assert data['metadata']['localization_source']=='gazebo'
    assert data['metadata']['method']=='legbot_online_pct_ego_native'
    here=Path(__file__).resolve().parent;root=here.parent
    archive={k:data[k] for k in ['finalized','termination','settlement_state','returned_home','mission_success','metrics','accounting','comparison_metrics','voxel_metrics','comparison_conditions']}
    archive['pct_planning_metrics']={k:val for k,val in p.items() if k!='requests_detail'}
    archive['source']=dict(result=str(args.result.resolve()),sha256=hashlib.sha256(args.result.read_bytes()).hexdigest(),
        protocol=data['metadata']['comparison_protocol'],run_id=data['metadata']['run_id'],
        stage='pipeline_validation_single_run_not_formal_repeats')
    (here/'pipeline_trial.json').write_text(json.dumps(archive,ensure_ascii=False,indent=2)+'\n')
    values={
        'ExpTime':e['elapsed_sim_seconds'],'ExpDistance':e['path_length_xy_m'],
        'TotalTime':g['elapsed_sim_seconds'],'TotalDistance':g['path_length_xy_m'],
        'ReturnTime':g['elapsed_sim_seconds']-e['elapsed_sim_seconds'],
        'ReturnDistance':g['path_length_xy_m']-e['path_length_xy_m'],
        'GroundExp':100*e['coverage_ratio'],'GroundFinal':100*g['coverage_ratio'],
        'VoxelExp':100*ve['coverage_ratio'],'VoxelFinal':100*v['coverage_ratio'],
        'ReferenceVoxels':v['reference_occupied_voxels'],'Requests':p['requests'],
        'Complete':p['complete_successes'],'Partial':p['partial_usable'],
        'CompleteRate':100*p['complete_success_rate'],
        'QueryMean':p['query_total_ms']['mean'],'QueryPninetyfive':p['query_total_ms']['p95']}
    commands=['% Generated from a valid single pipeline run; no across-run means.']
    for k,val in values.items():
        text=str(int(val)) if k in ('Requests','Complete','Partial','ReferenceVoxels') else f'{val:.2f}'
        commands.append('\\newcommand{\\Measured'+k+'}{'+text+'}')
    commands.append('\\newcommand{\\MeasuredTninetyfive}{'+(
        f"{ve['coverage_threshold_sim_seconds']['0.95']:.2f} s" if '0.95' in ve['coverage_threshold_sim_seconds'] else '未达到')+'}')
    floor_rows=[]
    for floor in g['floors']:
        label={'floor_1':'一楼','floor_2':'二楼','floor_3':'三楼','floor_4':'四楼'}[floor['name']]
        floor_rows.append(f"{label} & {100*e['floor_coverage_ratio'][floor['name']]:.2f} & {100*floor['coverage_ratio']:.2f} \\\\")
    commands.append('\\newcommand{\\MeasuredFloorRows}{%\n'+'\n'.join(floor_rows)+'\n}')
    geometry=[]
    for threshold in (.05,.1,.2):
        phase=ve['surface_geometry'][str(threshold)];final=v['surface_geometry'][str(threshold)]
        geometry.append(f"{threshold*100:.0f} & {phase['precision']*100:.2f} & {phase['recall']*100:.2f} & {phase['f1']*100:.2f} & {final['f1']*100:.2f} \\\\")
    commands.append('\\newcommand{\\MeasuredGeometryRows}{%\n'+'\n'.join(geometry)+'\n}')
    timing=[]
    for label,key in [('请求总延迟','query_total_ms'),('含原生搜索的请求','search_only_ms')]:
        row=p[key];timing.append(f"{label} & {row['count']} & {row['mean']:.2f} & {row['median']:.2f} & {row['p95']:.2f} \\\\")
    commands.append('\\newcommand{\\MeasuredTimingRows}{%\n'+'\n'.join(timing)+'\n}')
    (here/'pipeline_values.tex').write_text('\n'.join(commands)+'\n')
    gt=np.array([x['sim_seconds'] for x in g['curve']]);gd=np.array([x['path_length_xy_m'] for x in g['curve']]);gc=np.array([x['coverage_ratio']*100 for x in g['curve']])
    start=ve['boundary_stamp']-ve['elapsed_sim_seconds']
    assert abs(start-(v['sensor_stamp']-v['elapsed_sim_seconds']))<1e-6
    vc=sorted([(x['sensor_stamp']-start,x['coverage_ratio']*100) for x in v['curve'] if x['sensor_stamp']>=start]+[(e['elapsed_sim_seconds'],ve['coverage_ratio']*100)])
    vt=np.array([x[0] for x in vc]);vv=np.array([x[1] for x in vc]);vd=np.interp(vt,gt,gd)
    with (here/'pipeline_measured_curves.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['metric','sim_seconds','actual_path_xy_m','coverage_percent'])
        for label,t,d,c in [('ground',gt,gd,gc),('3D',vt,vd,vv)]:writer.writerows(zip([label]*len(t),t,d,c))
    os.environ.setdefault('MPLCONFIGDIR',str(Path(tempfile.gettempdir())/'legbot_pipeline_paper_mpl'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(fname=str(root/'fonts/FandolHei-Regular.otf'))
    plt.rcParams.update({'font.size':8.5,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':3})
    fig,axes=plt.subplots(1,2,figsize=(7.1,2.55));fig.subplots_adjust(left=.075,right=.985,bottom=.22,top=.91,wspace=.22)
    for ax,ground_x,voxel_x,edge,last,label in [(axes[0],gt,vt,e['elapsed_sim_seconds'],g['elapsed_sim_seconds'],'(a) 仿真时间 (s)'),(axes[1],gd,vd,e['path_length_xy_m'],g['path_length_xy_m'],'(b) 实际水平路程 (m)')]:
        ax.plot(ground_x,gc,color='#087F8C',lw=1.4,label='地面命中覆盖')
        ax.plot(voxel_x,vv,color='#7552A3',lw=1.4,label='三维参考体素覆盖')
        ax.axhline(95,color='#657281',ls='--',lw=.7);ax.axvspan(edge,last,color='#E9EDF1');ax.axvline(edge,color='#657281',ls=':',lw=.8)
        ax.set_ylim(0,101);ax.set_xlim(0,last*1.015);ax.grid(color='#DDE3E8',lw=.4);ax.set_axisbelow(True)
        ax.set_xlabel(label,fontproperties=font);ax.set_ylabel('覆盖率 (%)',fontproperties=font)
        ax.text(.97,.09,'灰色区域：返航',ha='right',transform=ax.transAxes,fontproperties=font,fontsize=8,color='#59636C')
    axes[0].legend(prop=font,fontsize=8,loc='lower right',bbox_to_anchor=(1.,.14),frameon=False)
    for suffix in ('pdf','svg','png'):fig.savefig(root/'figures'/('experiment_pipeline_coverage.'+suffix),dpi=260,facecolor='white')
    plt.close(fig)
    print(json.dumps(dict(run=archive['source']['run_id'],values=values),ensure_ascii=False))


if __name__=='__main__':main()
