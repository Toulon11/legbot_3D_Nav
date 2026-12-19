#!/usr/bin/env python3
"""Export the approved single-run paper tables and unsmoothed measured curves."""
from pathlib import Path
import json, csv, os, tempfile
import numpy as np
os.environ.setdefault('MPLCONFIGDIR',str(Path(tempfile.gettempdir())/'legbot_paper_v15_mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

ROOT=Path(__file__).resolve().parents[1]
DATA=Path(__file__).resolve().parent
A=json.loads((DATA/'trial_v15_excerpt.json').read_text())
G=A['comparison_metrics'];V=A['voxel_metrics'];P=A['pct_planning_metrics'];E=G['exploration_phase']
assert A['source']['localization_source']=='gazebo'
assert A['finalized'] and G['measurement_valid']
assert V['evaluator_dropped_frames']==33 and not V['measurement_valid']
assert P['requests']==sum(P['reasons'].values())==199
vals={
 'ExpTime':E['elapsed_sim_seconds'],'ExpDistance':E['path_length_xy_m'],
 'ReturnTime':G['elapsed_sim_seconds']-E['elapsed_sim_seconds'],
 'ReturnDistance':G['path_length_xy_m']-E['path_length_xy_m'],
 'TotalTime':G['elapsed_sim_seconds'],'TotalDistance':G['path_length_xy_m'],
 'GroundExp':100*E['coverage_ratio'],'GroundTotal':100*G['coverage_ratio'],
 'VoxelExp':100*V['exploration_phase']['coverage_ratio'],'VoxelTotal':100*V['coverage_ratio'],
 'QueryMean':P['query_total_ms']['mean'],'QueryMedian':P['query_total_ms']['median'],
 'QueryPninetyfive':P['query_total_ms']['p95'],'SearchMean':P['search_only_ms']['mean'],
 'RouteMean':P['complete_path_length_xyz_m']['mean'],'CurvatureMean':P['complete_path_mean_curvature_m_inv']['mean'],
 'CompleteRate':100*P['complete_success_rate']}
(DATA/'v15_values.tex').write_text('% Generated from trial_v15_excerpt.json; single run, no across-run variance.\n'+
 ''.join('\\newcommand{\\Trial'+k+'}{'+f'{v:.2f}'+'}\n' for k,v in vals.items()))
rows=[]
for f in G['floors']:
 name={'floor_1':'一楼','floor_2':'二楼','floor_3':'三楼','floor_4':'四楼'}[f['name']]
 rows.append(f"{name} & {100*E['floor_coverage_ratio'][f['name']]:.2f} & {100*f['coverage_ratio']:.2f} \\\\")
rows.append('总计 & '+f"{100*E['coverage_ratio']:.2f} & {100*G['coverage_ratio']:.2f} \\\\")
(DATA/'v15_floor_rows.tex').write_text('\n'.join(rows)+'\n')
with (DATA/'v15_values.tex').open('a') as f:f.write('\\newcommand{\\TrialFloorRows}{%\n'+'\n'.join(rows)+'\n}\n')
rows=[]
for label,key in [('请求总延迟','query_total_ms'),('原生搜索调用','search_only_ms')]:
 q=P[key];rows.append(f"{label} & {q['count']} & {q['mean']:.2f} & {q['median']:.2f} & {q['p95']:.2f} \\\\")
(DATA/'v15_timing_rows.tex').write_text('\n'.join(rows)+'\n')
with (DATA/'v15_values.tex').open('a') as f:f.write('\\newcommand{\\TrialTimingRows}{%\n'+'\n'.join(rows)+'\n}\n')

GT=np.asarray([r['sim_seconds'] for r in G['curve']]);GL=np.asarray([r['path_length_xy_m'] for r in G['curve']]);GC=np.asarray([100*r['coverage_ratio'] for r in G['curve']])
# A recorded boundary snapshot is a real measurement, not interpolated coverage.
i=np.searchsorted(GT,E['elapsed_sim_seconds']);GT=np.insert(GT,i,E['elapsed_sim_seconds']);GL=np.insert(GL,i,E['path_length_xy_m']);GC=np.insert(GC,i,100*E['coverage_ratio'])
start=V['exploration_phase']['boundary_stamp']-V['exploration_phase']['elapsed_sim_seconds']
assert abs(start-(V['sensor_stamp']-V['elapsed_sim_seconds']))<1e-6
VC=[(r['sensor_stamp']-start,100*r['coverage_ratio']) for r in V['curve'] if r['sensor_stamp']>=start]
VC.append((E['elapsed_sim_seconds'],100*V['exploration_phase']['coverage_ratio']));VC=sorted(VC)
VT=np.asarray([0.]+[r[0] for r in VC]);VV=np.asarray([0.]+[r[1] for r in VC]);VL=np.interp(VT,GT,GL)
for name,t,d,c,valid in [('ground',GT,GL,GC,True),('voxel_diagnostic',VT,VL,VV,False)]:
 with (DATA/(name+'_curve.csv')).open('w',newline='') as f:
  w=csv.writer(f);w.writerow(['elapsed_sim_s','path_xy_m','coverage_percent','measurement_valid'])
  w.writerows(zip(t,d,c,[valid]*len(t)))

fp=FontProperties(fname=str(ROOT/'fonts/FandolHei-Regular.otf'))
plt.rcParams.update({'font.size':8.5,'axes.labelsize':9,'xtick.labelsize':8,'ytick.labelsize':8,
 'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':3,'svg.fonttype':'none',
 'axes.unicode_minus':False,'axes.linewidth':.6})
for name,t,d,c,color,invalid in [
 ('experiment_ground_coverage',GT,GL,GC,'#13857D',False),
 ('experiment_voxel_diagnostic',VT,VL,VV,'#B77527',True)]:
 fig,axes=plt.subplots(1,2,figsize=(7.10,2.52))
 fig.subplots_adjust(left=.085,right=.985,bottom=.24,top=.86 if invalid else .92,wspace=.26)
 for ax,x,boundary,end,label,panel in zip(axes,[t,d],[E['elapsed_sim_seconds'],E['path_length_xy_m']],
   [G['elapsed_sim_seconds'],G['path_length_xy_m']],['探索与返航时间 (s)','实际行走距离 (m)'],['(a)','(b)']):
  ax.axvspan(boundary,end,color='#EDF0F3',zorder=0)
  ax.axhline(95,color='#707982',lw=.85,ls=(0,(4,3)),zorder=1)
  ax.axvline(boundary,color='#7162A7',lw=.9,ls=(0,(2,2)),zorder=1)
  ax.plot(x,c,color=color,lw=1.45,ls=(0,(5,2)) if invalid else '-',zorder=2)
  ax.scatter([x[-1]],[c[-1]],color=color,s=13,zorder=3)
  ax.set_ylim(0,102);ax.set_xlim(0,end*1.025);ax.set_yticks([0,25,50,75,95])
  ax.grid(axis='y',color='#DDE3E8',linewidth=.45,zorder=0)
  ax.set_xlabel(panel+' '+label,fontproperties=fp,fontsize=9)
  ax.set_ylabel('三维体素覆盖率 (%)' if invalid else '实测地面覆盖率 (%)',fontproperties=fp,fontsize=9)
  ax.text(.97,.1,'灰色区域：返航',transform=ax.transAxes,ha='right',color='#59636C',fontproperties=fp,fontsize=8)
  ax.text(.97,.96,'95% 标准',transform=ax.transAxes,ha='right',color='#59636C',fontproperties=fp,fontsize=8)
 if invalid:fig.text(.5,.975,'单次诊断数据：评测丢帧 33 帧，三维测量无效',ha='center',va='top',fontproperties=fp,fontsize=9,color='#965600')
 for suffix in ['pdf','svg','png']:fig.savefig(ROOT/'figures'/f'{name}.{suffix}',dpi=260,facecolor='white')
 plt.close(fig)
(DATA/'derived_values.json').write_text(json.dumps(dict(values=vals,source=A['source'],voxel_clock_start_sim_s=start,curve_processing='No coverage smoothing; recorded phase snapshot inserted; path at voxel timestamps interpolated from measured ground curve; pre-start zero observations omitted.'),ensure_ascii=False,indent=2)+'\n')
print('Exported values, tables and two measured coverage figures.')
