#!/usr/bin/env python3
"""Render paper panels from the archived third formal building trial."""
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import sys

import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/legbot_opening_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_file = Path('/home/likai/Desktop/论文撰写/中文初稿/fonts/FandolHei-Regular.otf')
font_manager.fontManager.addfont(str(font_file))
FONT = font_manager.FontProperties(fname=str(font_file)).get_name()
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = next(parent for parent in Path(__file__).resolve().parents if (parent/'src/legbot_exploration').is_dir())
OUT = Path(__file__).resolve().parent
TRIAL = ROOT/'log/raem_formal_20261219_v1/attempts/building_03_ours/attempt_0001/trial'
RESULT = TRIAL/'results/20261219T121018Z_1d192deb.json'
TRACE = RESULT.with_suffix('.trajectory.csv')
LOG = next((TRIAL/'roslogs').glob('combined_exploration_cpp*.log'))
PROTOCOL = TRIAL/'protocol.json'
BG = '#20272d'
FOREGROUND = '#f3f5f7'
GREEN = '#33e4b0'
ORANGE = '#ffb13d'
PURPLE = '#df79ed'

plt.rcParams.update({'font.family':FONT,'font.size':10,'axes.labelsize':9,
                     'pdf.fonttype':42,'ps.fonttype':42,'axes.unicode_minus':False,
                     'figure.facecolor':BG,'axes.facecolor':BG,'savefig.facecolor':BG,
                     'text.color':FOREGROUND,'axes.labelcolor':FOREGROUND,
                     'xtick.color':'#c9d4dd','ytick.color':'#c9d4dd','axes.edgecolor':'#8293a0'})


def read_run():
    result=json.loads(RESULT.read_text());protocol=json.loads(PROTOCOL.read_text())
    assert result['termination']=='controller_complete' and result['settlement_state']=='complete'
    assert result['voxel_metrics']['return_success'] is True
    assert protocol['localization_source']=='gazebo' and not protocol['enable_ground_lidar']
    rows=list(csv.DictReader(TRACE.open()))
    times=np.array([float(r['stamp_sim']) for r in rows])
    xyz=np.array([[float(r[k]) for k in ('x','y','z')] for r in rows])
    phases=np.array([r['phase'] for r in rows])
    ground=Path(result['metadata']['reference_file'])
    geometry=ground.with_name(ground.name.removeprefix('ground_'))
    with np.load(geometry,allow_pickle=False) as data:
        triangles=data['triangles'].copy();meta=json.loads(str(data['metadata']))
    for name,digest in meta['assets'].items():
        assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest
    return result,protocol,times,xyz,phases,triangles,geometry


def cross_section(triangles,axis,height):
    indices=[i for i in range(3) if i!=axis]
    segments=[]
    for triangle in triangles:
        if not triangle[:,axis].min()<height<triangle[:,axis].max():
            continue
        hits=[]
        for a,b in zip(triangle,np.roll(triangle,-1,axis=0)):
            if (a[axis]-height)*(b[axis]-height)<0:
                hit=a+(b-a)*((height-a[axis])/(b[axis]-a[axis]))
                hits.append(hit[indices])
        if len(hits)==2:segments.append(hits)
    return np.asarray(segments)


def save(fig,name):
    for ext in ('pdf','png'):
        fig.savefig(OUT/f'{name}.{ext}',dpi=330,bbox_inches='tight',pad_inches=.10)
    plt.close(fig)


def decorate(ax):
    ax.tick_params(labelsize=8,length=3)
    ax.grid(color='#91a1b0',alpha=.14,lw=.5)
    for spine in ax.spines.values():spine.set_color('#6b7c88')


def goal_record(goal_id):
    lines=LOG.read_text().splitlines()
    index=next(i for i,line in enumerate(lines) if f'Route goal={goal_id} ' in line)
    route=lines[index]
    diagnostic_line=next(line for line in lines[index+1:index+4] if 'Goal diagnostic:' in line)
    diagnostic=json.loads(diagnostic_line.split('Goal diagnostic: ',1)[1])
    frontier=np.array([float(v) for v in re.search(r'frontier=\(([^)]+)\)',route)[1].split(',')])
    observation=np.array([float(v) for v in re.search(r'observation=\(([^)]+)\)',route)[1].split(',')])
    selected=next(line for line in lines[index+1:index+5] if 'Distance band selected' in line)
    assert 'partial=false' in selected
    reached=next(line for line in lines[index+1:] if f'Frontier goal reached: {observation[0]:.2f}, {observation[1]:.2f}' in line)
    assert diagnostic['goal_id']==goal_id
    return dict(goal_id=goal_id,frontier=frontier.tolist(),observation=observation.tolist(),diagnostic=diagnostic,
                source_lines=dict(route=index+1,diagnostic=lines.index(diagnostic_line)+1,
                                  selected=lines.index(selected)+1,reached=lines.index(reached)+1),
                route_length=float(re.search(r' length=([\d.]+)',selected)[1]))


def stairs(times,xyz,triangles):
    # First ascent. The curve is the measured BODY position, never a generated path.
    mask=(times>=383)&(times<=422)
    points=xyz[mask];lateral=float(np.median(points[:,0]))
    segments=cross_section(triangles,0,lateral)
    keep=(segments[:,:,0].max(1)>=-4.6)&(segments[:,:,0].min(1)<=6.6)&(segments[:,:,1].min(1)>-.25)&(segments[:,:,1].max(1)<2.18)
    segments=segments[keep]
    # Project exact static mesh slice into longitudinal distance from world Y=6.2.
    geometry=segments.copy();geometry[:,:,0]=6.2-geometry[:,:,0]
    fig,ax=plt.subplots(figsize=(6.4,3.7))
    fig.subplots_adjust(left=.10,right=.98,bottom=.22,top=.83)
    ax.add_collection(LineCollection(geometry,colors='#9ba8ac',linewidths=1.05,zorder=1))
    ax.plot(6.2-points[:,1],points[:,2],lw=2.7,color=GREEN,zorder=4)
    for k in (0,-1):ax.scatter(6.2-points[k,1],points[k,2],s=38,facecolors=GREEN,edgecolors=FOREGROUND,zorder=5)
    for k in (85,170):
        if k+10<len(points):
            ax.annotate('',xy=(6.2-points[k+10,1],points[k+10,2]),xytext=(6.2-points[k,1],points[k,2]),arrowprops=dict(arrowstyle='-|>',color=GREEN,lw=1.5))
    ax.set(xlim=(-.3,10.9),ylim=(-.13,2.10),xlabel='纵向坐标 6.2 - Y（m）',ylabel='世界高度 Z（m）')
    ax.text(.02,.88,'一楼 → 二楼',transform=ax.transAxes,fontsize=12,weight='bold')
    ax.text(.98,.08,'机身轨迹与踏面保持高度差',transform=ax.transAxes,ha='right',fontsize=8.5,color='#d6e0e6')
    decorate(ax)
    ax.legend(handles=[Line2D([],[],color=GREEN,lw=2.5,label='实测机身轨迹'),
                       Line2D([],[],color='#9ba8ac',lw=1,label='静态几何截面')],
              loc='upper center',bbox_to_anchor=(.5,-.24),ncol=2,frameon=False,labelcolor=FOREGROUND,fontsize=9)
    fig.suptitle('(b) 楼梯区域的实际跨层通过',x=.10,y=.96,ha='left',fontsize=13,weight='bold')
    save(fig,'b_stair_traversal')
    return dict(stamp_sim=[float(times[mask][0]),float(times[mask][-1])],
                lateral_slice_world_x=lateral,body_xyz_first=points[0].tolist(),body_xyz_last=points[-1].tolist(),
                explanation='Actual body-height trajectory and an exact static-mesh cross-section; not online G/C or the PCT graph.')


def observer(times,xyz,triangles):
    record=goal_record(68);diagnostic=record['diagnostic'];start=np.array([diagnostic['start_x'],diagnostic['start_y']])
    goal=np.array(record['observation']);frontier=np.array(record['frontier']);sent=diagnostic['input_stamp']/1e9
    end=int(np.flatnonzero((times>sent)&(np.linalg.norm(xyz[:,:2]-goal,axis=1)<.15))[0])
    mask=(times>=sent)&(times<=times[end]);points=xyz[mask]
    fig,ax=plt.subplots(figsize=(5.5,4.8));fig.subplots_adjust(left=.12,right=.98,bottom=.24,top=.88)
    # Floor-three static geometry. It provides context, not observed coverage.
    normal=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]);horizontal=normal[:,2]/(np.linalg.norm(normal,axis=1)+1e-20)>.985
    floor=horizontal&(abs(triangles[:,:,2]-2.96).max(axis=1)<.08)
    ax.add_collection(PolyCollection(triangles[floor,:,:2],facecolors='#34454f',edgecolors='none',zorder=1))
    walls=cross_section(triangles,2,3.31)
    ax.add_collection(LineCollection(walls,colors='#bec9cf',linewidths=1.4,zorder=2))
    ax.plot(points[:,0],points[:,1],lw=2.8,color=GREEN,zorder=4)
    ax.plot([goal[0],frontier[0]],[goal[1],frontier[1]],ls='--',lw=1.2,color=PURPLE,alpha=.9,zorder=3)
    ax.scatter(*start,s=46,c='#91c9ff',edgecolors='white',zorder=5)
    ax.scatter(*goal,s=70,c=ORANGE,edgecolors='white',zorder=5)
    ax.scatter(*frontier,s=78,c=PURPLE,marker='D',edgecolors='white',zorder=5)
    for xy,text,offset in [(start,'下发时机身位置',(-92,-24)),(goal,'观测站位',(-15,22)),(frontier,'日志前沿代表点',(-15,-31))]:
        ax.annotate(text,xy=xy,xytext=offset,textcoords='offset points',fontsize=9,
                    arrowprops=dict(arrowstyle='-',color='#d1dce4',lw=.6),color=FOREGROUND)
    ax.set(xlim=(4.15,8.45),ylim=(4.45,7.95),xlabel='世界 X（m）',ylabel='世界 Y（m）');ax.set_aspect('equal');decorate(ax)
    fig.suptitle('(c) 前沿观测站位与实际接近',x=.12,y=.98,ha='left',fontsize=13,weight='bold')
    ax.legend(handles=[Line2D([],[],color=GREEN,lw=2.5,label='实测接近轨迹'),
                       Line2D([],[],color=PURPLE,lw=1.1,ls='--',label='站位至目标方向')],
              loc='upper center',bbox_to_anchor=(.5,-.24),ncol=2,frameon=False,labelcolor=FOREGROUND,fontsize=8.5)
    save(fig,'c_observation_stance')
    record.update(stamp_sim=[sent,float(times[end])],reached_body_xyz=xyz[end].tolist(),
                  explanation='Archived dispatched stance/frontier coordinates plus measured body trajectory; dashed line indicates target direction. Static geometry is background, not the online observed map.')
    return record


def returning(times,xyz,phases,triangles,protocol,result):
    points=xyz[phases=='return'];assert len(points)>100
    fig=plt.figure(figsize=(6.4,5.4));ax=fig.add_subplot(111,projection='3d')
    for floor in protocol['floors']:
        height=floor['height'];segments=cross_section(triangles,2,height+.35)
        # Use plane sections as sparse architectural context, with real world Z.
        for seg in segments:
            ax.plot(seg[:,0],seg[:,1],zs=height+.35,color='#697d8c',lw=.45,alpha=.34,zorder=1)
    ax.plot(points[:,0],points[:,1],points[:,2],color=ORANGE,lw=2.3,zorder=5)
    for height in (4.6,3.1,1.65,.40):
        k=int(np.argmin(abs(points[:,2]-height)));p=points[k]
        ax.scatter(*p,s=18,c=ORANGE,depthshade=False,zorder=7)
    ax.scatter(*points[0],s=40,c='#91c9ff',edgecolors='white',depthshade=False,zorder=10)
    ax.scatter(*points[-1],s=86,c=GREEN,marker='*',edgecolors='white',depthshade=False,zorder=10)
    ax.text(*points[0]+np.array([0,0,.48]),'四楼返航起点',fontsize=9,color=FOREGROUND,zorder=10)
    ax.text(*points[-1]+np.array([0,0,-.25]),'起点停车',fontsize=9,color=FOREGROUND,zorder=10)
    ax.view_init(elev=24,azim=-125);ax.set_proj_type('ortho');ax.set_box_aspect((1,1,.54))
    ax.set(xlim=(-11,10),ylim=(-11,12),zlim=(-.3,5.5),xlabel='世界 X（m）',ylabel='世界 Y（m）',zlabel='机身 Z（m）')
    ax.tick_params(labelsize=8,pad=1)
    for axis in (ax.xaxis,ax.yaxis,ax.zaxis):
        axis.set_pane_color((.125,.153,.176,1));axis._axinfo['grid']['color']=(.55,.65,.72,.10)
        axis.label.set_color(FOREGROUND)
    ax.set_zticks([.32,1.78,3.28,4.75],labels=['1楼','2楼','3楼','4楼'])
    fig.subplots_adjust(left=0,right=1,bottom=.08,top=.88)
    fig.suptitle('(d) 四楼至起点的跨层返航',x=.08,y=.97,ha='left',fontsize=13,weight='bold')
    fig.legend(handles=[Line2D([],[],color=ORANGE,lw=2.5,label='实测返航轨迹'),
                        Line2D([],[],color='#697d8c',lw=1,label='静态几何轮廓')],
               loc='lower center',bbox_to_anchor=(.5,.015),ncol=2,frameon=False,labelcolor=FOREGROUND,fontsize=9)
    save(fig,'d_cross_floor_return')
    home=np.array(protocol['spawn_ground']);final=points[-1]
    return dict(return_attempted=result['comparison_metrics']['return_attempted'],
                return_success=result['voxel_metrics']['return_success'],
                stamp_sim=[float(times[phases=='return'][0]),float(times[phases=='return'][-1])],
                home_ground_xyz=home.tolist(),last_body_xyz=final.tolist(),
                last_body_xy_distance_from_home_m=float(np.linalg.norm(final[:2]-home[:2])),
                explanation='All recorded return-phase body samples, unmodified. Static mesh sections are architectural context, not an online map or observed coverage.')


def main():
    result,protocol,times,xyz,phases,triangles,geometry=read_run()
    panels=dict(b=stairs(times,xyz,triangles),c=observer(times,xyz,triangles),
                d=returning(times,xyz,phases,triangles,protocol,result))
    sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
             for p in (RESULT,TRACE,LOG,PROTOCOL,geometry)}
    manifest=dict(run_id=RESULT.stem,formal_scene='BuildingCrossLayerTest.sdf',trial=3,
                  method='ours',localization_source='gazebo',single_lidar=True,
                  visual_type='recorded trial visualization with static geometry context',
                  sources=sources,panels=panels,
                  overall_screenshot=dict(source='/home/likai/Pictures/自主探索项目/完整跨层1.png',
                                          relation_to_trial='Run identity is not established for the supplied screenshot.'),
                  full_coverage_success=result['voxel_metrics']['full_window_coverage_and_return_success'])
    (OUT/'sources.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    print('Created',OUT)

if __name__=='__main__':main()
