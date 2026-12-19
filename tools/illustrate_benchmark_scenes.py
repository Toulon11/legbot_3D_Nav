#!/usr/bin/env python3
"""Draw static scene geometry from the frozen benchmark assets, not run maps."""
from pathlib import Path
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'output/paper/raem_formal_20261219_v1/checkpoint_05/manuscript_scene_info'


def scene(key):
    record = next((ROOT/'log/raem_formal_20261219_v1/attempts'/f'{key}_01_ours').glob('*/trial/results/*.json'))
    raw = json.loads(record.read_text())
    ground = Path(raw['metadata']['reference_file'])
    ref = ground.with_name(ground.name.removeprefix('ground_'))
    with np.load(ref, allow_pickle=False) as data:
        triangles = data['triangles'].copy()
        meta = json.loads(str(data['metadata']))
    for name, digest in meta['assets'].items():
        assert hashlib.sha256(Path(name).read_bytes()).hexdigest() == digest
    protocol = json.loads((ROOT/f'log/raem_formal_20261219_v1/protocols/{key}.json').read_text())
    return triangles, protocol, meta


def sections(triangles, height):
    lines = []
    for t in triangles:
        if t[:,2].min() >= height or t[:,2].max() <= height:
            continue
        hits = []
        for a,b in zip(t, np.roll(t,-1,axis=0)):
            if (a[2]-height)*(b[2]-height) < 0:
                hits.append((a+(b-a)*((height-a[2])/(b[2]-a[2])))[:2])
        if len(hits) == 2:
            lines.append(hits)
    return lines


def panel(ax, triangles, g, top, limits, title, spawn=None, yaw=None):
    # Floor surfaces at the declared ground height; this is geometric context,
    # not a navigability or explored-coverage mask.
    n = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
    horizontal = n[:,2]/(np.linalg.norm(n,axis=1)+1e-20) > .985
    floor = horizontal & (abs(triangles[:,:,2]-g).max(axis=1) < .08)
    intermediate = horizontal & (triangles[:,:,2].min(axis=1) > g+.16) & (triangles[:,:,2].max(axis=1) < top-.16)
    ax.add_collection(PolyCollection(triangles[floor,:,:2],facecolors='#e6e9ec',edgecolors='none',zorder=1))
    ax.add_collection(PolyCollection(triangles[intermediate,:,:2],facecolors='#e5b679',edgecolors='#b67b38',linewidths=.16,zorder=2))
    ax.add_collection(LineCollection(sections(triangles,g+.35),colors='#293d52',linewidths=.7,zorder=3))
    if spawn is not None:
        ax.plot(*spawn[:2],marker='*',ms=11,color='#b32a32',mec='white',mew=.5,zorder=5)
        ax.annotate('',xy=np.asarray(spawn[:2])+2*np.array([np.cos(yaw),np.sin(yaw)]),xytext=spawn[:2],arrowprops=dict(arrowstyle='->',color='#b32a32',lw=1.5),zorder=5)
    ax.set(xlim=limits[0],ylim=limits[1],xlabel='World X (m)',ylabel='World Y (m)')
    ax.set_title(title,fontsize=12,pad=8)
    ax.set_aspect('equal');ax.tick_params(labelsize=10)
    for spine in ax.spines.values():spine.set_color('#abb3bc')
    ax.set_axisbelow(True);ax.grid(alpha=.18,linewidth=.5)
    return dict(floor_triangles=int(floor.sum()),intermediate_triangles=int(intermediate.sum()),section_z=g+.35)


def main():
    flat, fp, fm = scene('flat');building,bp,bm=scene('building')
    plt.rcParams.update({'font.family':'DejaVu Sans','pdf.fonttype':42,'axes.labelsize':11})
    fig=plt.figure(figsize=(12,7.8),layout='constrained')
    grid=fig.add_gridspec(2,3,width_ratios=(1.36,1,1))
    details={}
    details['flat']=panel(fig.add_subplot(grid[:,0]),flat,0,2.6,((-17,17),(-17,17)),
        '(a) Flat scene: ground z = 0.00 m',fp['spawn_ground'],fp['spawn_yaw'])
    for i,floor in enumerate(bp['floors']):
        top=bp['floors'][i+1]['height'] if i<3 else floor['height']+1.5
        details[floor['name']]=panel(fig.add_subplot(grid[i//2,1+i%2]),building,floor['height'],top,
            ((-11.6,11.6),(-11.6,12.6)),f"({chr(98+i)}) Building floor {i+1}: z = {floor['height']:.2f} m",
            bp['spawn_ground'] if i==0 else None,bp['spawn_yaw'])
    handles=[Patch(color='#e6e9ec',label='Near-floor surfaces'),
        Line2D([],[],color='#293d52',label='Section at ground + 0.35 m'),
        Patch(color='#e5b679',label='Between-floor top faces'),
        Line2D([],[],marker='*',color='#b32a32',label='Start / home + heading',linestyle='none')]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.5,-.01),ncol=2,fontsize=11,frameon=False)
    dest=OUT/'figures/benchmark_scene_layouts'
    fig.savefig(dest.with_suffix('.pdf'),bbox_inches='tight');fig.savefig(dest.with_suffix('.png'),dpi=190,bbox_inches='tight')
    manifest=dict(definition='Static collision geometry; horizontal faces and height sections. Not observed maps, trajectories, or a traversability certificate.',
        flat_bounds=np.stack((flat.min((0,1)),flat.max((0,1)))).tolist(),
        building_bounds=np.stack((building.min((0,1)),building.max((0,1)))).tolist(),
        source_reference_assets={'flat':fm['assets'],'building':bm['assets']},panels=details,
        floor_heights=bp['floors'],spawns={'flat':fp['spawn_ground'],'building':bp['spawn_ground']})
    (OUT/'experiments/formal/scene_layout_provenance.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
    print(dest.with_suffix('.png'))


if __name__=='__main__':main()
