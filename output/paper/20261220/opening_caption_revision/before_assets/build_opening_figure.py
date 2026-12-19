#!/usr/bin/env python3
"""Compose cutout illustrations and unmodified recorded data as a paper figure."""
from pathlib import Path
import hashlib
import json
import shutil
import zipfile
import sys

import numpy as np
from PIL import Image
import build_materials as source
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.lines import Line2D
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent / 'final'
OUT.mkdir(exist_ok=True)
GREEN, ORANGE, PURPLE = '#008b6b', '#c67310', '#a445b8'
BLUE, GEOMETRY, TEXT = '#2979b8', '#7f8b93', '#172631'


def title(fig, x, y, text):
    fig.text(x, y, text, color=TEXT, size=6.8, weight='bold', va='top')


def decorate(ax):
    ax.tick_params(labelsize=5.5, length=2, pad=1)
    ax.grid(color='#d5dde0', lw=.35)
    for spine in ax.spines.values():
        spine.set_color('#a6b1b7')
        spine.set_linewidth(.45)


def compose(screenshots=False):
    output = OUT.parent / 'final_v2' if screenshots else OUT
    output.mkdir(exist_ok=True)
    result, protocol, times, xyz, phases, triangles, _ = source.read_run()
    for name in ('building_cutout.png', 'overview_cutout.png'):
        im = Image.open(OUT / name)
        assert im.mode == 'RGBA', (name, im.mode)
        assert im.getextrema()[3][0] == 0, f'{name}: missing transparent background'
    plt.rcParams.update({
        'figure.facecolor': 'white', 'axes.facecolor': 'white',
        'savefig.facecolor': 'white', 'text.color': TEXT,
        'axes.labelcolor': TEXT, 'xtick.color': TEXT, 'ytick.color': TEXT,
        'font.size': 6, 'axes.labelsize': 6, 'svg.fonttype': 'none',
    })
    # Physical size is a single IEEE column; labels remain vector text.
    fig = plt.figure(figsize=(8.9/2.54, 12.8/2.54))
    title(fig, .025, .991, '(a) 多楼层探索地图总览（示意）')
    overview = fig.add_axes([.015, .653, .97, .313])
    overview.imshow(Image.open(OUT / 'overview_cutout.png'))
    overview.axis('off')

    title(fig, .025, .627, '(b) 多楼层仿真场景')
    model = fig.add_axes([.02, .413, .47, .192])
    model.imshow(Image.open(OUT / 'building_cutout.png'))
    model.axis('off')

    title(fig, .535, .627, '(c) 楼梯跨层通过')
    ax = fig.add_axes([.61, .455, .365, .14])
    mask = (times >= 383) & (times <= 422)
    points = xyz[mask]
    segments = source.cross_section(triangles, 0, float(np.median(points[:, 0])))
    keep = ((segments[:, :, 0].max(1) >= -4.6) & (segments[:, :, 0].min(1) <= 6.6)
            & (segments[:, :, 1].min(1) > -.25) & (segments[:, :, 1].max(1) < 2.18))
    geometry = segments[keep].copy()
    geometry[:, :, 0] = 6.2 - geometry[:, :, 0]
    ax.add_collection(LineCollection(geometry, colors=GEOMETRY, linewidths=.6))
    ax.plot(6.2-points[:, 1], points[:, 2], color=GREEN, lw=1.25)
    ax.set(xlim=(-.3, 10.9), ylim=(-.1, 2.1), xlabel='纵向坐标（m）', ylabel='机身 Z（m）')
    ax.set_xticks([0, 5, 10]); ax.set_yticks([0, 1, 2]); decorate(ax)
    ax.text(.04, .87, '一楼 → 二楼', color=GREEN, size=6, transform=ax.transAxes)
    fig.text(.535, .382, '绿线：机身轨迹；灰线：台阶截面', size=5.5)

    title(fig, .025, .342, '(d) 前沿观测站位与实际接近')
    ax = fig.add_axes([.10, .078, .345, .226])
    record = source.goal_record(68)
    diagnostic = record['diagnostic']
    start = np.array([diagnostic['start_x'], diagnostic['start_y']])
    goal, frontier = np.array(record['observation']), np.array(record['frontier'])
    sent = diagnostic['input_stamp']/1e9
    end = np.flatnonzero((times > sent) & (np.linalg.norm(xyz[:, :2]-goal, axis=1) < .15))[0]
    points = xyz[(times >= sent) & (times <= times[end])]
    normal = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    horizontal = normal[:, 2]/(np.linalg.norm(normal, axis=1)+1e-20) > .985
    floor = horizontal & (abs(triangles[:, :, 2]-2.96).max(axis=1) < .08)
    ax.add_collection(PolyCollection(triangles[floor, :, :2], facecolors='#edf1f3', edgecolors='none'))
    ax.add_collection(LineCollection(source.cross_section(triangles, 2, 3.31), colors=GEOMETRY, linewidths=.7))
    ax.plot(points[:, 0], points[:, 1], color=GREEN, lw=1.35)
    ax.plot([goal[0], frontier[0]], [goal[1], frontier[1]], color=PURPLE, ls='--', lw=.65)
    for point, color, marker in [(start, BLUE, 'o'), (goal, ORANGE, 'o'), (frontier, PURPLE, 'D')]:
        ax.scatter(*point, s=16, c=color, marker=marker, edgecolors='white', linewidths=.4, zorder=5)
    for point, text, offset in [(start, '接近起点', (-34, -10)), (goal, '观测站位', (-12, 13)),
                                (frontier, '前沿代表点', (-9, -15))]:
        ax.annotate(text, xy=point, xytext=offset, textcoords='offset points', size=5.5,
                    arrowprops=dict(arrowstyle='-', color=GEOMETRY, lw=.4))
    ax.set(xlim=(4.15, 8.45), ylim=(4.45, 7.95), xlabel='X（m）', ylabel='Y（m）')
    ax.set_xticks([5, 6, 7, 8]); ax.set_yticks([5, 6, 7]); ax.set_aspect('equal'); decorate(ax)
    fig.text(.025, .031, '绿线：机身轨迹；虚线：目标方向', size=5.5)

    title(fig, .535, .342, '(e) 四楼至起点的跨层返航')
    ax = fig.add_axes([.48, .057, .54, .252], projection='3d')
    for floor in protocol['floors']:
        height = floor['height']
        for seg in source.cross_section(triangles, 2, height+.35):
            ax.plot(seg[:, 0], seg[:, 1], zs=height+.35, color='#c4cdd2', lw=.3, alpha=.6)
    points = xyz[phases == 'return']
    assert points[0, 2] > 4.5 and result['voxel_metrics']['return_success']
    ax.plot(points[:, 0], points[:, 1], points[:, 2], color=ORANGE, lw=1.25)
    ax.scatter(*points[0], s=14, c=BLUE, edgecolors='white', linewidths=.4, depthshade=False)
    ax.scatter(*points[-1], s=36, c=GREEN, marker='*', edgecolors='white', linewidths=.4, depthshade=False)
    ax.text(*points[0]+np.array([0, 0, .5]), '返航起点', size=5.5, color=BLUE)
    ax.text(*points[-1]+np.array([0, 0, -.3]), '起点停车', size=5.5, color=GREEN)
    ax.set(xlim=(-11, 10), ylim=(-11, 12), zlim=(-.3, 5.5))
    ax.view_init(elev=24, azim=-125); ax.set_proj_type('ortho'); ax.set_box_aspect((1, 1, .65))
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_zticks([.32, 1.78, 3.28, 4.75], labels=['1层', '2层', '3层', '4层'])
    ax.tick_params(labelsize=5.5, pad=-1, length=0)
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_pane_color((1, 1, 1, 0))
        axis._axinfo['grid']['color'] = (.78, .82, .85, .4)
        axis.line.set_visible(False)
    fig.text(.535, .031, '橙线：实测返航轨迹', color=ORANGE, size=5.5)
    if screenshots:
        # Insert the two supplied screenshots as intact images. No AI redraw,
        # background extraction, cropping, or modification of their pixels.
        for panel in list(fig.axes):
            if panel.get_xlabel() in ('纵向坐标（m）', 'X（m）'):
                panel.remove()
        for text in list(fig.texts):
            if text.get_text().startswith(('(c)', '(d)', '绿线：')):
                text.remove()
        title(fig, .535, .627, '(c) 跨层自主探索')
        title(fig, .025, .342, '(d) 平层自主探索')
        for name, box in [('cross_floor_original.png', [.52, .412, .465, .195]),
                          ('single_floor_original.png', [.025, .045, .46, .274])]:
            panel = fig.add_axes(box)
            panel.imshow(Image.open(output / name), interpolation='none', resample=False)
            panel.axis('off')
    for ext in ('png', 'pdf', 'svg'):
        fig.savefig(output/f'opening_overview.{ext}', dpi=600, facecolor='white')
    plt.close(fig)
    # Keep a large, readable review preview without changing the vector artwork.
    return result


if __name__ == '__main__':
    screenshots = '--screenshots' in sys.argv
    compose(screenshots=screenshots)
    print((OUT.parent/'final_v2' if screenshots else OUT)/'opening_overview.pdf')
