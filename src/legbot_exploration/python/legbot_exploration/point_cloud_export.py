"""Persist measured surface snapshots and render them after measurement stops."""
import json
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np


def save_snapshot(directory, label, points, occupied_keys, metadata):
    """Keep full-resolution samples and exact occupied cells beside the result."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    target = directory / (label + '.npz')
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    occupied_keys = np.asarray(occupied_keys, dtype=np.int64).reshape(-1, 3)
    with tempfile.NamedTemporaryFile(dir=directory, suffix='.npz', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            np.savez_compressed(stream, points=points, occupied_keys=occupied_keys,
                                metadata=json.dumps(metadata, allow_nan=False))
            stream.flush()
            os.fsync(stream.fileno())
            temporary.replace(target)
        finally:
            temporary.unlink(missing_ok=True)

    ply_header = ('ply\nformat binary_little_endian 1.0\n'
                  'comment measured samples in occupied evaluation voxels; units m\n'
                  f'element vertex {len(points)}\n'
                  'property double x\nproperty double y\nproperty double z\nend_header\n')
    pcd_header = ('# .PCD v0.7 - Point Cloud Data file format\n'
                  'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                  f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                  f'POINTS {len(points)}\nDATA binary\n')
    for suffix, header, dtype in (('.ply', ply_header, '<f8'), ('.pcd', pcd_header, '<f4')):
        with tempfile.NamedTemporaryFile(dir=directory, suffix=suffix, delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(header.encode('ascii'))
                stream.write(points.astype(dtype, copy=False).tobytes())
                stream.flush()
                os.fsync(stream.fileno())
                temporary.replace(target.with_suffix(suffix))
            finally:
                temporary.unlink(missing_ok=True)
    return dict(status='saved', npz=str(target), ply=str(target.with_suffix('.ply')),
                pcd=str(target.with_suffix('.pcd')),
                surface_points=len(points), occupied_voxels=len(occupied_keys))


def render_snapshots(snapshots, timeout=15.):
    """Bound plotting independently from metric settlement and ROS shutdown."""
    from .evaluation_runtime import evaluation_python
    with tempfile.TemporaryDirectory(prefix='legbot_cloud_plot_') as cache:
        env = os.environ.copy()
        env.update(MPLCONFIGDIR=cache, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        subprocess.run([evaluation_python(), '-m', __name__, *map(str, snapshots)],
                       env=env, start_new_session=True, capture_output=True,
                       text=True, check=True, timeout=timeout)


def main():
    import sys
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    snapshots = []
    for name in sys.argv[1:]:
        path = Path(name)
        with np.load(path, allow_pickle=False) as data:
            snapshots.append((path, data['points'], json.loads(str(data['metadata']))))
    clouds = [points for _, points, _ in snapshots if len(points)]
    low = np.min([points.min(axis=0) for points in clouds], axis=0) if clouds else np.zeros(3)
    high = np.max([points.max(axis=0) for points in clouds], axis=0) if clouds else np.ones(3)
    span = np.maximum(high - low, .2)
    center = (high + low) / 2
    labels = dict(exploration_end='Exploration endpoint', return_end='Verified return endpoint',
                  final_end='Final observation endpoint')
    for path, points, metadata in snapshots:
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_axes([.02, .08, .80, .82], projection='3d')
        # Display thinning affects only the PNG. Point cloud files keep all samples.
        step = max(1, int(np.ceil(len(points) / 100000)))
        shown = points[::step]
        if len(shown):
            plot = ax.scatter(*shown.T, c=shown[:, 2], cmap='viridis',
                              vmin=low[2], vmax=low[2] + span[2],
                              s=2 if len(shown) < 1000 else .45,
                              linewidths=0, depthshade=False, rasterized=True)
            colorbar = fig.add_axes([.90, .24, .022, .50])
            fig.colorbar(plot, cax=colorbar, label='Height Z (m)')
        else:
            ax.text2D(.1, .5, 'No occupied surface samples', transform=ax.transAxes)
        for index, set_limit in enumerate((ax.set_xlim, ax.set_ylim, ax.set_zlim)):
            set_limit(center[index] - span[index] * .54, center[index] + span[index] * .54)
        ax.set_box_aspect(span)
        ax.view_init(elev=27, azim=-62)
        ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)')
        fig.suptitle(f"{labels[metadata['stage']]} | {len(points):,} measured surface samples", y=.96)
        ax.tick_params(labelsize=8)
        target = path.with_suffix('.png')
        with tempfile.NamedTemporaryFile(dir=path.parent, suffix='.png', delete=False) as stream:
            temporary = Path(stream.name)
        try:
            fig.savefig(temporary, dpi=220, facecolor='white')
            temporary.replace(target)
        finally:
            temporary.unlink(missing_ok=True)
            plt.close(fig)


if __name__ == '__main__':
    main()
