"""Bounded CPU-only surface scoring, independent of ROS shutdown signals."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def recall_distances(points,samples,thresholds):
    """Exact threshold decisions without searching for irrelevant far matches.

    The evaluator only reports matches at these thresholds. Above their
    maximum every distance has the same outcome; infinity preserves it. The
    next float retains inclusive matches exactly on the largest threshold.
    """
    import numpy as np
    from scipy.spatial import cKDTree
    return cKDTree(points).query(samples,workers=1,
        distance_upper_bound=np.nextafter(max(thresholds),np.inf))[0]


def score_surface(points,reference,thresholds,timeout=20.):
    import numpy as np
    from .evaluation_runtime import evaluation_python
    with tempfile.TemporaryDirectory(prefix='legbot_surface_score_') as tmp:
        root=Path(tmp);np.save(root/'points.npy',points,allow_pickle=False)
        env=os.environ.copy()
        env.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',TBB_NUM_THREADS='1')
        # A separate session prevents a launch-wide SIGINT from interrupting
        # native Open3D/TBB work midway through final settlement. A hard child
        # deadline still bounds exit; no geometry result is fabricated.
        subprocess.run([evaluation_python(),'-m',__name__,str(reference),str(root/'points.npy'),
            str(root/'result.json'),json.dumps(thresholds)],env=env,start_new_session=True,
            capture_output=True,text=True,timeout=timeout,check=True)
        return json.loads((root/'result.json').read_text())


def main():
    import numpy as np
    import open3d as o3d
    reference,input_file,output,thresholds=sys.argv[1:]
    points=np.load(input_file,allow_pickle=False);thresholds=json.loads(thresholds)
    values={str(t):dict(precision=None,recall=0.,f1=0.) for t in thresholds}
    if len(points):
        with np.load(reference,allow_pickle=False) as data:
            samples=data['points'];triangles=data['triangles']
        from .voxel_reference import scene_from_triangles
        scene=scene_from_triangles(triangles,nthreads=1)
        distances=scene.compute_distance(o3d.core.Tensor(points.astype(np.float32)),nthreads=1).numpy()
        recalls=recall_distances(points,samples,thresholds)
        for threshold in thresholds:
            precision=float(np.mean(distances<=threshold));recall=float(np.mean(recalls<=threshold))
            values[str(threshold)]=dict(precision=precision,recall=recall,
                f1=2*precision*recall/(precision+recall) if precision+recall else 0.)
    Path(output).write_text(json.dumps(values,allow_nan=False))


if __name__=='__main__':main()
