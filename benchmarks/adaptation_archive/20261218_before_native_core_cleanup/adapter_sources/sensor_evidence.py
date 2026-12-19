"""Adapt measured finite far returns to UFOMap's native range-clipped rays."""
import numpy as np


def free_prefix_sentinels(local_points,minimum_far=4.,sensor_max=40.,sentinel_range=4.4):
    points=np.asarray(local_points,dtype=float).reshape(-1,3)
    distances=np.linalg.norm(points,axis=1)
    mask=np.isfinite(points).all(axis=1)&(distances>minimum_far)&(distances<=sensor_max)
    return points[mask]*(sentinel_range/distances[mask,None])
