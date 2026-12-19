"""Finite far returns prove in-range free space but never create fake surfaces."""
import numpy as np
import pytest
from legbot_exploration.online_pct import OnlinePct
from pathlib import Path


def adapter():
    root=Path(__file__).resolve().parents[3]
    a=OnlinePct(str(root/'install/pct_planner/share/pct_planner'))
    a.configure(dict(resolution=.2,robot_radius=0.,safety_margin=0.,maturity_min_points=1,
        reliable_observation_range=4.,traversability_kernel_size=3,inflation_kernel_size=1))
    return a


def test_valid_far_returns_supply_missing_clearance_without_becoming_obstacles():
    # A low-mounted, tilted LiDAR sees floor at 1m; rays above the floor hit a
    # wall beyond the configured 4m geometry range. Discarding them loses the
    # near column's headroom proof. They must remain free-only evidence.
    floor=np.array([[1.,0.,.01]],np.float32)
    far=np.array([[5.,0.,z] for z in np.linspace(-.4,2.,25)],np.float32)
    outcomes=[]
    for preserve in (False,True):
        a=adapter()
        a.integrate(floor.tobytes(),sensor_origin=(0,0,.47),body_height=.32,
                    free_rays=far.tobytes() if preserve else None)
        a.prepare(b'',1)
        node=a.map._interval_nodes.get((5,0),{})
        outcomes.append(bool(node))
        assert not any(xy[0]>20 for xy in a.map.columns), 'free ray endpoints must not create G/C or obstacles'
        assert len(a.map.columns)==1
        if preserve:assert next(iter(node.values())).clear_to-.01>=.5
        a.close()
    assert outcomes==[False,True]


def test_no_finite_floor_hit_means_no_support_even_with_free_rays():
    a=adapter()
    far=np.array([[5.,0.,z] for z in np.linspace(-.4,2.,25)],np.float32)
    a.integrate(np.empty((0,3),np.float32).tobytes(),sensor_origin=(0,0,.47),body_height=.32,free_rays=far.tobytes())
    with pytest.raises(ValueError,match='pct_empty_cloud'):a.prepare(b'',1)
    assert not a.map.columns and a.map.stats.get('interval_nodes',0)==0
    assert a.map._free_columns
    assert max(x for x,y in a.map._free_columns)<=20
    a.close()
