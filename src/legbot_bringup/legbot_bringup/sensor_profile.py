"""One physical sensor contract for simulation, observation and measurement."""
import json
import math


def sensor_profile(value):
    p=json.loads(value) if isinstance(value,str) and value else value
    if not p:return {}
    if p.get('schema_version')!=1:raise ValueError('unsupported sensor profile')
    xyz=p['mount_xyz'];rpy=p['mount_rpy']
    if len(xyz)!=3 or len(rpy)!=3 or not all(math.isfinite(v) for v in (*xyz,*rpy)):
        raise ValueError('finite sensor mounting required')
    # The existing observation kernels support a centered pitch-only mount.
    if abs(xyz[1])+abs(rpy[0])+abs(rpy[2])>1e-9:
        raise ValueError('observation model requires centered pitch-only mount')
    if not 0<=p['min_range']<p['max_range'] or not math.isfinite(p['max_range']):
        raise ValueError('invalid sensor range')
    # These are the actual existing GPU-lidar scan geometry, not a claim to
    # reproduce Livox's nonrepetitive point timing or noise distribution.
    if (abs(p['horizontal_half_angle']-math.pi)>1e-8 or
            abs(p['elevation_min']+.122173)>1e-8 or
            abs(p['elevation_max']-.907571)>1e-8 or p['scan_rate_hz']!=10):
        raise ValueError('profile differs from existing simulation scan geometry')
    if p['frame_id']!='livox_link':raise ValueError('unsupported sensor frame')
    if p.get('auxiliary'):auxiliary_profile(p['auxiliary'])
    return p


def auxiliary_profile(p):
    if p.get('frame_id')!='ground_lidar_link':raise ValueError('unsupported auxiliary frame')
    xyz=p['mount_xyz'];rpy=p['mount_rpy']
    if len(xyz)!=3 or len(rpy)!=3 or not all(math.isfinite(v) for v in (*xyz,*rpy)):
        raise ValueError('finite auxiliary sensor mounting required')
    if abs(xyz[1])+abs(rpy[0])+abs(rpy[2])>1e-9:raise ValueError('auxiliary observation requires centered pitch-only mount')
    if not (0<p['horizontal_half_angle']<=math.pi and
            -math.pi/2<=p['elevation_min']<p['elevation_max']<=math.pi/2 and
            0<=p['min_range']<p['max_range'] and math.isfinite(p['max_range']) and p['scan_rate_hz']==10):
        raise ValueError('invalid auxiliary scan geometry')
    return p


def observation_parameters(value):
    p=sensor_profile(value)
    if not p:return {}
    main=p
    p=p.get('auxiliary') or p
    # Preserve public parameter compatibility; these historical ground_lidar
    # names describe the selected physical observation sensor, not virtual rays.
    return dict(ground_lidar_x=p['mount_xyz'][0],ground_lidar_z=p['mount_xyz'][2],
        ground_lidar_pitch=p['mount_rpy'][1],
        ground_lidar_horizontal_half_angle=p['horizontal_half_angle'],
        ground_lidar_elevation_min=p['elevation_min'],ground_lidar_elevation_max=p['elevation_max'],
        ground_lidar_min_range=p['min_range'],ground_lidar_max_range=p['max_range'],
        lidar_min_range=main['min_range'],lidar_max_range=main['max_range'],
        pct_reliable_observation_range=p['max_range'])
