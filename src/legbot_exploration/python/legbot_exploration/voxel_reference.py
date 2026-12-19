"""Frozen, algorithm-independent visible-surface reference from static geometry.

A finite survey of collision-checked viewpoints, not a continuous visibility
oracle. Built before simulation; never exposed to navigation.
"""
import hashlib
import json
import os
from pathlib import Path
import sys
import numpy as np
from scipy.spatial import cKDTree
from .benchmark_reference import build_reference, collision_meshes

VERSION=4


def progress(message):
    print('[reference] '+message,file=sys.stderr,flush=True)


def scene_from_triangles(triangles,nthreads=0):
    import open3d as o3d
    mesh=o3d.t.geometry.TriangleMesh(
        o3d.core.Tensor(triangles.reshape(-1,3).astype(np.float32)),
        o3d.core.Tensor(np.arange(triangles.size//3).reshape(-1,3).astype(np.int32)))
    scene=o3d.t.geometry.RaycastingScene(nthreads=nthreads);scene.add_triangles(mesh)
    return scene


def cast(scene,origins,directions):
    import open3d as o3d
    rays=np.concatenate((np.asarray(origins,dtype=np.float32),np.asarray(directions,dtype=np.float32)),axis=-1)
    return scene.cast_rays(o3d.core.Tensor(rays))['t_hit'].numpy()


def _clip(poly,height,above):
    if not len(poly):return poly
    out=[]
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        ia=(a[2]>=height) if above else (a[2]<=height)
        ib=(b[2]>=height) if above else (b[2]<=height)
        if ia:out.append(a)
        if ia!=ib:out.append(a+(b-a)*((height-a[2])/(b[2]-a[2])))
    return np.asarray(out).reshape(-1,3)


def legal_viewpoints(xyz,triangles,spawn,p,grid=.1):
    """Support disk and exact triangle vs vertical cylinder body intersection.

    Ground footprint is discretized at grid spacing; body slab is G+.17 to
    G+.50, using the existing .32m body reference and .15m lower half-height.
    Input supports are point-reachable; this does not certify transitions.
    """
    radius=p['robot_radius']+.05
    points=np.asarray(xyz,dtype=float);valid=np.ones(len(points),bool)
    # A footprint must have measured geometric support at a compatible height.
    tree=cKDTree(points[:,:2]);offset=np.arange(-radius,radius+grid/2,grid)
    disk=np.array([(x,y) for x in offset for y in offset if x*x+y*y<=radius*radius+1e-9])
    for off in disk:
        near=tree.query_ball_point(points[:,:2]+off,grid*.72,workers=1)
        for i,indices in enumerate(near):
            if valid[i] and not any(abs(points[j,2]-points[i,2])<=p['reference_step_max']+1e-6 for j in indices):
                valid[i]=False
    # Clip each triangle against each physical body-height slab. Distance from
    # XY center to that convex projection exactly tests the cylinder side.
    for ground in np.unique(np.round(points[:,2],5)):
        indices=np.flatnonzero(valid & (abs(points[:,2]-ground)<1e-5))
        if not len(indices):continue
        xy=points[indices,:2];local=cKDTree(xy)
        for t in triangles:
            if t[:,2].max()<ground+.17 or t[:,2].min()>ground+p['reference_clearance']:continue
            poly=_clip(_clip(t,ground+.17,True),ground+p['reference_clearance'],False)
            if not len(poly):continue
            q=poly[:,:2];center=q.mean(axis=0)
            ids=np.asarray(local.query_ball_point(center,np.linalg.norm(q-center,axis=1).max()+radius),int)
            if not len(ids):continue
            test=xy[ids];distance=np.full(len(ids),np.inf);cross=[]
            for a,b in zip(q,np.roll(q,-1,axis=0)):
                v=b-a;den=v@v
                projection=np.zeros(len(test)) if den<1e-16 else np.clip((test-a)@v/den,0,1)
                distance=np.minimum(distance,np.linalg.norm(test-(a+projection[:,None]*v),axis=1))
                if den>1e-16:cross.append(v[0]*(test[:,1]-a[1])-v[1]*(test[:,0]-a[0]))
            if len(cross)>=3 and abs(np.cross(q[1]-q[0],q[2]-q[0]))>1e-10:
                c=np.asarray(cross);inside=(c>=-1e-9).all(axis=0)|(c<=1e-9).all(axis=0)
                distance[inside]=0
            valid[indices[ids[distance<=radius+1e-8]]]=False
    points=points[valid]
    if not len(points):raise ValueError('no footprint-valid survey viewpoints')
    # The incoming support set is point-reachable from the configured spawn.
    # Do not claim that a graph of stationary vertical cylinders certifies the
    # pitched quadruped motion on stairs. This reference is a declared finite
    # survey, not a navigation safety oracle; each survey stance is checked.
    return points


def prepare_reference(world,model_roots,p,cache_root):
    progress('Reading static collision geometry and checking the fixed-reference cache...')
    cfg=p['voxel_evaluation'];sensor=p['sensor_profile'];dependencies=set()
    triangles=np.concatenate(list(collision_meshes(world,model_roots,dependencies)))
    assets={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(dependencies)}
    settings=dict(builder_version=VERSION,assets=assets,sensor=sensor,evaluation=cfg,
        spawn=p['spawn_ground'],floors=p['floors'],floor_height_tolerance=p['floor_height_tolerance'],robot_radius=p['robot_radius'],body_lower_offset=.17,
        reference_step_max=p['reference_step_max'],reference_clearance=p['reference_clearance'],
        reference_max_slope_radians=p['reference_max_slope_radians'],survey_support_grid=.1)
    signature=hashlib.sha256(json.dumps(settings,sort_keys=True).encode()).hexdigest()
    destination=Path(cache_root)/('voxel_'+signature+'.npz')
    if destination.exists():
        with np.load(destination,allow_pickle=False) as cached:
            if json.loads(str(cached['metadata']))['signature']!=signature:
                raise ValueError('cached reference signature differs')
        progress('3D reference cache hit: '+signature[:12])
        return str(destination)
    progress('Cache miss. Building ground support reference; simulation has not started.')
    support,_=build_reference(world,model_roots,p['spawn_ground'],.1,p['reference_step_max'],
                              p['reference_clearance'],p['reference_max_slope_radians'])
    progress('Checking safe survey viewpoints on every configured floor...')
    legal=legal_viewpoints(support,triangles,p['spawn_ground'],p)
    # Preserve distinct stair heights while thinning broad planar surveys.
    buckets=np.column_stack((np.floor(legal[:,:2]/cfg['survey_pose_spacing']),np.round(legal[:,2],2)))
    _,keep=np.unique(buckets,axis=0,return_index=True);poses=legal[sorted(keep)]
    for floor in p['floors']:
        if not np.any(abs(poses[:,2]-floor['height'])<=p['floor_height_tolerance']):
            raise ValueError('fixed survey has no valid viewpoint on '+floor['name'])
    progress(f'Raycasting fixed survey from {len(poses)} viewpoints; loading geometry engine...')
    scene=scene_from_triangles(triangles)
    samples=[]
    for sensor in (p['sensor_profile'],*([p['sensor_profile']['auxiliary']] if p['sensor_profile'].get('auxiliary') else [])):
        az=np.linspace(-sensor['horizontal_half_angle'],sensor['horizontal_half_angle'],cfg['survey_ray_azimuth_count'],endpoint=False)
        el=np.linspace(sensor['elevation_min'],sensor['elevation_max'],cfg['survey_ray_elevation_count'])
        a,e=np.meshgrid(az,el);directions=np.column_stack((np.cos(e).ravel()*np.cos(a).ravel(),
            np.cos(e).ravel()*np.sin(a).ravel(),np.sin(e).ravel()))
        pitch=sensor['mount_rpy'][1];c,s=np.cos(pitch),np.sin(pitch)
        tilt=np.array([[c,0,s],[0,1,0],[-s,0,c]])
        for view,yaw in enumerate(np.arange(cfg['survey_yaw_count'])*2*np.pi/cfg['survey_yaw_count']):
            progress(f'Sensor {sensor["frame_id"]}, survey heading {view+1}/{cfg["survey_yaw_count"]}')
            c,s=np.cos(yaw),np.sin(yaw);rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
            d=directions@(rotation@tilt).T
            origin=poses+np.array([0,0,p['robot_reference_height']])+np.asarray(sensor['mount_xyz'])@rotation.T
            # Bound transient memory and deduplicate each survey batch.
            for start in range(0,len(origin),16):
                origins=np.broadcast_to(origin[start:start+16,None,:],(len(origin[start:start+16]),len(d),3))
                ds=np.broadcast_to(d,origins.shape);t=cast(scene,origins,ds)
                valid=np.isfinite(t)&(t>=sensor['min_range'])&(t<=sensor['max_range'])
                hit=(origins+np.where(valid,t,0)[...,None]*ds)[valid]
                if len(hit):
                    _,ids=np.unique(np.floor(hit/cfg['surface_sample_resolution']).astype(np.int64),axis=0,return_index=True)
                    samples.append(hit[ids])
    if not samples:raise ValueError('survey produced no observable static surface')
    progress('Deduplicating observed surfaces and saving the frozen 3D reference...')
    points=np.concatenate(samples)
    _,ids=np.unique(np.floor(points/cfg['surface_sample_resolution']).astype(np.int64),axis=0,return_index=True)
    points=points[ids];keys=np.unique(np.floor(points/cfg['resolution']).astype(np.int64),axis=0)
    metadata=dict(settings,signature=signature,definition='fixed finite point-reachable support survey with footprint-checked stationary poses; first-hit collision surfaces',
        support_discretization_note='0.1m support disk; point-reachable input support graph; stationary cylinder checks do not certify stair transitions',
        reference_voxels=len(keys),reference_samples=len(points),legal_centers=len(legal),survey_centers=len(poses))
    destination.parent.mkdir(parents=True,exist_ok=True)
    temporary=destination.with_suffix(f'.{os.getpid()}.tmp.npz')
    try:
        np.savez_compressed(temporary,keys=keys,points=points,triangles=triangles.astype(np.float32),
                            survey_poses=poses,metadata=json.dumps(metadata))
        temporary.replace(destination)
    finally:temporary.unlink(missing_ok=True)
    return str(destination)


def main():
    import argparse
    from .benchmark_reference import save_reference
    from .comparison_metrics import load_protocol
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('protocol','world','models','cache'):parser.add_argument(name)
    parser.add_argument('--manifest');args=parser.parse_args()
    p=load_protocol(args.protocol);world=args.world;models=[Path(args.models)];cache=Path(args.cache)
    voxel=prepare_reference(world,models,p,cache)
    # Ground remains an explicitly point-robot navigation diagnostic.
    ground=cache/('ground_'+Path(voxel).stem+'.npz')
    if not ground.exists():
        progress('Building the independent ground-coverage diagnostic reference...')
        xyz,meta=build_reference(world,models,p['spawn_ground'],p['metric_resolution'],
            p['reference_step_max'],p['reference_clearance'],p['reference_max_slope_radians'])
        temporary=ground.with_suffix(f'.{os.getpid()}.tmp.npz')
        try:
            save_reference(temporary,xyz,meta);temporary.replace(ground)
        finally:temporary.unlink(missing_ok=True)
    else:progress('Ground reference cache hit.')
    result=json.dumps(dict(voxel=str(voxel),ground=str(ground)))
    if args.manifest:
        manifest=Path(args.manifest);temporary=manifest.with_suffix('.tmp')
        try:
            temporary.write_text(result);temporary.replace(manifest)
        finally:temporary.unlink(missing_ok=True)
    progress('Reference preparation complete.')
    print(result,flush=True)


if __name__=='__main__':main()
