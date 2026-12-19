"""CSV exports retain trial identities and invalid/unfinished outcomes."""
import csv
from pathlib import Path


def write_csv(path,rows):
    rows=list(rows)
    fields=list(dict.fromkeys(key for row in rows for key in row))
    with Path(path).open('w',newline='',encoding='utf-8-sig') as out:
        writer=csv.DictWriter(out,fieldnames=fields)
        writer.writeheader();writer.writerows(rows)


def export_tables(records,root):
    trials=[];curves=[];requests=[];voxel_curves=[]
    for r in records:
        common=r.get('comparison_metrics')
        if not common:continue
        meta=r['metadata']
        identity={k:meta.get(k) for k in ('run_id','trial_id','method','comparison_protocol_sha256','measurement_schema')}
        row=dict(identity,experiment_stage=meta.get('comparison_protocol',{}).get('experiment_stage','unspecified'),finalized=r.get('finalized'),partial_run=r.get('partial_run'),
            termination=r.get('termination'),settlement_state=r.get('settlement_state'),
            conditions_valid=r.get('comparison_conditions',{}).get('valid'),
            **{k:common.get(k) for k in ('measurement_valid','success','elapsed_sim_seconds','elapsed_wall_seconds',
                'path_length_xy_m','body_path_length_xyz_m','coverage_ratio','occupied_hit_volume_m3',
                'occupied_hit_efficiency_m3_per_sim_s','returned_home','all_floors_coverage_sim_seconds')})
        row['native_return_supported']=meta.get('comparison_protocol',{}).get('native_return_supported')
        row['return_attempted']=common.get('return_attempted')
        row.update({'exploration_'+k:v for k,v in (common.get('exploration_phase') or {}).items() if k!='floor_coverage_ratio'})
        voxel=r.get('voxel_metrics') or {}
        for key in ('coverage_ratio','occupied_volume_m3','reference_occupied_voxels','measurement_valid','reference_signature','task_success','exploration_3d_success','return_attempted','return_success','strict_task_success','occupied_efficiency_m3_per_sim_s','settlement_state','settlement_wall_seconds','geometry_snapshot_wall_seconds'):
            row['voxel_'+key]=voxel.get(key)
        row['voxel_exploration_coverage_ratio']=(voxel.get('exploration_phase') or {}).get('coverage_ratio')
        phase=common.get('exploration_phase') or {}
        for f in common.get('floors',[]):
            name=f['name']
            row[name+'_visited']=f.get('visited')
            row[name+'_exploration_visited']=name in phase.get('physically_visited_floors',[])
            row[name+'_exploration_coverage_ratio']=phase.get('floor_coverage_ratio',{}).get(name)
            row[name+'_exploration_success']=(voxel.get('per_floor_exploration_success') or {}).get(name)
        for threshold,quality in voxel.get('surface_geometry',{}).items():
            for name,value in quality.items():row['surface_'+name+'_'+threshold+'m']=value
        for point in voxel.get('curve',[]):voxel_curves.append(dict(identity,**point))
        trials.append(row)
        for c in common.get('curve',[]):
            row=dict(identity,**{k:v for k,v in c.items() if k!='floor_coverage_ratio'})
            row.update({name+'_coverage_ratio':v for name,v in c.get('floor_coverage_ratio',{}).items()})
            curves.append(row)
        for p in r.get('pct_planning_metrics',{}).get('requests_detail',[]):
            attempts=p.get('search_attempts',[])
            row=dict(identity,**{k:v for k,v in p.items() if k not in ('search_attempts','route_geometry')})
            row['search_ms']=sum(a['search_ms'] for a in attempts) if attempts and all('search_ms' in a for a in attempts) else None
            row['native_discovered_nodes']=sum(a['search_nodes'] for a in attempts) if attempts and all('search_nodes' in a for a in attempts) else None
            row.update(p.get('route_geometry') or {})
            requests.append(row)
    root=Path(root);root.mkdir(parents=True,exist_ok=True)
    write_csv(root/'paper_trials.csv',trials)
    write_csv(root/'paper_curves.csv',curves)
    write_csv(root/'pct_requests.csv',requests)
    write_csv(root/'voxel_curves.csv',voxel_curves)
