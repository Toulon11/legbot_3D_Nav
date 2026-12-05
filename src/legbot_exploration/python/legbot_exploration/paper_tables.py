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
    trials=[];curves=[];requests=[]
    for r in records:
        common=r.get('comparison_metrics')
        if not common:continue
        meta=r['metadata']
        identity={k:meta.get(k) for k in ('run_id','trial_id','method','comparison_protocol_sha256','measurement_schema')}
        row=dict(identity,finalized=r.get('finalized'),partial_run=r.get('partial_run'),
            termination=r.get('termination'),conditions_valid=r.get('comparison_conditions',{}).get('valid'),
            **{k:common.get(k) for k in ('measurement_valid','success','elapsed_sim_seconds','elapsed_wall_seconds',
                'path_length_xy_m','body_path_length_xyz_m','coverage_ratio','occupied_hit_volume_m3',
                'occupied_hit_efficiency_m3_per_sim_s','returned_home','all_floors_coverage_sim_seconds')})
        row.update({'exploration_'+k:v for k,v in (common.get('exploration_phase') or {}).items() if k!='floor_coverage_ratio'})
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
