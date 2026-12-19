"""Export actual diagnostic runs separately from formal comparison tables."""
import argparse
import hashlib
import json
from pathlib import Path

parser=argparse.ArgumentParser();parser.add_argument('--project-root',type=Path)
args=parser.parse_args()
PROJECT=args.project_root or next((p for p in Path(__file__).resolve().parents if (p/'benchmarks/comparison_protocol.json').exists()),None)
if PROJECT is None:parser.error('pass --project-root pointing to the legbot_3D_Nav checkout')
HERE=Path(__file__).resolve().parent
RUNS=[('FaelFlat','log/fael_flat_continuity_v6_20261214_01/trial'),
      ('FaelBuilding','log/fael_building_interface_v8_20261214_01/trial')]
archive={};values={}
for name,rel in RUNS:
    folder=PROJECT/rel;source=next((folder/'results').glob('*.json'))
    result=json.loads(source.read_text());phase=result['comparison_metrics']['exploration_phase']
    assert result['finalized'] and phase['boundary']=='baseline_native_finish'
    sidecar=json.loads((folder/'interface_verification.json').read_text())
    assert sidecar['formal_eligible'] is False
    archive[name]=dict(source=str(source),sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        scope='interface_diagnostic_not_formal_comparison',
        comparison_metrics=result['comparison_metrics'],voxel_metrics=result['voxel_metrics'],
        termination=result['termination'],settlement_state=result['settlement_state'],
        protocol=result['metadata']['comparison_protocol'],interface_verification=sidecar)
    for key,value in [('Time',phase['elapsed_sim_seconds']),('Distance',phase['path_length_xy_m']),
            ('Ground',100*phase['coverage_ratio'])]:values[name+key]=value
    voxel=result['voxel_metrics']
    if name=='FaelFlat':
        assert voxel['measurement_valid'] and voxel['exploration_phase']['sensor_window_valid']
        values[name+'Voxel']=100*voxel['exploration_phase']['coverage_ratio']
    else:assert not voxel['measurement_valid']
(HERE/'interface_trials.json').write_text(json.dumps(archive,ensure_ascii=False,indent=2)+'\n')
(HERE/'interface_values.tex').write_text('% Diagnostic runs only. Different scenes, never averaged.\n'+
    ''.join('\\newcommand{\\'+key+'}{'+f'{value:.2f}'+'}\n' for key,value in values.items()))
print('Exported two diagnostic records; invalid geometry excluded from values.')
