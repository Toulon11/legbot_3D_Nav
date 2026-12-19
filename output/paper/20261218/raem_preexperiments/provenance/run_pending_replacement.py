import json,os,pathlib,runpy,shutil,socket,subprocess,sys,time,signal
ROOT=pathlib.Path('/home/likai/legbot_3D_Nav')
BATCH=ROOT/'log/raem_preexperiment_20261218_v3'
sys.path.insert(0,str(ROOT/'benchmarks'))
api=runpy.run_path(str(ROOT/'benchmarks/run_raem_preexperiments.py'))
b=json.loads((BATCH/'batch.json').read_text())
if b.get('status')!='preexperiments_finished_not_formal_admission':raise RuntimeError('Main batch must finish first')
if api['code_identity']()!=b['source_identity']:raise RuntimeError('Frozen source changed')
for port in (11371,11379):
 with socket.socket() as s:
  s.settimeout(.2)
  if s.connect_ex(('127.0.0.1',port))==0:raise RuntimeError('Another native trial still running')
directory=BATCH/'replacement_trials/ExplorationFlatCentered_3_TARE_retry1'
directory.mkdir(parents=True,exist_ok=False)
proto=directory/'input_protocol.json'
shutil.copy2(BATCH/'ExplorationFlatCentered_3_TARE/input_protocol.json',proto)
p=json.loads(proto.read_text());assert p['trial_id']==3 and p['quantification_batch_id']==b['batch_id']
trial=directory/'trial'
command=[sys.executable,str(ROOT/'benchmarks/start_baseline_trial.py'),str(trial),'--protocol-file',str(proto),'--method','TARE']
def interrupted(*_):
 api['cleanup'](trial)
 raise SystemExit(130)
signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
began=time.monotonic();next_progress=0.;reason=None
with (directory/'supervisor.log').open('w') as log:
 proc=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
 while True:
  elapsed=time.monotonic()-began;path,r=api['load_result'](trial)
  if r and r.get('finalized') and r.get('settlement_state') in ('complete','failed'):
   reason='recorder_settled';break
  admitted,issues=api['inputs'](trial);sim=(r or {}).get('comparison_metrics',{}).get('elapsed_sim_seconds')
  if r and r.get('comparison_conditions',{}).get('mismatches'):reason='common_runtime_parameter_mismatch';break
  if issues:reason='invalid_native_input_or_configuration';break
  if sim is not None and sim>=b['native_input_admission_limit_sim_s'] and not admitted:reason='native_inputs_not_admitted';break
  if (r is None or not r.get('comparison_metrics',{}).get('started')) and elapsed>b['startup_wall_limit_s']:reason='startup_wall_timeout';break
  if elapsed>b['trial_wall_limit_s']:reason='trial_wall_timeout';break
  if proc.poll() is not None:reason='supervisor_exited_before_settlement';break
  if elapsed>=next_progress:
   print(json.dumps(dict(event='replacement_progress',wall_s=round(elapsed),sim_s=sim,admitted=admitted)),flush=True);next_progress=elapsed+30
  time.sleep(2.)
 api['cleanup'](trial);proc.wait(timeout=15)
path,r=api['load_result'](trial);admitted,issues=api['inputs'](trial)
item=dict(trial_key='ExplorationFlatCentered_3_TARE_retry1',replacement_for='ExplorationFlatCentered_3_TARE',method='TARE',scene=p['world'],trial_id=3,observer_end_reason=reason,native_inputs_admitted=admitted,input_issues=issues,result=str(path) if path else None,termination=(r or {}).get('termination'),settlement_state=(r or {}).get('settlement_state'),wall_s=round(time.monotonic()-began,2),native_resolution_audit=api['native_resolution_audit'](trial,'TARE'))
(directory/'trial_observation.json').write_text(json.dumps(item,indent=2)+'\n')
if api['code_identity']()!=b['source_identity']:raise RuntimeError('Source changed during replacement')
b=json.loads((BATCH/'batch.json').read_text());b['trials'].append(item);b['source_unchanged_after_trials']=True
b['replacement_attempts_finished']=True
(BATCH/'batch.json').write_text(json.dumps(b,indent=2)+'\n')
print(json.dumps(dict(event='replacement_end',**item)),flush=True)
subprocess.run([sys.executable,str(ROOT/'tools/summarize_raem_comparison.py'),str(BATCH),'--output',str(BATCH/'summary')],cwd=ROOT,check=True)
