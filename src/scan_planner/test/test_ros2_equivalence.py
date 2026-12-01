#!/usr/bin/python3
"""Audited ROS2 f5766f2 baseline, with explicit transport/action exceptions."""
import hashlib,json,re
from pathlib import Path
root=Path(__file__).resolve().parents[1]
b=json.loads((root/'test/ros2_algorithm_baseline.json').read_text())
def sha(s):return hashlib.sha256(s.encode()).hexdigest()
def restored(path):
 s=(root/path).read_text()
 for change in b['approved_unified_motion_changes_20261201']['files'].get(path,[]):
  assert s.count(change['after'])==1,'unified-motion patch context changed: '+path
  s=s.replace(change['after'],change['before'],1)
 for change in b['approved_normal_stop_changes_20261201']['files'].get(path,[]):
  assert s.count(change['after'])==1,'normal-stop protocol patch context changed: '+path
  s=s.replace(change['after'],change['before'],1)
 for change in b['approved_replan_changes_20261201']['files'].get(path,[]):
  assert s.count(change['after'])==1,'replan patch context changed: '+path
  s=s.replace(change['after'],change['before'],1)
 return s
for p,expected in b['core_file_sha256'].items():assert sha(restored('algorithm/'+p))==expected,p
s=restored('algorithm/plan_manage/src/scan_replan_fsm.cpp')
for name,expected in b['fsm_function_sha256'].items():
 m=re.search(r'^  [^\n]*SCANReplanFSM::'+name+r'\([^\n]*\)(?: const)?\n  \{',s,re.M);assert m,name
 assert sha(s[m.start():s.index('\n  }',m.end())+4])==expected,name
s=restored('algorithm/plan_manage/src/go2_cmd_adapter.cpp')
stop=b['approved_normal_stop_changes_20261201']
for part in ('normal_control','helper'):
 assert s.count(stop[part+'_after'])==1,'normal-stop patch context changed'
 s=s.replace(stop[part+'_after'],stop[part+'_before'],1)
a=s.index('  if (!have_odom ||\n',s.index('void cmdCallback'));normal=s[a:s.index('\n}\n} // namespace')].replace(b['controller_transport_addition'],'')
# Preserve the original baseline hashes. Only reverse the explicitly reviewed
# adaptive-arrival patch before checking the remaining controller verbatim.
for change in b['approved_controller_changes_20261201']['replacements']:
 assert normal.count(change['after'])==1,'adaptive patch context changed'
 normal=normal.replace(change['after'],change['before'],1)
assert sha(normal)==b['controller_normal_sha256'],'normal control / arrival'
for name,expected in b['controller_helper_sha256'].items():
 m=re.search(r'^(?:void|double) '+name+r'\([^\n]*(?:\n[^\n]*)?\n\{',s,re.M);assert m,name
 assert sha(s[m.start():s.index('\n}',m.end())+2])==expected,name
print('PASS ROS2 core/control preserved apart from explicit unified-motion, normal-stop, adaptive-arrival and bounded-replan patches')

# Restored native parameter values, including disabled fixed-speed floors.
config=root.parent/'legbot_bringup/config/scan.yaml'
assert hashlib.sha256(config.read_bytes()).hexdigest()==b['scan_yaml_sha256'],'ROS2 scan.yaml baseline'
