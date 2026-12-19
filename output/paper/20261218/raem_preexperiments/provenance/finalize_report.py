from pathlib import Path
import csv,hashlib,json,shutil
ROOT=Path('/home/likai/legbot_3D_Nav');run=ROOT/'log/raem_preexperiment_20261218_v3';summary=run/'summary'
audit=json.loads((summary/'preexperiment_integrity.json').read_text())
assert audit['passed'] and audit['valid_measured_trials']==24
report=json.loads((summary/'raem_comparison.json').read_text())
batch=json.loads((run/'batch.json').read_text());assert batch.get('replacement_attempts_finished')
output=ROOT/'output/paper/20261218/raem_preexperiments';output.mkdir(parents=True,exist_ok=True)
for p in summary.iterdir():
 if p.is_dir():shutil.copytree(p,output/p.name,dirs_exist_ok=True)
 else:shutil.copy2(p,output/p.name)
proof=output/'provenance';proof.mkdir(exist_ok=True)
for name in ('batch.json','pending_replacements.json','supervisor_process.json'):
 if (run/name).exists():shutil.copy2(run/name,proof/name)
for p in (run/'validation').glob('*'):
 if p.is_file():shutil.copy2(p,proof/p.name)
for name in ('scene_provenance.json','native_core_lock.json','upstream_lock.json'):
 shutil.copy2(ROOT/'benchmarks'/name,proof/name)
for name in ('flat_scene_provenance.json','raem_preexperiment_flat.json','raem_preexperiment_building.json'):
 shutil.copy2(ROOT/'benchmarks/protocols'/name,proof/name)
protocol_dir=output/'protocols';protocol_dir.mkdir(exist_ok=True)
for name in ('raem_preexperiment_flat.json','raem_preexperiment_building.json'):
 shutil.copy2(ROOT/'benchmarks/protocols'/name,protocol_dir/name)
source_dir=output/'reporting_sources';source_dir.mkdir(exist_ok=True);sources={}
for name in ('summarize_raem_comparison.py','render_raem_table.py','plot_raem_comparison.py','audit_raem_preexperiments.py'):
 p=ROOT/'tools'/name;shutil.copy2(p,source_dir/name);sources[str(p.relative_to(ROOT))]=hashlib.sha256(p.read_bytes()).hexdigest()
for name in ('raem_comparison.py','experiment_progress.py'):
 p=ROOT/'src/legbot_exploration/python/legbot_exploration'/name;shutil.copy2(p,source_dir/name);sources[str(p.relative_to(ROOT))]=hashlib.sha256(p.read_bytes()).hexdigest()
with (summary/'raem_floor_endpoints.csv').open(encoding='utf-8-sig') as f:floor_rows=list(csv.DictReader(f))
def mean(d,scale=1):
 if not d['count']:return '—（n=0）'
 sd='—' if d['std_sample'] is None else f'{d["std_sample"]*scale:.2f}'
 return f'{d["mean"]*scale:.2f} ± {sd}（n={d["count"]}）'
lines=['# RAEM式共同平台预实验结果','',
 '批次 `raem_common_preexperiment_20261218_v3`，执行日期2026-12-18至2026-12-19。四方法×两场景×3次，共24次有效测量；这是预实验，未启动每方法每场景20次正式统计。有效的早停和执行失败均保留，不以完成整栋或至少完成一层作为入表条件。','',
 '## 场景、平台与固定口径','',
 '- 单层：`src/legbot_bringup/worlds/ExplorationFlatCentered.sdf`，由项目`ExplorationFlat.sdf`整体平移(+16,0,0)m得到；出生地面(-11,6,0)m。场景相对几何不变。','- 四层：`src/legbot_bringup/worlds/BuildingCrossLayerTest.sdf`，楼体碰撞/可视网格`Building.dae`；出生地面(-6.75,9.6,0)m；名义地面0、1.46、2.96、4.43m。网格公开副本来源见[场景来源](scene_provenance.json)，不能称为已确认的RAEM原始场景。',
 '- 共同GO2及原有RL、Gazebo Harmonic 8.15.0/Jazzy、真值位姿、单45°雷达0.7–4m、速度上限1m/s；本方法PCT0.2m、共同EGO0.1m、公共评测0.2m。基线可配置占据地图设0.2m，其他候选/地形/拓扑尺度保留原生配置。',
 '- 同一台20逻辑CPU、RTX5070工作站上串行运行。三次为同一固定出生位姿的未设种子重复；trial_id只是重复编号，不冒充随机种子。',
 '- 原生探索结束/开始返航时冻结探索时间、路程和公共占据表面体积。表面体积为公共Bayesian射线更新占据体素数×0.2³，不是建筑实体体积。无原生结束者完成时间为空，另报截止时长及端点路程/体积。',
 '- 逐层成功要求探索端点前实际到访且该层独立地面覆盖≥95%（完成轮次取冻结时刻，未完成取观测截止）；这是本项目补充细则。返航要求显式返航、距固定起点XY≤0.15m、Z≤0.16m、新鲜零速/执行器停止反馈及持续2s独立确认。原生不提供返航则标“未提供”。',
 '- 固定参考三维覆盖作为补充；主曲线采用同场景本方法代表轮次最终探索占据体积归一化，允许超过100%。代表轮次按有效原生完成时间最接近均值选取，不选最佳轮次。','',
 '## 对比表','',
 '连续值为均值±样本标准差，括号为该列有效样本数。最大/最小值、未结束观察时长及逐轮终止原因见[完整主表](../output/paper/20261218/raem_preexperiments/raem_main_table.md)和[逐轮明细](../output/paper/20261218/raem_preexperiments/raem_trials.csv)。','']
for scene in sorted({t['scene'] for t in report['tables']}):
 tables=[t for t in report['tables'] if t['scene']==scene]
 lines += [f'### {scene}','', '| 方法 | 有效次数 | 原生探索结束 | 探索时间/s | 实走XY路程/m | 占据表面体积/m³ | 逐层成功 | 独立返航 |','| --- | --- | --- | --- | --- | --- | --- | --- |']
 for t in sorted(tables,key=lambda t:('ours','TARE','FAEL','HPHS').index(t['method'])):
  n=t['valid_trials'];floors='；'.join(f'{k.removeprefix("floor_")}层 {v}/{n}' for k,v in t['floor_success_counts'].items())
  returned=f'{t["return_success_count"]}/{n}' if t['native_return_supported'] else '未提供'
  cells=[t['method'],str(n),str(t['native_finish_count']),mean(t['exploration_time_s']),mean(t['xy_distance_m']),mean(t['occupied_volume_m3']),floors,returned]
  lines.append('| '+' | '.join(cells)+' |')
 lines += ['', '固定参考三维表面覆盖（%）：'+'；'.join(t['method']+' '+mean(t['fixed_reference_3d_coverage'],100) for t in tables)+'。','']
lines += ['## 到层、覆盖与返航分别解读','']
for t in report['tables']:
 if t['method']!='ours':continue
 rows=[r for r in floor_rows if r['valid']=='True' and r['method']=='ours' and r['scene']==t['scene']]
 by_run={rid:[r for r in rows if r['run_id']==rid] for rid in {r['run_id'] for r in rows}}
 all_visited=sum(all(r['physically_visited']=='True' for r in group) for group in by_run.values())
 lines += [f'- {t["scene"]}：全楼层实际到访{all_visited}/{t["valid_trials"]}，独立返航{t["return_success_count"]}/{t["valid_trials"]}；逐层覆盖、整栋三维覆盖和返航全部通过的严格整任务成功{t["full_task_success_count"]}/{t["valid_trials"]}。']
lines += ['', '逐轮探索端点的地面覆盖如下：已结束轮次取冻结时刻，未结束取观测截止；返航补测不反向增加探索冻结值。','', '| 场景 | 轮次 | 端点 | 1层/% | 2层/% | 3层/% | 4层/% |','| --- | --- | --- | --- | --- | --- | --- |']
for scene in sorted({r['scene'] for r in floor_rows if r['method']=='ours'}):
 for trial in (1,2,3):
  rows={r['floor']:r for r in floor_rows if r['valid']=='True' and r['method']=='ours' and r['scene']==scene and int(r['trial_id'])==trial}
  endpoint=next(iter(rows.values()))['endpoint']
  cells=[scene,str(trial),'原生探索结束' if endpoint=='native_exploration_end' else '未结束观测截止']+[f'{100*float(rows[f"floor_{i}"]["ground_coverage_ratio"]):.2f}' if f'floor_{i}' in rows else '—' for i in (1,2,3,4)]
  lines.append('| '+' | '.join(cells)+' |')
lines += ['', '## 代表轮次覆盖曲线','', '按最接近有效原生完成时间均值选轮；没有有效原生完成轮次的方法不伪造代表曲线。','']
for fig in json.loads((summary/'figures/plot_manifest.json').read_text())['figures']:
 name=fig['file_stem'];lines += [f'![{fig["scene"]} / {fig["coverage"]}](../output/paper/20261218/raem_preexperiments/figures/{name}.png)','']
lines += ['', '## 保留失败与比较边界','',
 '- 本方法四层第3次在四楼连续出现`ego_escape_no_safe_exit`，达到公共无进展判据后终止，独立返航未成功；没有原生完成时间，所以本方法四层探索时间为n=2、端点路程/体积为n=3。该真实失败保留在3次分母中；[原始失败证据摘要](../output/paper/20261218/raem_preexperiments/provenance/ours_building_trial3_recovery.json)给出13次安全出口搜索失败的计数及末段日志摘要。',
 '- 原生早停和`execution_no_progress`均按原结果保留。统一无进展窗口120仿真秒；移动/覆盖增长/实际到层/原生探索结束或返航阶段变化可重置窗口，重复规划心跳不算进展。该监督只结算试验，不给基线添加路径、脱困或返航算法。',
 f'- 有效测量24次；另保留外部中断测量{audit["invalid_measurement_attempts"]}次和未启动成功的接入尝试{len(audit["unstarted_launch_attempts"])}次。单层TARE第3次只因外部中断及旧目录冲突补跑；原始JSON不改写、不删除。真实失败结果没有以重跑替代。',
 '- 这些是TARE/FAEL/HPHS原生核心加共同GO2/EGO执行的适配系统，不能称为各项目原配端到端复现。共同单雷达与原生感知/候选假设的差异保留；基线只接真实命中点，不增加自定义自由空间写图、观测站位或跨层策略。公共自由射线与各方法内部地图使用方式不同，需要在论文中披露，不能把本组早停泛化为原算法不具备相应能力。',
 '- TARE在另行原配场景中已有坡道跨平台运动记录；原配结果独立保存在[官方原配复现记录](官方原配探索复现.md)，不混入本表。HPHS/FAEL本组未提供原生返航，不以0%伪装成已测试失败。',
 '- 探索时间短必须与占据体积、逐层覆盖和原生结束情况一起读。本方法到访四层、返航的事实与严格覆盖是否达标分开，不能把预实验包装成20次正式优势结论。','',
 '## 数据与审核','',
 '- [统一定义与运行方式](RAEM式量化对比方案.md)。运行器：`benchmarks/run_raem_preexperiments.py`；量化模块：`src/legbot_exploration/python/legbot_exploration/raem_comparison.py`。',
 '- 原始批次：`log/raem_preexperiment_20261218_v3`；完整统计/曲线/逐层CSV与PNG/PDF：`output/paper/20261218/raem_preexperiments`。',
 '- [完整性审核](../output/paper/20261218/raem_preexperiments/preexperiment_integrity.json)核验每方法每场景重复编号1–3、同条件/同方法版本、固定三维参考、硬件一致、原始结果SHA256和基线核心审核。全部有效轮次三维评测器`evaluator_dropped_frames=0`。',
 '- 批次测量源码冻结身份保持一致；机器人/RL文件及安全阈值未在本批次改动。基线每轮`native_core_audit`和运行分辨率审核通过。既有71项回归检查存于批次validation；报告工具另验证逐层导出采用冻结快照。','']
doc=ROOT/'benchmarks/RAEM式预实验结果.md';doc.write_text('\n'.join(lines)+'\n')
portable=doc.read_text().replace('../output/paper/20261218/raem_preexperiments/','').replace('(scene_provenance.json)','(provenance/scene_provenance.json)').replace('(官方原配探索复现.md)','(../../../../benchmarks/官方原配探索复现.md)')
(output/'RAEM式预实验结果.md').write_text(portable)
shutil.copy2(ROOT/'benchmarks/RAEM式量化对比方案.md',output/'RAEM式量化对比方案.md')
(output/'README.md').write_text('# RAEM式量化预实验\n\n24次有效测量，另保留中断/未启动尝试；预实验，不是20次正式统计。\n\n[完整主表](raem_main_table.md)、[逐轮CSV](raem_trials.csv)、[逐层探索端点](raem_floor_endpoints.csv)、[覆盖曲线](figures/plot_manifest.json)、[完整性审核](preexperiment_integrity.json)。\n\n原始证据位于项目log/raem_preexperiment_20261218_v3，绝对路径和SHA256见审核文件。主说明文档为项目benchmarks/RAEM式预实验结果.md，当前目录内说明副本的表格、图片和审核链接也可直接打开。\n')
(output/'artifact_manifest.json').write_text(json.dumps(dict(stage='preexperiment',batch_id=batch['batch_id'],raw_batch=str(run),valid_trials=24,original_results_unchanged=True,reporting_source_sha256=sources),indent=2)+'\n')
print(doc);print(output)
