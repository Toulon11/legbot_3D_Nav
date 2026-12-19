#!/usr/bin/env python3
"""Readable review table from exported metrics, with sample sizes and censoring."""
import argparse
import json
from collections import defaultdict
from pathlib import Path


def distribution(d):
    if not d['count']:return '—（n=0）'
    std='—' if d['std_sample'] is None else f'{d["std_sample"]:.2f}'
    return f'{d["mean"]:.2f} ± {std} [{d["min"]:.2f}, {d["max"]:.2f}]；n={d["count"]}'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('summary',type=Path)
    args=p.parse_args()
    report=json.loads((args.summary/'raem_comparison.json').read_text())
    lines=['# RAEM式量化预实验实测表','',
        '每个分布为均值±样本标准差 [最小值, 最大值]，单次没有标准差。探索时间只统计原生结束轮次；未结束轮次的观测时长单列。路程、体积使用原生探索结束或未结束观测截止端点。', '',
        '本表包含预实验；有效的局部探索或早停结果不因整栋未完成而排除。接入/测量失效保留在明细中，不当作算法能力失败。不同条件摘要及代码版本分表，不进行隐式合并。','']
    groups=defaultdict(list)
    for t in report['tables']:
        groups[(t['scene'],t['condition_sha256'],t['experiment_stage'])].append(t)
    for (scene,condition,stage),tables in sorted(groups.items()):
        floors=sorted({f for t in tables for f in t['floor_success_counts']})
        columns=['方法','有效/已记录','原生结束','探索时间/s','实走XY距离/m','占据表面体积/m³']+floors+['独立返航']
        lines += [f'## 同场景对比：{scene} / {stage}', '',
                  f'条件 `{condition[:12]}`；各方法的冻结版本与无效原因见下方明细。','',
                  '| '+' | '.join(columns)+' |','| '+' | '.join(['---']*len(columns))+' |']
        for t in sorted(tables,key=lambda t:({'ours':0,'TARE':1,'FAEL':2,'HPHS':3}.get(t['method'],4),t['version_sha256'])):
            n=t['valid_trials']
            cells=[t['method'],f'{n}/{t["runs_found"]}',str(t['native_finish_count'])]
            cells += [distribution(t[k]) for k in ('exploration_time_s','xy_distance_m','occupied_volume_m3')]
            cells += [f'{t["floor_success_counts"].get(f,0)}/{n}' for f in floors]
            cells += [f'{t["return_success_count"]}/{n}' if t['native_return_supported'] else '未提供']
            lines.append('| '+' | '.join(cells)+' |')
        lines += ['', '未结束轮次的路程和体积是观测截止值；各列的 n 不同不能忽略。逐层成功要求实际到访且地面覆盖≥95%，返航另行独立确认。','']
    for t in report['tables']:
        n=t['valid_trials']
        lines += [f'## {t["scene"]} / {t["method"]} / {t["experiment_stage"]}', '',
            f'条件 `{t["condition_sha256"][:12]}`；版本 `{t["version_sha256"][:12]}`；已记录{t["runs_found"]}/{t["planned_repetitions"]}轮，有效{n}轮，无效{t["invalid_trials"]}轮。','',
            '| 探索时间/s | 实走XY距离/m | 占据表面体积/m³ |', '| --- | --- | --- |',
            '| '+' | '.join(distribution(t[k]) for k in ('exploration_time_s','xy_distance_m','occupied_volume_m3'))+' |','',
            f'原生探索结束：{t["native_finish_count"]}；未结束：{t["unfinished_count"]}。未结束观测时长/s：{distribution(t["unfinished_observation_time_s"])}。','',
            '逐层成功：'+'，'.join(f'{k}：{v}/{n}' for k,v in t['floor_success_counts'].items())+'。', '',
            ('独立返航：'+f'{t["return_success_count"]}/{n}，其中显式尝试{t["return_attempt_count"]}轮。' if t['native_return_supported']
             else '独立返航：原生未提供。'),'',
            '固定参考三维覆盖比例：'+distribution(t['fixed_reference_3d_coverage'])+'。', '',
            ('代表轮次：`'+t['representative_run_id']+'`。' if t['representative_run_id']
             else '代表曲线：无有效原生探索结束轮次，未绘制。')+
            f' 公共相对覆盖分母状态：`{t["relative_curve_status"]}`。', '']
    (args.summary/'raem_main_table.md').write_text('\n'.join(lines)+'\n')
    print(args.summary/'raem_main_table.md')


if __name__=='__main__':main()
