#!/usr/bin/env python3
"""Present an audited checkpoint in one RAEM-style grouped comparison table."""
import argparse
import json
import hashlib
import statistics
from pathlib import Path


def write_table(manuscript):
    data = manuscript / 'experiments/formal'
    report = json.loads((data / 'raem_comparison.json').read_text())
    audit = json.loads((data / 'formal_integrity.json').read_text())
    assert audit['passed']
    n = audit['through_repetition']
    tables = {(t['scene'], t['method']): t for t in report['tables']}
    visits = {(t['scene'], t['method']): t for t in audit['floor_and_return']}
    floor_samples = {}
    for trial in report['trials']:
        if not trial['valid']:
            continue
        source = Path(trial['source_record'])
        content = source.read_bytes()
        assert hashlib.sha256(content).hexdigest() == audit['original_result_sha256'][str(source)]
        raw = json.loads(content)
        comparison = raw['comparison_metrics']
        if trial['native_exploration_finished']:
            rates = comparison['exploration_phase']['floor_coverage_ratio']
        else:
            rates = {f['name']: f['coverage_ratio'] for f in comparison['floors']}
        assert all(0 <= rate <= 1 for rate in rates.values())
        floor_samples.setdefault((trial['scene'], trial['method']), []).append(dict(
            trial_id=trial['trial_id'], endpoint=trial['endpoint'], rates=rates,
            source=str(source), source_sha256=hashlib.sha256(content).hexdigest()))
    derived = []
    scenes = [('ExplorationFlatCentered.sdf', '单层'), ('BuildingCrossLayerTest.sdf', '四层')]
    rows = []
    for scene, label in scenes:
        if rows:
            rows.append(r'\midrule')
        for i, method in enumerate(('TARE', 'FAEL', 'HPHS', 'ours')):
            t, v = tables[scene, method], visits[scene, method]
            assert t['valid_trials'] == n
            name = r'\textbf{本文方法}' if method == 'ours' else method
            cells = [rf'\multirow{{4}}{{*}}{{{label}}}' if i == 0 else '', name]
            for field in ('exploration_time_s', 'xy_distance_m', 'occupied_volume_m3'):
                stats = t[field]
                cells += [f"{stats[k]:.1f}" if stats[k] is not None else '--'
                          for k in ('mean', 'std_sample', 'max', 'min')]
            cov = t['fixed_reference_3d_coverage']
            cells.append(rf"${100*cov['mean']:.2f}\pm{100*cov['std_sample']:.2f}$")
            samples = floor_samples[scene, method]
            assert sorted(s['trial_id'] for s in samples) == list(range(1, n+1))
            floor_names = list(samples[0]['rates'])
            assert all(set(s['rates']) == set(floor_names) for s in samples)
            means = {f: statistics.mean(s['rates'][f] for s in samples)*100 for f in floor_names}
            cells.extend(f"{means[f'floor_{j}']:.2f}" if f'floor_{j}' in means else '--' for j in range(1, 5))
            derived.append(dict(scene=scene, method=method, n=n, floor_mean_percent=means, samples=samples))
            cells.append('/'.join(str(v[f'floor_{j}_visited']) if v[f'floor_{j}_visited'] is not None else '--' for j in range(1, 5)))
            cells.append('未提供' if v['return_success'] is None else f"{v['return_success']}/{n}")
            rows.append(' & '.join(cells) + r' \\')
    table = r'''\begin{table*}[!t]
\caption{两场景四方法的统一量化对比（每场景每方法@N@次，共@TOTAL@次有效试验）}
\label{tab:formal_comparison}
\centering\scriptsize
\renewcommand{\arraystretch}{1.4}
\setlength{\tabcolsep}{2.5pt}
\resizebox{\textwidth}{!}{%
\begin{tabular}{@{}llrrrrrrrrrrrrcrrrrcc@{}}
\toprule
\multirow{2}{*}{场景} & \multirow{2}{*}{方法} & \multicolumn{4}{c}{探索时间（s）} & \multicolumn{4}{c}{实走XY路程（m）} & \multicolumn{4}{c}{占据体积（$\mathrm{m^3}$）} & \multirow{2}{*}{\shortstack{三维覆盖（\%）\\均值$\pm$标准差}} & \multicolumn{4}{c}{逐层探索率（\%）} & \multirow{2}{*}{\shortstack{实际到访\\1/2/3/4层}} & \multirow{2}{*}{\shortstack{独立\\返航}} \\
\cmidrule(lr){3-6}\cmidrule(lr){7-10}\cmidrule(lr){11-14}\cmidrule(lr){16-19}
 & & 均值 & 标准差 & 最大 & 最小 & 均值 & 标准差 & 最大 & 最小 & 均值 & 标准差 & 最大 & 最小 & & 1层 & 2层 & 3层 & 4层 & & \\
\midrule
@ROWS@
\bottomrule
\end{tabular}}
\par\smallskip
\parbox{\textwidth}{\scriptsize
\textbf{注：}“--”表示无原生探索结束样本，无法统计完成时间，或该场景不存在对应楼层；“未提供”表示方法原生未提供返航功能。逐层探索率为独立地面参考覆盖率的@N@次均值；实际到访与返航为次数，分母均为@N@。}
\end{table*}
'''.replace('@N@', str(n)).replace('@TOTAL@', str(audit['valid_measured_trials'])).replace('@ROWS@', '\n'.join(rows))
    (data / 'FormalUnifiedTable.tex').write_text(table)
    (data / 'per_floor_exploration_rates.json').write_text(json.dumps(dict(
        definition='Mean independent ground coverage over all valid exploration endpoints; unfinished runs use observation cutoff. Never final return-phase coverage.',
        groups=derived), ensure_ascii=False, indent=2)+'\n')
    section = manuscript / 'sections/experiment_formal.tex'
    text = section.read_text()
    if r'\input{experiments/formal/FormalUnifiedTable}' not in text:
        start, end = text.index(r'\begin{table*}'), text.index('本文方法的单层与四层固定参考三维覆盖均值')
        text = text[:start] + r'\input{experiments/formal/FormalUnifiedTable}' + '\n\n' + r'表~\ref{tab:formal_comparison}集中报告两个场景中全部方法的探索端点、逐层达标、实际到访与独立返航。' + text[end:]
    text = text.replace(r'\input{experiments/formal/FormalComparisonRows}'+'\n', '').replace(r'\input{experiments/formal/FormalReachRows}'+'\n', '')
    section.write_text(text)
    main = manuscript / 'main.tex'
    main_text = main.read_text().replace('v0.5，', 'v0.6，')
    if r'\usepackage{booktabs,multirow}' not in main_text:
        main_text = main_text.replace(r'\usepackage{graphicx}', r'\usepackage{graphicx}'+'\n'+r'\usepackage{booktabs,multirow}')
    main.write_text(main_text)
    figures = data / 'figures.tex'
    figures.write_text(figures.read_text().replace('width=0.94', 'width=0.92'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manuscript', type=Path)
    write_table(parser.parse_args().manuscript)
