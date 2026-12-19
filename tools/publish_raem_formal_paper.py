#!/usr/bin/env python3
"""Build a new manuscript version from the completed and audited formal batch."""
import argparse
import datetime
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

from audit_raem_formal import audit_formal
from run_raem_formal import REPETITIONS, REPETITION_LIMITS, read_json, summary_directory

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'output/paper/20261219/manuscript'
LABELS = {'ours': '本文方法', 'TARE': 'TARE', 'FAEL': 'FAEL', 'HPHS': 'HPHS'}
SCENES = {'ExplorationFlatCentered.sdf': '单层', 'BuildingCrossLayerTest.sdf': '四层'}


def latex_stats(stats, *, scale=1, extremes=True):
    if not stats['count']:
        return '--'
    mean = f"{stats['mean'] * scale:.2f}"
    std = stats['std_sample']
    center = f"${mean}$" if std is None else rf"${mean}\pm{std * scale:.2f}$"
    if not extremes:
        return center
    return rf"\shortstack{{{center}\\${stats['min'] * scale:.2f}$--${stats['max'] * scale:.2f}$}}"


def fraction(count, through):
    return '未提供' if count is None else f'{count}/{through}'


def emit_rows(out, comparisons, counts, through):
    overview, reach = [], []
    for scene, label in SCENES.items():
        overview.append(rf"\textbf{{{label}}} & & & & & & & \\")
        for method, name in LABELS.items():
            table = comparisons[scene, method]
            missions = counts[scene, method]
            floors = table['floor_success_counts']
            overview.append(' & '.join([
                name, fraction(table['native_finish_count'], through), latex_stats(table['exploration_time_s']),
                latex_stats(table['xy_distance_m']), latex_stats(table['occupied_volume_m3']),
                latex_stats(table['fixed_reference_3d_coverage'], scale=100, extremes=False),
                '/'.join(str(floors.get(f'floor_{i}', '--')) for i in range(1, 5)),
                fraction(table['return_success_count'], through),
            ]) + r' \\[2pt]')
            if scene.startswith('Building'):
                reach.append(' & '.join([
                    name, *(str(missions[f'floor_{i}_visited']) for i in range(1, 5)),
                    fraction(missions['upper_floor_visited'], through), fraction(missions['all_floors_visited'], through),
                    fraction(missions['return_success_after_upper_visit'], through),
                    fraction(missions['return_success_after_all_floors'], through),
                    fraction(missions['strict_mission_success'], through),
                ]) + r' \\')
        if label == '单层':
            overview.append(r'\hline')
    for macro, rows in [('FormalComparisonRows', overview), ('FormalReachRows', reach)]:
        text = '\\newcommand{\\' + macro + '}{%\n' + '%\n'.join(rows) + '%\n}\n'
        (out / (macro + '.tex')).write_text(text, encoding='utf-8')


def put_text(path, old, new):
    text = path.read_text()
    if old not in text:
        raise ValueError(f'Expected source text not found in {path}: {old}')
    path.write_text(text.replace(old, new, 1))


def build_manuscript(batch, output, audit, through):
    summary = summary_directory(batch, through)
    total = audit['valid_measured_trials']
    full = audit['full_formal_batch']
    scope = '正式重复实验' if full else '正式批次阶段分析'
    scope_note = '' if full else f'本节报告固定编号1至{through}的阶段结果，完整协议每方法每场景计划20次。'
    report = read_json(summary / 'raem_comparison.json')
    comparisons = {(t['scene'], t['method']): t for t in report['tables']}
    counts = {(m['scene'], m['method']): m for m in audit['floor_and_return']}
    ours_flat = counts['ExplorationFlatCentered.sdf', 'ours']
    ours_building = counts['BuildingCrossLayerTest.sdf', 'ours']
    flat_coverage = comparisons['ExplorationFlatCentered.sdf', 'ours']['fixed_reference_3d_coverage']['mean'] * 100
    building_coverage = comparisons['BuildingCrossLayerTest.sdf', 'ours']['fixed_reference_3d_coverage']['mean'] * 100
    floors = comparisons['BuildingCrossLayerTest.sdf', 'ours']['floor_success_counts']
    subprocess.run([str(ROOT / '.venv-jazzy/bin/python'), str(ROOT / 'tools/plot_raem_comparison.py'), str(summary)], check=True)

    shutil.copytree(BASE, output, ignore=shutil.ignore_patterns(
        'main.aux', 'main.log', 'main.pdf', 'main.xdv', 'main.fdb_latexmk', 'main.fls', '__pycache__'))
    formal = output / 'experiments/formal'
    shutil.copytree(summary, formal)
    shutil.copy2(batch / 'batch.json', formal / 'batch.json')
    shutil.copytree(batch / 'protocols', formal / 'protocols')
    emit_rows(formal, comparisons, counts, through)
    figures = read_json(formal / 'figures/plot_manifest.json')['figures']
    figure_tex = []
    for scene, label in SCENES.items():
        available = {f['coverage']: f for f in figures if f['scene'] == scene}
        figure = available.get('relative_occupied_coverage') or available.get('fixed_reference_3d_coverage')
        if not figure:
            figure_tex.append(f'{label}场景无可绘制的有效原生结束代表曲线。')
            continue
        kind = '相对占据体积' if figure['coverage'] == 'relative_occupied_coverage' else '固定参考三维表面覆盖'
        scene_key = 'building' if scene.startswith('Building') else 'flat'
        figure_tex.append(rf'''\begin{{figure*}}[!t]
\centering
\includegraphics[width=0.94\textwidth]{{experiments/formal/figures/{figure['file_stem']}.pdf}}
\caption{{{label}场景的代表轮次{kind}随仿真时间（左）和实际水平路程（右）的变化。}}
\label{{fig:formal_{scene_key}}}
\end{{figure*}}''')
    (formal / 'figures.tex').write_text('\n\n'.join(figure_tex) + '\n')
    section = (ROOT / 'benchmarks/raem_formal_paper_section.tex').read_text()
    replacements = {
        '@SCOPE@': scope,
        '@SCOPE_NOTE@': scope_note,
        '@REPETITIONS@': str(through),
        '@TOTAL@': str(total),
        '@FLAT_COVERAGE@': f'{flat_coverage:.2f}',
        '@BUILDING_COVERAGE@': f'{building_coverage:.2f}',
        '@BUILDING_ALL_VISITS@': str(ours_building['all_floors_visited']),
        '@FLAT_RETURN@': str(ours_flat['return_success']),
        '@BUILDING_RETURN@': str(ours_building['return_success']),
        '@BUILDING_STRICT@': str(ours_building['strict_mission_success']),
        '@BUILDING_FLOOR_SUCCESS@': '/'.join(str(floors[f'floor_{i}']) for i in range(1, 5)),
        '@EXTERNAL_ATTEMPTS@': str(len(audit['invalid_measurements'])),
    }
    for tag, value in replacements.items():
        section = section.replace(tag, value)
    (output / 'sections/experiment_formal.tex').write_text(section)
    experiment = output / 'sections/experiments.tex'
    put_text(experiment, r'\input{sections/experiment_precomparison}', r'\input{sections/experiment_formal}')
    put_text(experiment, '四方法预实验', f'四方法{scope}')
    put_text(experiment, '共同平台预实验采用相同的位姿来源', '共同平台正式批次采用相同的位姿来源')
    put_text(experiment, '共同平台预实验 & 2场景、4方法各3次', f'共同平台{scope} & 2场景、4方法各{through}次')
    put_text(experiment, '共同平台预实验之前', '正式重复实验之前')
    text = experiment.read_text().split(r'\subsection{有效性边界}', 1)[0]
    experiment.write_text(text.rstrip() + '\n')
    results = (f'本文方法在四层场景的固定参考三维表面覆盖均值为{building_coverage:.2f}\\%，'
               f'全层实际到访{ours_building["all_floors_visited"]}/{through}，'
               f'独立返航{ours_building["return_success"]}/{through}，'
               f'严格整任务成功{ours_building["strict_mission_success"]}/{through}。')
    abstract = output / 'sections/abstract.tex'
    prefix = abstract.read_text().split('在Gazebo真值定位下，', 1)[0]
    abstract.write_text(prefix + f'在采用Gazebo真值位姿的两个仿真场景中，本文报告四种方法各{through}次重复的{scope}，共{total}次有效试验。'
                        + results + '\n')
    conclusion = output / 'sections/conclusion.tex'
    conclusion.write_text(r'\section{结论与局限}' + '\n'
                          '本文提出基于实测支撑与净空证据的增量层析自主探索方法，'
                          '将物理区间建图、前沿站位选择和在线层析导航接入同一跨层探索闭环。' + results + scope_note +
                          '\n\n实验固定了两个场景的出生位姿，并使用Gazebo真值位姿、规则激光回波和共同EGO局部执行器。'
                          '结果反映该设定下的观测与运动能力。其它传感器配置、实机定位误差及跨层调度各组件的效果仍需单独验证。\n')
    today = datetime.date.today()
    put_text(output / 'main.tex', 'v0.4，2026年12月19日', f'v0.5，{today.year}年{today.month}月{today.day}日')
    title = '实验设置与正式结果' if full else '实验设置与阶段结果'
    put_text(output / 'main.tex', '实验设置与初步结果', title)
    (output / '写作说明.txt').write_text(
        f'v0.5。正式批次 {audit["batch_id"]}，每组合前{through}次，共{total}次有效测量。{scope_note}\n'
        '实验表格、图与原始结果核验记录见 experiments/formal。\n'
        '重新编译：latexmk -xelatex -interaction=nonstopmode -halt-on-error main.tex\n')
    subprocess.run(['latexmk', '-xelatex', '-interaction=nonstopmode', '-halt-on-error', 'main.tex'],
                   cwd=output, check=True)
    compile_log = (output / 'main.log').read_text()
    if 'There were undefined references' in compile_log or 'Missing character:' in compile_log:
        raise ValueError('Compiled manuscript has unresolved references or missing glyphs.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('output', type=Path, help='New manuscript directory')
    parser.add_argument('--through-repetition', type=int,
                        choices=REPETITION_LIMITS, default=REPETITIONS)
    args = parser.parse_args()
    batch, output = args.batch.resolve(), args.output.resolve()
    through = args.through_repetition
    if output.exists():
        raise FileExistsError(output)
    if str(through) not in read_json(batch / 'batch.json').get('audited_checkpoints', {}):
        raise ValueError('The selected repetition range has not passed the batch audit.')
    audit = audit_formal(batch, through)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.paper-build-', dir=output.parent) as staging:
        manuscript = Path(staging) / 'manuscript'
        build_manuscript(batch, manuscript, audit, through)
        manuscript.rename(output)
    print(output / 'main.pdf')


if __name__ == '__main__':
    main()
