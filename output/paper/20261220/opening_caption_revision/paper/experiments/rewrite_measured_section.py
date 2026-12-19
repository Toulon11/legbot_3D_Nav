"""Replace preliminary narrative only after a fully valid four-floor return."""
import json
from pathlib import Path


def main():
    root=Path(__file__).resolve().parents[1]
    a=json.loads((root/'experiments/pipeline_trial.json').read_text())
    g=a['comparison_metrics'];v=a['voxel_metrics'];e=g['exploration_phase']
    assert g['returned_home'] and all(f['visited'] for f in g['floors'])
    assert v['measurement_valid'] and v['exploration_phase']['sensor_window_valid']
    target=root/'sections/experiments.tex';old=(root/'experiments/section_source.tex').read_text()
    setup=old[old.index('\\subsection{实验平台'):old.index('\\subsection{独立覆盖')]
    begin=setup.index('本节报告');end=setup.index('\n\n',begin)
    setup=setup[:begin]+'本节报告给定四层场景中的一次仿真流程验证，并给出独立测量、开源基线适用范围及接口验收记录。当前尚未构成重复统计或方法间性能对比。探索阶段、返航阶段、覆盖达标和测量有效性分别记录，避免将任务流程结束等同于全部区域已被观测。'+setup[end:]
    setup=setup.replace('本轮使用EGO作为','本轮关闭Gazebo图形界面与RViz，保留传感器和记录器。使用EGO作为')
    metrics=old[old.index('\\subsection{独立覆盖'):old.index('\\subsection{四层访问、返航与有效三维测量}')]
    result=r'''
\subsection{四层访问、返航与有效三维测量}
\label{subsec:experiment_single_run}
本轮机器人通过三次上行抵达四楼，探索阶段收尾后自主返回起点，并通过全零指令、实测停止及位置容差的独立返航验收。公共地面与三维评测均有效，三维处理零丢帧，探索阶段样本边界有效，阶段及最终几何评分均完整。表~\ref{tab:experiment_time_distance}给出一次运行的阶段统计，不代表跨轮均值或成功率。

\begin{table}[!t]
\caption{单次四层访问与返航的阶段统计}
\label{tab:experiment_time_distance}
\centering\footnotesize
\renewcommand{\arraystretch}{1.16}\setlength{\tabcolsep}{6pt}
\begin{tabular}{@{}lrr@{}}
\hline
阶段 & 仿真耗时(s) & 实际水平路程(m) \\
\hline
探索阶段 & \MeasuredExpTime & \MeasuredExpDistance \\
返航阶段 & \MeasuredReturnTime & \MeasuredReturnDistance \\
全流程 & \MeasuredTotalTime & \MeasuredTotalDistance \\
\hline
\end{tabular}
\par\smallskip
\parbox{0.96\columnwidth}{\scriptsize 探索结束由控制器进入返航阶段确定；全流程结束由独立停止门槛确定。补扫及停等包含在任务时间内。}
\end{table}

探索结束时地面命中覆盖为\MeasuredGroundExp\%，返航结束后为\MeasuredGroundFinal\%；固定三维参考体素覆盖分别为\MeasuredVoxelExp\%与\MeasuredVoxelFinal\%。探索阶段的$t_{95}$记录为“\MeasuredTninetyfive”。占据状态会被后续有效自由射线更新，因此阶段与最终覆盖不要求严格单调。图~\ref{fig:experiment_measured_coverage}同时展示地面命中与三维体素覆盖，避免将地面覆盖替代三维结论。

\begin{figure*}[!t]
\centering
\includegraphics[width=0.98\textwidth]{figures/experiment_pipeline_coverage.pdf}
\caption{单次有效管线验证中的公共覆盖随(a)仿真时间和(b)实测水平路程变化。虚线为95\%阈值，竖向点线为探索阶段结束，灰色区域为返航。覆盖未平滑，无跨轮均值或标准差；三维覆盖约每5仿真秒采样，对应距离由实测位移曲线按时间插值。}
\label{fig:experiment_measured_coverage}
\end{figure*}

\begin{table}[!t]
\caption{单次运行的分层实测地面命中覆盖率(\%)}
\label{tab:experiment_floor_coverage}
\centering\footnotesize
\renewcommand{\arraystretch}{1.16}\setlength{\tabcolsep}{6pt}
\begin{tabular}{@{}lrr@{}}
\hline
楼层 & 探索结束 & 返航结束 \\
\hline
\MeasuredFloorRows
\hline
\end{tabular}
\par\smallskip
\parbox{0.96\columnwidth}{\scriptsize 地面参考命中指标，不代表墙柱等三维表面全部覆盖，也不表示所有位置都可安全停车。}
\end{table}

__COVERAGE_LIMIT__

表~\ref{tab:experiment_geometry}报告共同观测表面的几何指标。距离阈值召回与严格同格的体素命中是不同定义，高F1不能代替95\%体素覆盖达标。规则GPU回波和真值配准也使该结果不同于真实SLAM重建，不能据此声称实机建图精度。

\begin{table}[!t]
\caption{单次运行的公共表面几何指标(\%)}
\label{tab:experiment_geometry}
\centering\footnotesize
\renewcommand{\arraystretch}{1.16}\setlength{\tabcolsep}{4pt}
\begin{tabular}{@{}rrrrr@{}}
\hline
$\tau$(cm) & $P_{\mathrm e}$ & $R_{\mathrm e}$ & $F1_{\mathrm e}$ & $F1_{\mathrm{all}}$ \\
\hline
\MeasuredGeometryRows
\hline
\end{tabular}
\par\smallskip
\parbox{0.96\columnwidth}{\scriptsize 下标e为探索结束冻结样本，all为最终停止样本。两者不是独立重复试验。}
\end{table}

\subsection{在线规划开销与统计范围}
\label{subsec:experiment_planning_cost}
本轮记录\MeasuredRequests 次在线PCT请求，其中\MeasuredComplete 次返回完整可执行路线、\MeasuredPartial 次返回可用分段路线，完整结果比例为\MeasuredCompleteRate\%。起终点及地图由探索过程动态生成，拒绝结果还包括目标、楼层及安全约束，因此这个比例不是固定地图上原生A*的独立成功率。

\begin{table}[!t]
\caption{一次运行内的在线规划耗时统计(ms)}
\label{tab:experiment_planning_cost}
\centering\footnotesize
\renewcommand{\arraystretch}{1.16}\setlength{\tabcolsep}{3pt}
\begin{tabular}{@{}lrrrr@{}}
\hline
统计范围 & 样本数 & 均值 & 中位数 & P95 \\
\hline
\MeasuredTimingRows
\hline
\end{tabular}
\par\smallskip
\parbox{0.96\columnwidth}{\scriptsize 请求总延迟包含必要的安全与连接验收，不含结果序列化。原生搜索包含安全回调并按锚点尝试累加；缺失计时不补零。样本不是独立探索试验。}
\end{table}

请求总延迟均值为\MeasuredQueryMean ms，P95为\MeasuredQueryPninetyfive ms。本轮PCT几何优化关闭，EGO承担局部轨迹生成；EGO耗时不填作PCT优化时间。以上统计不包括选簇、局部优化或整个系统的全部开销。PCT专项对照仍须另固定地图、起终点和曲率定义，不能用在线请求混合分布代替固定查询实验。

'''
    low=[{'floor_1':'一楼','floor_2':'二楼','floor_3':'三楼','floor_4':'四楼'}[f['name']] for f in g['floors'] if f['coverage_ratio']<.95]
    limit=('最终'+ '、'.join(low)+r'的地面覆盖仍低于95\%，' if low else r'各层最终地面覆盖均达到95\%，')+'四层被抵达和返航完成均应与严格覆盖结果分开解释。'
    if not v['exploration_phase']['coverage_success']:limit+=r'本轮探索阶段三维体素覆盖未达到95\%，故不记为严格三维覆盖任务成功。'
    result=result.replace('__COVERAGE_LIMIT__',limit)
    baseline=old[old.index('\\subsection{开源基线适用范围'):old.index('\\subsection{有效性边界')]
    discussion=r'''
\subsection{有效性边界与后续实验分组}
本轮只支持给定场景、真值定位和固定单雷达条件下的四层访问、返航及有效独立测量，不构成重复成功率、跨场景稳定性或相对基线优势结论。此前三维评测丢失33帧的历史运行保留为诊断档案，不纳入本节有效三维表格，也不与修正后软件版本合并为重复统计。

后续单层共同效率组比较本方法、FAEL、TARE和HPHS；多层能力组优先验证本方法和TARE，其余方法的表示及接口适用性另列。各方法完成适用组接口验收后，先做每场景3次预实验，再冻结版本并做每方法每场景20次正式重复。共同覆盖阈值成绩与原生结束时成绩同时报告；未达到阈值不能因提前结束获得虚假的时间优势。接口未验收不计算法失败，验收后的真实失败、超时及覆盖不足保留在分母中，测量失效另行计数并补测。

跨层消融计划比较完整方法与关闭跨层调度的配置，其余建图、观测点、安全与执行条件保持一致。开关及消融数据尚未完成，不预填提升百分比。算法内部地图误差、真实定位漂移及单雷达观测缺口仍需专门验证，不能用公共表面覆盖或单次任务闭环替代。
'''
    target.write_text('% Generated from finalized valid pipeline data and archived interface evidence.\n\\input{experiments/pipeline_values}\n\\input{experiments/interface_values}\n\n'+setup+metrics+result+baseline+discussion)
    abstract=root/'sections/abstract.tex';text=abstract.read_text();start=text.index('在单次四层建筑的Gazebo')
    text=text[:start]+'在单次四层建筑的Gazebo真值定位仿真中，系统完成了四层访问与自动返航，独立三维评测零丢帧并完成阶段和最终表面评分；严格覆盖达标及重复对照性能仍须分别验证。\n';abstract.write_text(text)
    conclusion=r'''\section{结论与局限}
本文提出基于实测支撑与净空证据的增量层析自主探索方法，将同列物理区间维护、前沿与观测站位判断、按需层析搜索及受阻推进组织为一致的探索执行链。单次四层仿真验证了物理到层、自动返航和公共三维测量的闭环，但覆盖达标与流程完成仍须分别判断。

当前实验采用真值定位和规则激光回波近似，只有单次有效管线记录，开源基线仍有适配与适用范围限制，不能给出实机定位精度、统计稳定性或方法优越性结论。后续应完成适用组的重复对照与跨层调度消融，并进一步分析观测缺口、地图离散误差和定位扰动。
'''
    (root/'sections/conclusion.tex').write_text(conclusion)
    main_file=root/'main.tex';main_text=main_file.read_text();anchor='% 基线及重复试验待实测后补充，不预填比较结论。'
    assert main_text.count(anchor)==1
    if '\\input{sections/conclusion}' not in main_text:main_file.write_text(main_text.replace(anchor,'\\input{sections/conclusion}\n'+anchor))
    print('Wrote valid single-run experiment section and bounded conclusions.')


if __name__=='__main__':main()
