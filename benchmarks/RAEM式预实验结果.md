# RAEM式共同平台预实验结果

批次 `raem_common_preexperiment_20261218_v3`，执行日期2026-12-18至2026-12-19。四方法×两场景×3次，共24次有效测量；这是预实验，未启动每方法每场景20次正式统计。有效的早停和执行失败均保留，不以完成整栋或至少完成一层作为入表条件。

## 场景、平台与固定口径

- 单层：`src/legbot_bringup/worlds/ExplorationFlatCentered.sdf`，由项目`ExplorationFlat.sdf`整体平移(+16,0,0)m得到；出生地面(-11,6,0)m。场景相对几何不变。
- 四层：`src/legbot_bringup/worlds/BuildingCrossLayerTest.sdf`，楼体碰撞/可视网格`Building.dae`；出生地面(-6.75,9.6,0)m；名义地面0、1.46、2.96、4.43m。网格公开副本来源见[场景来源](scene_provenance.json)，不能称为已确认的RAEM原始场景。
- 共同GO2及原有RL、Gazebo Harmonic 8.15.0/Jazzy、真值位姿、单45°雷达0.7–4m、速度上限1m/s；本方法PCT0.2m、共同EGO0.1m、公共评测0.2m。基线可配置占据地图设0.2m，其他候选/地形/拓扑尺度保留原生配置。
- 同一台20逻辑CPU、RTX5070工作站上串行运行。三次为同一固定出生位姿的未设种子重复；trial_id只是重复编号，不冒充随机种子。
- 原生探索结束/开始返航时冻结探索时间、路程和公共占据表面体积。表面体积为公共Bayesian射线更新占据体素数×0.2³，不是建筑实体体积。无原生结束者完成时间为空，另报截止时长及端点路程/体积。
- 逐层成功要求探索端点前实际到访且该层独立地面覆盖≥95%（完成轮次取冻结时刻，未完成取观测截止）；这是本项目补充细则。返航要求显式返航、距固定起点XY≤0.15m、Z≤0.16m、新鲜零速/执行器停止反馈及持续2s独立确认。原生不提供返航则标“未提供”。
- 固定参考三维覆盖作为补充；主曲线采用同场景本方法代表轮次最终探索占据体积归一化，允许超过100%。代表轮次按有效原生完成时间最接近均值选取，不选最佳轮次。

## 对比表

连续值为均值±样本标准差，括号为该列有效样本数。最大/最小值、未结束观察时长及逐轮终止原因见[完整主表](../output/paper/20261218/raem_preexperiments/raem_main_table.md)和[逐轮明细](../output/paper/20261218/raem_preexperiments/raem_trials.csv)。

### BuildingCrossLayerTest.sdf

| 方法 | 有效次数 | 原生探索结束 | 探索时间/s | 实走XY路程/m | 占据表面体积/m³ | 逐层成功 | 独立返航 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| ours | 3 | 2 | 1016.98 ± 98.44（n=2） | 381.66 ± 17.98（n=3） | 606.10 ± 45.46（n=3） | 1层 3/3；2层 0/3；3层 3/3；4层 1/3 | 2/3 |
| TARE | 3 | 3 | 41.13 ± 32.37（n=3） | 12.13 ± 11.66（n=3） | 57.40 ± 35.21（n=3） | 1层 0/3；2层 0/3；3层 0/3；4层 0/3 | 3/3 |
| FAEL | 3 | 3 | 13.87 ± 1.35（n=3） | 0.93 ± 0.34（n=3） | 23.27 ± 3.35（n=3） | 1层 0/3；2层 0/3；3层 0/3；4层 0/3 | 未提供 |
| HPHS | 3 | 0 | —（n=0） | 0.00 ± 0.00（n=3） | 8.83 ± 0.02（n=3） | 1层 0/3；2层 0/3；3层 0/3；4层 0/3 | 未提供 |

固定参考三维表面覆盖（%）：FAEL 3.22 ± 0.46（n=3）；HPHS 1.23 ± 0.00（n=3）；TARE 7.90 ± 4.80（n=3）；ours 84.40 ± 6.43（n=3）。

### ExplorationFlatCentered.sdf

| 方法 | 有效次数 | 原生探索结束 | 探索时间/s | 实走XY路程/m | 占据表面体积/m³ | 逐层成功 | 独立返航 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| ours | 3 | 3 | 663.31 ± 21.86（n=3） | 280.17 ± 12.20（n=3） | 452.86 ± 1.46（n=3） | 1层 3/3 | 3/3 |
| TARE | 3 | 3 | 254.03 ± 101.42（n=3） | 107.96 ± 46.45（n=3） | 203.35 ± 77.95（n=3） | 1层 0/3 | 2/3 |
| FAEL | 3 | 3 | 12.06 ± 0.22（n=3） | 0.82 ± 0.00（n=3） | 11.88 ± 0.08（n=3） | 1层 0/3 | 未提供 |
| HPHS | 3 | 3 | 10.05 ± 0.61（n=3） | 0.99 ± 0.01（n=3） | 12.66 ± 0.14（n=3） | 1层 0/3 | 未提供 |

固定参考三维表面覆盖（%）：FAEL 2.49 ± 0.02（n=3）；HPHS 2.66 ± 0.03（n=3）；TARE 42.91 ± 16.46（n=3）；ours 94.98 ± 0.31（n=3）。

## 到层、覆盖与返航分别解读

- ExplorationFlatCentered.sdf：全楼层实际到访3/3，独立返航3/3；逐层覆盖、整栋三维覆盖和返航全部通过的严格整任务成功2/3。
- BuildingCrossLayerTest.sdf：全楼层实际到访3/3，独立返航2/3；逐层覆盖、整栋三维覆盖和返航全部通过的严格整任务成功0/3。

逐轮探索端点的地面覆盖如下：已结束轮次取冻结时刻，未结束取观测截止；返航补测不反向增加探索冻结值。

| 场景 | 轮次 | 端点 | 1层/% | 2层/% | 3层/% | 4层/% |
| --- | --- | --- | --- | --- | --- | --- |
| BuildingCrossLayerTest.sdf | 1 | 原生探索结束 | 96.25 | 61.15 | 97.83 | 97.05 |
| BuildingCrossLayerTest.sdf | 2 | 原生探索结束 | 96.33 | 83.76 | 97.77 | 94.42 |
| BuildingCrossLayerTest.sdf | 3 | 未结束观测截止 | 96.49 | 74.40 | 97.75 | 14.05 |
| ExplorationFlatCentered.sdf | 1 | 原生探索结束 | 100.00 | — | — | — |
| ExplorationFlatCentered.sdf | 2 | 原生探索结束 | 100.00 | — | — | — |
| ExplorationFlatCentered.sdf | 3 | 原生探索结束 | 99.99 | — | — | — |

## 代表轮次覆盖曲线

按最接近有效原生完成时间均值选轮；没有有效原生完成轮次的方法不伪造代表曲线。

![ExplorationFlatCentered.sdf / relative_occupied_coverage](../output/paper/20261218/raem_preexperiments/figures/61e5ccf6f9a2_preexperiment_relative_occupied_coverage.png)

![ExplorationFlatCentered.sdf / fixed_reference_3d_coverage](../output/paper/20261218/raem_preexperiments/figures/61e5ccf6f9a2_preexperiment_fixed_reference_3d_coverage.png)

![BuildingCrossLayerTest.sdf / relative_occupied_coverage](../output/paper/20261218/raem_preexperiments/figures/991fae197036_preexperiment_relative_occupied_coverage.png)

![BuildingCrossLayerTest.sdf / fixed_reference_3d_coverage](../output/paper/20261218/raem_preexperiments/figures/991fae197036_preexperiment_fixed_reference_3d_coverage.png)


## 保留失败与比较边界

- 本方法四层第3次在四楼连续出现`ego_escape_no_safe_exit`，达到公共无进展判据后终止，独立返航未成功；没有原生完成时间，所以本方法四层探索时间为n=2、端点路程/体积为n=3。该真实失败保留在3次分母中；[原始失败证据摘要](../output/paper/20261218/raem_preexperiments/provenance/ours_building_trial3_recovery.json)给出13次安全出口搜索失败的计数及末段日志摘要。
- 原生早停和`execution_no_progress`均按原结果保留。统一无进展窗口120仿真秒；移动/覆盖增长/实际到层/原生探索结束或返航阶段变化可重置窗口，重复规划心跳不算进展。该监督只结算试验，不给基线添加路径、脱困或返航算法。
- 有效测量24次；另保留外部中断测量1次和未启动成功的接入尝试1次。单层TARE第3次只因外部中断及旧目录冲突补跑；原始JSON不改写、不删除。真实失败结果没有以重跑替代。
- 这些是TARE/FAEL/HPHS原生核心加共同GO2/EGO执行的适配系统，不能称为各项目原配端到端复现。共同单雷达与原生感知/候选假设的差异保留；基线只接真实命中点，不增加自定义自由空间写图、观测站位或跨层策略。公共自由射线与各方法内部地图使用方式不同，需要在论文中披露，不能把本组早停泛化为原算法不具备相应能力。
- TARE在另行原配场景中已有坡道跨平台运动记录；原配结果独立保存在[官方原配复现记录](官方原配探索复现.md)，不混入本表。HPHS/FAEL本组未提供原生返航，不以0%伪装成已测试失败。
- 探索时间短必须与占据体积、逐层覆盖和原生结束情况一起读。本方法到访四层、返航的事实与严格覆盖是否达标分开，不能把预实验包装成20次正式优势结论。

## 数据与审核

- [统一定义与运行方式](RAEM式量化对比方案.md)。运行器：`benchmarks/run_raem_preexperiments.py`；量化模块：`src/legbot_exploration/python/legbot_exploration/raem_comparison.py`。
- 原始批次：`log/raem_preexperiment_20261218_v3`；完整统计/曲线/逐层CSV与PNG/PDF：`output/paper/20261218/raem_preexperiments`。
- [完整性审核](../output/paper/20261218/raem_preexperiments/preexperiment_integrity.json)核验每方法每场景重复编号1–3、同条件/同方法版本、固定三维参考、硬件一致、原始结果SHA256和基线核心审核。全部有效轮次三维评测器`evaluator_dropped_frames=0`。
- 批次测量源码冻结身份保持一致；机器人/RL文件及安全阈值未在本批次改动。基线每轮`native_core_audit`和运行分辨率审核通过。既有71项回归检查存于批次validation；报告工具另验证逐层导出采用冻结快照。

