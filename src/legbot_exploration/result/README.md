# 探索量化结果

论文入口：

```bash
cd /home/likai/legbot_3D_Nav
source tools/env.sh
ros2 launch legbot_ego_native ego_exploration.launch.py
```

每次试验生成一个JSON，运行中更新，完成、手动结束、中断或超时后写入最终状态。默认速度上限1 m/s，PCT/公共评测0.2 m，EGO局部地图0.1 m。

- `comparison_metrics`：公共传感器实测支撑面覆盖、占据回波体素体积、真实路程、时间与曲线、分层和返航判定。
- `comparison_metrics.exploration_phase`：控制器声明开始返航/结束探索时冻结的附加窗口；完整任务仍继续记录。声明不证明已完成独立参考覆盖。
- `pct_planning_metrics`：所有已结束PCT请求的完整成功率、搜索耗时、节点、路径长度/离散曲率和逐请求记录。分段不是完整成功。
- `floors`：各物理楼层普通探索窗口；与公共传感器覆盖曲线分开。
- `metadata`、`runtime_parameters`、`comparison_conditions`：配置、源代码和参考哈希、评测版本、实际参数一致性。
- `diagnostics`：算法、显示、进程CPU/RSS和测量数据质量。缺失值保持null。

`finalized=false`不是完成试验，参数不一致、重复编号与部分测试均单独标记。失败和超时不能从成功率分母中删除。
占据回波体积不是地面覆盖率、物体内部体积或原论文私有占据实现；PCT全局路径几何不是EGO样条或机身实测轨迹。

手工汇总（可以在末尾指定结果目录）：

```bash
ros2 run legbot_exploration summarize_exploration_metrics
```

生成 `comparison.json`、`paper_comparison.json` 与 `paper_trials.csv`、`paper_curves.csv`、`pct_requests.csv`。
单次采集仍只写一个JSON，CSV在汇总时生成，不额外启动实时轨迹写盘流。

手动结束记录：

```bash
ros2 service call /exploration/benchmark/finish std_srvs/srv/Trigger '{}'
```

此服务只结束记录，不停止机器人。论文入口默认开启记录；`result_directory:=...`可更换目录。
`.reference_cache/`为独立场景参考缓存，不参与机器人规划。
完整文献出处、公式与边界见[量化定义](/home/likai/legbot_3D_Nav/benchmarks/LITERATURE_METRICS.txt)。
