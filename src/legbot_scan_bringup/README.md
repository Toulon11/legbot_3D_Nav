# SCAN 启动包

本包管理 SCAN 启动入口，不包含第二套局部规划或运动控制实现。

| 启动文件 | 用途 |
| --- | --- |
| `scan_exploration.launch.py` | 普通完整自主探索，复用公共流程并指定 SCAN 后端 |
| `scan_cross_layer.launch.py` | 跨层探索 |
| `scan_flat_exploration.launch.py` | 单层场景探索 |
| `paper_benchmark.launch.py` | 原四层论文协议入口 |
| `pct_cross_floor_demo.launch.py` | 离线 PCT 跨层演示 |
| `scan.launch.py` | 仅启动 SCAN、执行适配器和恢复任务接口 |
| `online_scan.launch.py` | 原在线 SCAN 配置入口 |
| `scan_rviz.launch.py` | SCAN 显示，复用公共 RViz 启动器 |
| `scan_waypoints.launch.py` | 路点协调器 |
| `scan_keypoint_recorder.launch.py` | 关键点记录 |

原始参数文件、地图和显示资源继续使用 `legbot_bringup`；论文协议继续使用
`legbot_scan_bringup/config/paper_benchmark.json`，仅用于历史对照。迁移不改变配置值。
当前论文使用 `ros2 launch legbot_ego_native ego_exploration.launch.py`，配置在EGO启动包。

```bash
source tools/env.sh
ros2 launch legbot_scan_bringup paper_benchmark.launch.py
```

旧启动命令作为轻量转发保留。新代码和文档使用本包入口；完整仿真每次只启动一套。
