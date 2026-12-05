# 项目包结构与启动入口

| 目录 / ROS 包 | 职责 |
| --- | --- |
| `legbot_scan_bringup` | SCAN 专属启动：局部规划、完整探索、平层、跨层、论文测试与路点工具 |
| `legbot_ego_bringup` | EGO 专属启动，以及输入、任务协议与执行网关适配器 |
| `legbot_bringup` | 公共仿真、定位、机器人控制接线、原有 YAML、worlds 和 RViz 资源 |
| `legbot_exploration` | 探索 / PCT 算法、评测与两个后端共用的流程编排 |
| `scan_planner` | SCAN 原生局部地图、优化、执行适配器及共用任务接口 |
| `ego_planner` | EGO 原生局部地图、优化和跟踪器 |
| `compat/legbot_ego_native` | 旧 EGO 包名兼容层；无第二套算法、配置或执行实现 |

## 完整启动

先在工作区根目录运行 `source tools/env.sh`，然后选择一个入口：

```bash
# SCAN 普通探索
ros2 launch legbot_scan_bringup scan_exploration.launch.py
# SCAN 历史对照
ros2 launch legbot_scan_bringup paper_benchmark.launch.py
# EGO 论文完整探索：1 m/s，PCT 0.2 m
ros2 launch legbot_ego_native ego_exploration.launch.py
```

SCAN 默认速度、EGO 默认速度及各自地图配置没有因包迁移而改变。
参数仍由原配置文件提供：公共 / SCAN 的 YAML 保留在 `legbot_bringup/config`，
EGO 独立入口配置在 `legbot_ego_bringup/config/native.yaml`，
探索参数在 `legbot_exploration/config`；论文协议在 `legbot_ego_bringup/config/paper_benchmark.json`，
旧SCAN协议在 `legbot_scan_bringup/config/paper_benchmark.json`。

## 依赖与兼容

两个后端启动包复用公共包和探索包；公共包不反向声明对高层启动包的依赖，避免形成包依赖环。
共用探索流程按选定后端加载对应启动包，因此运行完整探索时必须安装该后端启动包。

旧 `legbot_exploration/launch/paper_benchmark.launch.py` 已删除。
旧 `legbot_bringup` 中的 SCAN/EGO 专属 launch，以及探索包中的平层和
`online_scan` 入口，只保留转发文件。旧 `legbot_ego_native` launch 和两个执行脚本
转发到 `legbot_ego_bringup`；新代码统一引用新包。旧文件的 Python 内部常量不是兼容 API。
请勿同时运行新旧完整入口；两者启动的是同一条执行链。

共用流程编排仍在 `legbot_exploration/launch`，用于避免复制后端无关的启动逻辑。
机器人模型、RL 策略与底层控制器不属于本次整理范围。
