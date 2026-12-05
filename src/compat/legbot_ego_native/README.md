# 旧 EGO 包名兼容

规范包名为 `legbot_ego_bringup`。此目录仅保留旧的三个 launch 入口和
`ego_task_gateway`、`ego_native_inputs` 两个执行入口，全部转发到新包。
这里没有算法、配置、Python 实现副本。旧 Python 模块导入请改为 `legbot_ego_bringup`。

论文指定命令（1 m/s，PCT 0.2 m）：

```bash
ros2 launch legbot_ego_native ego_exploration.launch.py
```
