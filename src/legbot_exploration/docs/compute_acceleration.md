# CPU/CUDA 批量计算

## 2026-12-03：观测站位合批

普通平层观测带搜索现在把正常搜索已经生成、尚未验收的站位放入有界候选池，
最多汇合 `pct_floor_observer_batch_clusters`（默认4）个簇，每簇最多
`pct_floor_observer_batch_poses`（默认16）个站位。不会为凑GPU批量提前搜索远簇，
已经在CPU验收的站位会退出这个数值队列，不反向重复计算。

每个站位只打包自身实际关联的前沿及候选朝向，使用不等长的“视角—目标”配对数组，
不构造不同簇之间无关的笛卡尔积。GPU计算安装雷达坐标变换、距离、视场及量程，
通过初筛的射线共享一次局部占据区间打包/上传，再调用既有遮挡内核。
实际支撑、净空、停车范围、最终接受视角的公共验收及任务/路线调度仍在CPU；
GPU提供筛选上界，不能凭GPU未发现障碍就授权停车。
大批量停车足迹可复用原有 `_prime_stops` / `reduce_stops` 接口，
但保留 `pct_gpu_min_stop_items` 阈值，未强迫小整数归约使用GPU。

同地图代次内复用视角数值结果及原有逐点验收缓存。点云证据、地图/前沿版本、
共享查询高度切片或相关参数变化时，数值队列/筛选缓存失效；
最终验收缓存继续按真实支撑和射线依赖检查。队列与数值缓存受簇数/站位数限制，
没有复制整张PCT地图，没有改簇优先级、动态距离带、A*或运动控制。

新增可配置参数（`config/multi_layer_map.yaml`）：

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `pct_floor_observer_batch_enabled` | true | 启用已有候选合批 |
| `pct_floor_observer_batch_clusters` | 4 | 跨簇队列上限 |
| `pct_floor_observer_batch_poses` | 16 | 每簇准备站位数上限 |
| `pct_floor_observer_batch_budget_fraction` | 0.25 | 准备工作使用剩余查询预算的比例 |
| `pct_gpu_min_observer_pairs` | 32768 | 新视角/目标对达到此量才自动用GPU |
| `pct_gpu_min_observer_ray_pairs` | 4096 | FOV之后的有效射线启用GPU阈值 |

阈值同时受已有GPU内存预算限制。小批量直接CPU；已缓存视角不为扩大距离带重新计算。
数值边界交回原标量判定。`observer_fields`、`observer_occlusion` 的计算统计包含
CPU打包、上传/下载字节数；`pct_observer_batch_prepared/poses/pairs/ms` 暴露当轮合批状态。
`prepared`表示数值筛选已准备，不等于最终站位已被安全接纳。

验证工具：

```bash
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts \
  ./tools/pct_python tools/benchmark_observer_batches.py --repeats 3 --json /tmp/observer_batches.json
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts \
  ./tools/pct_python tools/benchmark_frontier_observer_queries.py --repeats 3 --json /tmp/frontier_queries.json
```

第一项包含合批打包、传输和公共停车/视角验收；第二项还包含实际前沿查询、
观测带生成与连续多个簇的查询。均在计时区间之外构图，比较前后簇、站位、朝向及失败判定。
需要分别看遮挡与开阔、小批量与大批量，不能用射线内核或一批全部受遮挡视角的提速比例
推算完整楼栋探索耗时。实测大批量遮挡验收有明显收益，开阔或小批量完整查询未证明统一提速。
曾尝试提前展开多个簇，端到端测试发现额外几何工作使查询变慢，已移除该做法。
诊断、原始回放与验证见 `log/observer_gpu_batch_20261203/`。

## 2026-12-03：前沿簇的小变化维护

前沿簇仍按水平八邻接精确维护。本轮减少“大簇、少量变化”的重复工作：

- 同一簇的局部增删通过局部连通证书后，只替换变化的空间片段、修改新增/删除成员的映射；远处片段及其观测缓存继续复用。无法确认局部连通、真实分裂或多簇合并时，仍使用原来的精确处理。
- 拓扑不变的高度或支撑来源变化，不再删除并重插整个簇。缓存簇内按XY排序的成员引用及坐标数组，少量高度变化只更新对应行；仅来源变化时复用几何，仍更新版本并使依赖的观测缓存失效。
- 代表点仍为原规则：按物理坐标逐轴中位数，取最近的真实成员，平局按原字典序处理；不是改成质心。成员显示采样、计数和任务优先级不变。重复XY输入保留一般去重路径；大批量变化一次性整理，避免连续插入退化。
- 全局提交只写入真正改变归属的成员，不再为每个刷新簇重复写入全部成员。

新增工作量诊断：`cluster_metadata_members`为重算几何摘要的成员数，`cluster_membership_writes`为切片簇索引写入数，`cluster_delta_updates`为通过局部证书的更新数，`fragment_members_processed`和`fragments_reused`为片段整理量及复用数。它们补充原来的BFS访问数，不能仅凭BFS访问少就断言整个更新便宜。

这部分的主要开销是Python集合、映射与重复整理，本轮在CPU减少重复工作，没有新增GPU连通聚类。每个普通簇额外保留坐标数组和成员引用，约32字节/成员的数组及引用载荷（不含对象头）；不是复制PCT地形地图。旧几何不被新提交原地修改。

同输入CPU隔离测试，3次中位数、含簇目录提交、无cProfile：8000成员簇追加一格10.96→1.37ms，高度更新6.48→0.66ms，仅来源变化6.51→0.41ms；81帧簇编号、成员、代表点、显示及物理任务关系一致。真实分裂和大合并未获得稳定明显收益；最终整图45帧也一致，小图初始更新135.63→135.54ms，没有显著整轮收益，不能外推为楼栋任务提速。完整结果与既有测试失败的基准核对见`log/frontier_optimization_20261203/实施与验证.txt`。

```bash
source tools/env.sh
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts:$PYTHONPATH \
  ./tools/pct_python tools/benchmark_frontier_updates.py \
  --reference-root log/frontier_optimization_20261203 --repeats 3 \
  --json /tmp/frontier_updates.json
```

2026-12-03新增：实测射线净空遍历可在CUDA执行，`pct_gpu_min_ray_points`默认8192。GPU用有界的单帧临时体素标记合并实际射线穿过的体素，再下载排序后的索引，用原生C++压缩成原有列区间。它不是第二张累计地图，不推断无回波方向为空闲，也不恢复SCAN预测障碍。

射线端点体素不清空，边/角点零长度接触不生成证据；负坐标、非默认分辨率和量程截断沿用原规则。CPU仍拥有物理表面身份、有序融合与累计证据。设备内存预算不足、批次小或数值比较接近边界时，明确回退规范CPU遍历；强制CUDA也保留不支持条件的CPU处理，真正的设备执行错误仍报错。auto设备错误记录后回退，不提交半份GPU证据。

`compute.phases.trace_free_columns`及`compute.totals.trace_free_columns`记录采用的后端、上传/设备/下载/压缩耗时、次数和CPU回退原因。设备计时不等于整轮加速：传输和CPU压缩必须一起比较。旧CPU路径保留，`native_updates=False`仍可使用原Python射线参考。

本轮还清理了区间图中计算后立即被覆写的旧水平面噪声筛选，以及恒为1的方向数组；固定切片兼容接口、成熟冻结/Welford顺序和墙柱实际合并规则保持。变更前完整Python包保存在`log/gpu_cleanup_20261203/reference_mapping/`。

回放命令：

```bash
source tools/env.sh
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts:$PYTHONPATH \
  ./tools/pct_python tools/benchmark_pct_rays.py --repeats 3 \
  --json log/gpu_cleanup_20261203/ray_benchmark.json
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts:$PYTHONPATH \
  ./tools/pct_python tools/benchmark_pct_optimization.py \
  --reference-root log/gpu_cleanup_20261203 --repeats 3 --sensor-rays --resolution 0.2 \
  --json log/gpu_cleanup_20261203/mapping_paired.json
```

GPU验证需设备对进程可见；CTests为独立CuPy测试配置了本地CUDA运行库路径，不能依赖其他测试碰巧提前加载NVRTC。详细数值及验证边界以本轮`实施与验证.txt`和最终JSON为准，不将合成初始构图收益外推为四层任务用时收益。

本机RTX 5070最终配对回放，0.2m、预热后3轮中位数，包含传输和CPU区间压缩：

| 同输入任务 | 本轮优化前 | 本轮优化后 |
|---|---:|---:|
| 32768条实测端点射线的净空遍历，CPU对CUDA | 66.94 ms | 1.54 ms |
| 18432条输入射线的初始整图更新，auto | 148.54 ms | 130.76 ms |
| 73728条输入射线的初始整图更新，auto | 206.26 ms | 155.10 ms |

射线单算子的90组结果及整图27帧结果一致；小批次局部更新未获得一致显著收益，继续自动使用CPU。整图比较包含融合、构图和前沿，不含机器人运动或完整楼栋任务。

量化记录器的参数快照也做了清理：每个待读取节点只创建List/Get两个RPC客户端，完成后销毁；请求超时、响应不完整时清理并重试，避免闲置客户端长期占用ROS等待集合。记录器启动参数`parameter_snapshot_timeout`默认3秒、`parameter_snapshot_retry_period`默认1秒；`diagnostics.parameter_snapshots`记录完成数、超时和存活客户端数。七个节点实际读取完成后客户端数归零，比较条件验证通过。短仿真采样中记录器CPU从约54%降到45%（100%为一核）；两次物理仿真并非相同消息回放，不能将此当作严格整机性能对照。

剩余热点主要是CPU逐点证据融合、区间目录/前沿维护，以及高频ROS状态处理。进一步优化应先减少重复索引和数据分配，再考虑连续数组的原生批处理；有顺序和身份依赖的证据融合不直接改成无序GPU归约。小规模安全查询、任务调度和RPC管理继续在CPU，避免GPU传输反而增加延迟。

2026-11-30：在线 `IntervalLayerMap` 接入可选 CUDA 派生计算。`BatchCompute` 提供统一计算契约；不是切换回旧版固定高度切片建图。CPU 继续拥有实测证据、区间身份和任务状态，PCT A* 仍是唯一全局搜索入口，完整路径优先和失败时最大推进规则不变。

## 已实现的计算链

- 点云按 XY 列稳定分组可批量在 CUDA 上执行；同列回波仍按原输入顺序融合，实测表面合并、拆分和确认规则不变。
- 变化节点和必要邻域打包后，CUDA 顺序计算梯度/起伏、净空代价、代价膨胀和足迹障碍状态。没有扫描全部历史楼层；范围为种子块及两圈块邻域，超出核支持范围时使用原生 CPU。只回写派生字段，不回写实测 G、C、C_clear 或表面 ID。
- 大批量观测任务共享物理支撑查询，再批量归约停车范围中的缺支撑/不安全格数量。确认支撑、净空和硬冲突的原始判定仍在 CPU。
- 安装雷达变换、FOV、量程和实测占据区间射线相交可批量计算。FOV 数值边界退回原标量规则；GPU 接受的视角仍走公共观测验收。GPU 拒绝的射线记录实际阻挡列，墙体证据改变后可使候选缓存失效，不会永久丢失任务。
- A* 的精确区间记录增加 C++ 缓存，避免每次读取都跨 Python 边界。键使用绝对层/XY；楼层过滤上下文改变会清空，变化块和必要邻域局部失效。输入切片和实际物理节点所属块均登记依赖；地图原点扩展时转换相对索引，不改变节点身份。缓存最多 200000 条。

GPU 不推断缺失地面，不改变当前雷达 Z 的已知/未知判定，也不增加第二套路线安全规则。缓存命中不免除终点停车和执行侧安全检查。

## 参数与运行

`config/multi_layer_map.yaml`：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `pct_compute_backend` | `auto` | `cpu` / `cuda` / `auto` |
| `pct_gpu_min_cost_cells` | 4096 | 代价更新种子数量阈值 |
| `pct_gpu_min_query_items` | 32768 | 候选/目标对及射线批量阈值 |
| `pct_gpu_min_stop_items` | 524288 | 停车足迹格归约阈值，避免小整数归约的传输开销 |
| `pct_gpu_min_points` | 32768 | 点云分组阈值 |
| `pct_gpu_min_ray_points` | 8192 | 实际观测射线净空遍历阈值 |
| `pct_gpu_memory_mb` | 512 | 每张地图 CuPy 内存池上限 |

`auto` 在后台预热 CUDA；设备未就绪、小批量、内存预算或邻域条件不满足时继续用 CPU。自动模式发生设备计算错误，会记录具体错误并回退 CPU；强制 `cuda` 模式对 CUDA 初始化/执行错误直接报错，便于诊断。不支持的邻域形状仍明确使用 CPU。

512 MiB 只约束本后端内存池；CUDA 上下文、内核编译、其他库以及 Gazebo/RViz 的显存不包括在内。设备块缓存最多占池预算四分之一，内容指纹一致时复用。

项目本地 `.pct_runtime` 提供 CuPy、NumPy 和 CUDA 运行库。C++ 嵌入入口会发现本地运行库；独立 Python 检查使用：

```bash
./tools/pct_python tools/check_pct_gpu.py
source /opt/ros/jazzy/setup.bash
source install/setup.sh
PYTHONPATH=src/legbot_exploration/test:build/legbot_exploration:src/pct_planner/planner/scripts:$PYTHONPATH \
  ./tools/pct_python -m unittest test_batch_compute -v
ctest --test-dir build/legbot_exploration -R '^exploration_pct_cuda_embedding$' --output-on-failure
```

GPU 必须对运行进程可见。沙箱中的设备隔离不能通过设置后端参数解决；宿主机测试与普通受限环境测试分开记录。

## 版本、锁与计时

计算使用现有地图提交事务内的一致 CPU 数据。全部核执行和下载完成后才回写；没有从锁外引用可变地图数组。本次没有将地图提交改成锁外异步流水线，GPU 计算及必要传输仍处于原提交事务中。后台预热不修改地图。

建图元数据增加 `compute`：请求模式、CUDA 就绪状态、失败原因、CPU/CUDA 批次数、代价批次上传/下载量和设备块缓存命中，以及各任务最新/累计耗时。代价更新分别记录 CPU 打包、上传/设备组装、核执行、下载和 CPU 提交；使用 CUDA event 计时核，冷启动单独记录。不能把亚毫秒核耗时当作整轮地图耗时。

## 可复现回放

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.sh
PYTHONPATH=build/legbot_exploration:src/pct_planner/planner/scripts:$PYTHONPATH \
  ./tools/pct_python tools/benchmark_pct_compute.py --size 96 --repeats 5 --navigation \
  --json log/gpu_acceleration_20261130/replay_final.json
```

同一输入分别运行 CPU、强制 CUDA 和 auto。96×96 XY 初始地面/天花板共18432点，随后72列局部更新；设置当前雷达查询高度，保持生产共享前沿视图。显式强制 CUDA 用于检查小批量开销，生产推荐 auto。`--navigation` 还比较相同完整绕障路径的原生缓存和已有 Python 记录缓存，逐点验算路径一致。

当前验证记录位于 `log/gpu_acceleration_20261130/`。CUDA 与 CPU 对照包括全部节点字段、墙体/新踏面、开放净空、非默认邻域、稳定分组、FOV、停车失败元数据、射线边界及依赖；原生缓存检查复用、墙体失效、地图范围扩展和楼层过滤切换。旧 `verify_pct_gpu.py` 专门验证旧固定切片算法与独立 NumPy 极值规则，不能拿旧固定切片结果直接比较当前区间地图。

合成回放不包含机器人行走、完整四层耗时及 Gazebo GPU 争用。前沿维护仍占整轮更新的大头，不能承诺整机获得与代价核相同倍数的加速。

## 首次接入版本的本机回放结果（优化前）

RTX 5070，5次同输入回放，中位数；本表是合成地图指标，不是四层实跑结果。

| 项目 | CPU | auto |
|---|---:|---:|
| 初始地图代价更新阶段（含 Python 调度） | 144.1 ms | 71.4 ms |
| 初始地图整轮（融合＋构图＋前沿） | 1199.4 ms | 1166.1 ms |
| 72列局部更新整轮 | 23.4 ms | 23.2 ms |

71点完整绕障路径逐点一致，热查询总耗时从已有 Python 记录缓存的 3.93 ms 降到原生记录缓存的 3.08 ms。首次完整查询另需建立缓存，不能按热查询计。

强制 CUDA 的72列小更新整轮约33.3 ms，慢于 CPU 的23.4 ms，故 auto 保留 CPU。简单整数停车归约在32768项时 CPU 约0.04 ms、CUDA 约0.47 ms，独立提高归约阈值至524288；FOV 的32768个候选/目标对则为约2.08 ms与0.48 ms。不同算子不共用一个盲目偏小的 GPU 阈值。

本机磁盘已有编译缓存时，进程首次 CUDA 预热约0.30秒；不代表清空缓存后的冷编译耗时。后台同时预热代表性 CuPy 基元，完成后才公布 CUDA 就绪。

## 区间查询与维护开销优化

在 `log/gpu_diagnosis_20261130/` 的分解测试中，主要耗时来自 CPU 区间目录、前沿摘要和安全状态维护，GPU 核本身不是主要瓶颈。因此新增以下公共计算链，而不是改变建图或路径搜索算法：

- `IntervalQueries` 接收变化列的有序物理区间和墙柱跨度，保留对应稀疏数组的所有权；查询阶段只读已提交数组，不复制一套可独立修改的地图。更新只登记变化列及其实际块，查询用有序定位。
- 一次批量读取同时供给区间目录和支撑目录；上行候选目录复用已验收的支撑目录，不再重复发现切片和复核同一覆盖关系。
- 当前高度的前沿摘要批量计算，并将相同的通行代价及拒绝原因写入公共规划状态缓存。楼梯足迹、两步范围支撑检索、单步踏面越过立面、墙柱足迹冲突等规则与原标量实现逐项对照；最大推进和 A* 入口不变。
- 共享前沿启用时，不再先构造随后会被清空的逐切片前沿分发表。几何及查询地址变化仍登记规划依赖和版本。
- Python 安全缓存按8格子区域的保守依赖邻域失效，32格存储组织不变；原生 A* 记录缓存仍按其已有块依赖失效。连通性维护仅访问空间块实际存在的切片。
- 无本层存储块且无本层几何更新时，邻层变化不执行无产出的代价核；必要索引更新不跳过。
- CUDA 只下载16个派生字段和4个需要 CPU 消费的标志平面，使用 C++ 批量回写及统计；实测 G/C/C_clear、身份和证据不从设备回写。标量回退仍保留。

`test_interval_queries.py` 比较批量与标量的地图字段、区间/支撑目录、前沿、簇成员及精确安全代价/拒绝原因，覆盖叠层、孔洞、端点、墙体、踏面、开放净空、重建和地图范围扩展。运行时仍使用同一地图提交锁；本轮未引入锁外异步地图提交。

优化前后配对测试脚本为 `tools/benchmark_pct_optimization.py`。它在同一进程中以独立包加载保存的优化前版本，预热后交替运行；96格地图比较9次 auto，另比较 CPU 和192格地图，并逐帧核对可观察结果。只报告地图回放结果，不代替四层探索或 Gazebo 争用测试。记录位于 `log/gpu_optimization_20261130/`。

本轮最终配对结果（auto，中位数）：

| 地图回放任务 | 优化前 | 优化后 | 耗时减少 |
|---|---:|---:|---:|
| 96×96初始构图，9轮 | 1083.8 ms | 699.4 ms | 35.5% |
| 该地图72列局部更新，9轮 | 22.3 ms | 15.4 ms | 30.8% |
| 192×192初始构图，3轮 | 4639.0 ms | 3314.2 ms | 28.6% |
| 192×192查询高度跨端点，3轮 | 587.9 ms | 431.2 ms | 26.7% |

45组逐帧结果一致；18项专项等价测试通过。扩大回归时发现6个既有失败测试组，均已在保存的优化前版本复现，详情见该目录的 `verification.json`，本轮不能表述为整个仓库全部测试通过。未重启仿真或重跑四层整机测试。优化前完整Python包归档为 `reference_package.tar.gz`，解压后可用上述脚本独立复现。

## 第二轮：减少提交期间的分配与重复整理

本轮以第一轮已安装版本作为新的独立对照，记录位于 `log/gpu_optimization_round2_20261130/`。剖析表明，初始96格回放约有145～160毫秒用于垃圾回收，且来源检查、区间目录和支撑端点包装仍存在重复分配。未改变垃圾回收设置，而是减少这些对象的产生：

- 提交直接读取 `PassageNode` 的物理字段，移除临时地面/顶面命名空间和查询切片副本；节点使用 slots，未变化节点先匹配再复用，避免先构造后丢弃。
- 单区间目录直接构造规范记录；记录完全一致时复用已有目录。墙柱端点事件仍独立更新。原生目录仅在通行跨度或阻挡跨度实际变化时同步元数据，代价继续读取共享数组。
- 支撑来源直接查阅实时表面记录，不构造中间观测元组；同列首次归并不创建无用的空历史归并迭代器。同列回波融合与Welford顺序不变。
- 已见安全地面的高度历史使用不可变值，重复高度不再复查返工条件；尚未确认安全的新地面仍执行完整检查，保留“只有新增有效支撑才重开失败任务”的规则。
- 连通性块掩码新增原生批量读取，普通足迹与切片交界分别沿用原来的分支，保留楼层过滤；仅对原生索引拥有的同一块数组启用，其他输入使用标量回退。

相对第一轮的同输入配对结果（auto，中位数；96格9轮，192格3轮）：

| 任务 | 第一轮版本 | 第二轮版本 | 进一步减少 |
|---|---:|---:|---:|
| 96×96初始构图 | 677.6 ms | 564.4 ms | 16.7% |
| 72列局部更新 | 15.4 ms | 13.3 ms | 14.1% |
| 96×96查询高度跨端点 | 79.5 ms | 62.9 ms | 20.9% |
| 192×192初始构图 | 3081.2 ms | 2889.1 ms | 6.2% |
| 192×192局部更新 | 30.6 ms | 29.0 ms | 5.1% |
| 192×192查询高度跨端点 | 416.0 ms | 341.7 ms | 17.9% |

45帧物理结果再次一致；原生掩码另与标量实现逐块比较，包括不限制楼层及两个指定高度带。大地图初始构图的收益较小，不能将小地图收益直接外推。仍为合成回放结果，不代表完整四层行走或Gazebo争用下的收益。

最终代码的20项等价与生命周期测试、32项核心CTest及6项ROS执行回归通过。扩大回归仍有上一轮已记录的6个既有失败组；不将仓库整体表述为全绿。压力验证发现并修复了CUDA后台预热与进程退出卸载驱动之间的竞争：Python正常退出等待预热线程，C++嵌入后端析构前显式关闭自身线程池并等待已有预热，不在关闭时新启用CUDA。修复后16次并发调试器运行及40次CPU/CUDA嵌入重复测试通过。详见本轮 `verification.json`。
