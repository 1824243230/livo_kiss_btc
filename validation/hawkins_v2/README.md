# Hawkins Long Corridor 回环与固定地图重定位

本页第一部分保留原始实验。方向性前端、离线优化和同图定位对照见[本次单场景报告](observability_report.md)与[复跑说明](#退化环境比较实验)。

**回环和冷启动已经能运行。回环查询命中 107/137，误边为 0。四段冷启动全部发布有效位姿，并连续跟踪超过 5 秒。按原项目的绝对精度和持续跟踪联合判据，四段均未通过。**

![回环命中、轨迹误差、定位误差与跟踪状态](overview.png)

## 如何复跑

以下命令在工作区根目录运行。此目录已经保留转换好的 VLP-16、IMU 和校正后的 10 Hz 相机数据。原始 Velodyne 包不能直接传给建图节点。新入口使用 [hawkins_corridor.launch](../../src/yh_livo/launch/hawkins_corridor.launch)，建图默认开启回环，给出地图路径后只进行固定地图定位。

每个终端先运行以下环境设置。

```bash
cd /home/hyh/salivov1
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
out="$PWD/validation/hawkins_v2"
```

完整建图时使用新的输出目录。

```bash
roslaunch yh_livo hawkins_corridor.launch prepared_dir:="$out" \
  direct_bag_path:="$out/input/livo.bag" output_dir:="$(mktemp -d "$out/map_XXXXXXXX")"
```

回程定位使用单独生成的[去程先验地图](outbound/mapping/optimized_map.pcd)和同名的 `.yaml` 元数据。先启动节点，等节点加载完成，再在另一个终端以 1 倍速播放回程片段。查询结果发布在 `/localization/status`、`/localization/progress` 和 `/localization/pose`。运动查询默认开启。

```bash
roslaunch yh_livo hawkins_corridor.launch prepared_dir:="$out" \
  map_path:="$out/outbound/mapping/optimized_map.pcd" use_sim_time:=true
```

```bash
rosbag play --clock -r 1 "$out/input/motion_205.bag"
```

其余运动片段是 `motion_155.bag` 和 `motion_239.bag`。静止启动使用 `motion_query:=false`，播放 `static_0.bag`。每次独立测试都重启节点。批量复现入口为 `bash validation/hawkins_v2/reproduce.sh`，会在 validation 下新建目录并从原始包开始处理，需约 12 GB 临时空间。此次实测分步运行了相同阶段。异步搜索和独立验证到达的具体帧可能随机器负载变化。

## 回环结果

采用与[修改前](../hawkins_corridor/README.md)相同的原包和真值标准。全程前端有 2,756 帧、308 个子图，后端跳帧为 0。开关回环两组的输入计数、时间戳摘要和原始轨迹哈希一致。新启动入口另跑了一次完整建图，优化轨迹与分步运行结果逐字节一致。

| 指标 | 修改前 | 本次 |
|---|---:|---:|
| 回程命中 / 有机会的查询 | 0 / 137 | 107 / 137 |
| 查询召回率 | 0% | 78.10% |
| 正确边 / 误边 | 0 / 0 | 107 / 0 |
| 边精确率 | 无预测 | 100% |
| 关闭回环的平移 ATE RMSE | 1.788 m | 1.788 m |
| 开启回环的平移 ATE RMSE | 1.788 m | 1.871 m |

同一查询命中任一合格历史目标即计一次。候选真值要求时间间隔至少 30 秒、锚点相距不超过 8 米，体素降采样后以 0.4 米最近邻距离检查双向重叠率，两侧均须达到 35%。最终边的相对位姿误差须不超过 0.5 米、5°。ATE 按固定尺度 SE(3) 对齐。检测通过了回环评分，但仍有 30 个漏检，优化后 ATE 增加约 0.083 米。

[回环后端](../../src/yh_livo/src/loop/loop_closure.cpp)保留 BTC 检索。在本场景另外检索时间互斥且原始里程计位置相距 1 米以内的历史子图。里程计只给配准初值，边来自独立点云配准，并检查完整性、重叠、几何可观测性、创新量和连续子图一致性。[候选来源](full/mapping/selections.csv)显示本次有效约束全部来自近邻检索。此结果依赖较小的里程计漂移，不能说明 BTC 单独检出了这些回环，无法据此推断大漂移下的召回率。

## 重定位结果

固定地图仅取参考起点后 131.110 秒以前的去程数据。每组启动全新节点和独立 ROS master，不给初始位姿。时间从首个已处理雷达帧算起，地图准备另耗时 0.067–0.136 秒。以下连续段只统计有实际位姿消息且状态为有效 TRACKING 的时间，间隔上限 0.5 秒。精度另行评分。

| 40 秒片段 | 全图搜索次数 | 首次有效 | 最长连续跟踪 | 位姿数 | 全局位置 RMSE | 局部位置 RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 静止 189.81 s | 1 | 3.41 s | 35.81 s | 360 | 0.699 m | 0.250 m |
| 运动 155 s | 1 | 3.01 s | 36.17 s | 364 | 1.064 m | 0.249 m |
| 运动 205 s | 1 | 2.95 s | 36.88 s | 370 | 0.778 m | 0.237 m |
| 运动 239 s | 5 | 18.15 s | 18.52 s | 186 | 2.245 m | 0.195 m |

239 秒片段在重复直廊内先拒绝了多个歧义候选。第 36.71 秒进入 DEGRADED，此后没有再发布有效位姿。其余三段结束时仍在跟踪。另一次从 134 秒回放的静止模式试验等待同一个静止窗口，启动后 59.09 秒首次发布有效位姿，最长连续跟踪 81.84 秒，末段降级。这一组未在 30 秒内启动，不计入四段独立冷启动结果。

**全局评分**沿用项目的 0.5 米、5° 和 30 秒内开始连续跟踪 5 秒的判据。任何有效位姿越界即整段失败。全局变换只从去程优化轨迹与真值拟合一次，不用回程重新对齐。按原评分假设，参考刚体坐标系与 IMU 一致。去程地图本身的平移 ATE RMSE 为 1.669 米，P95 为 3.779 米。四段均有越界输出，不能把收到位姿等同于达到全局精度要求。

**局部评分**仅用于区分地图形变与定位偏差。对回程时刻 q，按真值位置找到最近的去程锚点 a，与估计输出无关。比较 `inv(G_a) G_q` 和 `inv(M_a) P_q`，其中 G 表示参考姿态，M 表示去程地图轨迹，P 表示发布的定位姿态。四段首次位姿局部平移误差依次为 0.154、0.097、0.273、0.328 米，1,280 个有效位姿中 1,262 个满足局部 0.5 米和 5° 门限。按整段不允许一次越界的规则，仅 239 秒组通过局部评分。真值只参与切分和评分，未传给匹配器。

## 实现和复核

- [全图搜索](../../src/yh_livo/src/localization/gravity_search.cpp)使用 IMU 重力对齐和竖直平面法向投票，生成对应墙柱。KISS-Matcher 的 `solve` 鲁棒估计水平旋转和平移，列底高度差的中位数估计高程，随后由 small_gicp 在原始三维点云上精配准。全图候选要求至少 99% 的查询点能在 0.25 米内找到对应点。保留可观测性、重力、歧义、超时及两帧独立复核。此分支适用于有明显竖直面的单层走廊。
- [状态机](../../src/yh_livo/src/localization/localization_manager.cpp)使用滚动局部点云、速度预测和相邻帧回退。Hawkins 的运动查询使用 30 米局部地图及 20 米全局查询。静止窗口确认后允许平台在后台搜索期间运动。[传感器同步](../../src/yh_livo/src/mapper/LIVMapper.cpp)为相机切帧保留雷达尾部，处理相机真实超时。
- [场景参数](../../src/yh_livo/config/hawkins_localization.yaml)将全局尝试上限调至 8 次，间隔 2 秒，并为单次去程的稀疏先验使用 0.25 米扫描降采样、0.8 米体素和 12 点局部平面邻域。组合试验中这套配置延长了末段有效跟踪时间，仍有少量局部越界。该配置在同一数据集上开发和验证，未做跨场景泛化测试。
- [完整 CTest](ctest.log) 18/18 通过，[追加回归](ctest_retry.log) 6/6 通过，[评分测试](test_scores.log) 8/8 通过。保留了已校正的完整包和切片，清理了可再生成的临时解码包。原始数据未改动。

[结果 JSON](results.json) · [逐查询回环标签](full/loop_score/queries.json) · [节点与 ROS 证据](localization) · [独立复核输出](verification.txt) · [图表](overview.png)

加载上述环境后，可以从保存的消息、传感器时间戳、图边和轨迹复核。

```bash
/usr/bin/python3 "$out/verify.py"
/usr/bin/python3 "$out/test_score_runs.py"
```

## 退化环境比较实验

从工作区根目录使用上方 ROS 环境。输入依据 [20 项基线摘要](../../openspec/changes/archive/2026-12-13-improve-observability-and-offline-mapping/hawkins-inputs.sha256) 核验。每次使用一个不存在的新目录。下列命令只读取去程包、元信息、相机和雷达配置及掩码，按整数纳秒检查雷达每点边界、消息时间、三流计数。去程边界来自已生成的历史切片。无需重新执行读取参考轨迹的切片脚本。

```bash
/usr/bin/python3 validation/hawkins_v2/run_comparison.py freeze --mapping-only --out "validation/outbound_check_$(date +%s%N)"
```

先执行 `./build.sh` 并重新加载前述 ROS 环境。下列命令使用已有切片，在本机启动相互隔离的 ROS master。每轮都使用新目录。任一主批次返回 2 时应先检查该目录的错误记录，避免用残缺运行做对照。返回 1 表示完成评分但未达成目标，仍要复算。返回 0 表示本阶段目标达成。audit 的退出码只代表证据完整和判定一致。

```bash
export ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_HOME="$PWD/.ros"
export PYTHONPATH="$PWD/scripts:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
RUN="$out/run_comparison.py"
P0="$PWD/validation/hawkins_p0_$(date +%s%N)"
P1="$PWD/validation/hawkins_p1_$(date +%s%N)"
/usr/bin/python3 "$RUN" p0 --out "$P0"
/usr/bin/python3 "$RUN" audit --run "$P0"
/usr/bin/python3 "$RUN" p1 --base "$P0" --out "$P1"
/usr/bin/python3 "$RUN" audit --run "$P1"
```

### 组合与回退

| 实验 | 生效项 | 数据边界 |
|---|---|---|
| A | 原前端，记录观测 | 同一去程直读精度与 1× 外部延时测试 |
| Bθ | A 开启 `saif/observability_en` | 同时启用方向性更新和按质量入图 |
| B | Bθ 开启 `sa_vio/local_quality_en` | 视觉局部筛选、偏置与信息诊断 |
| C | `offline_mapping` 读清单所绑定的观测、初值及去程数据 | 完整写出后才允许冻结。实际清单在 `$P0/C/manifest.json` |
| D_base、D_search、D | 同一 C 图、元数据和 `localization/map_index_path`。依次启用 `localization/multi_hypothesis_en`、`localization/full_scan_quality_en` | 每组四个无初值冷启动，KISS-Matcher 粗匹配、small_gicp 精配准 |
| L | 原前端，关闭回环、BTC、近邻、原组合、扩展组合 | 全程离线副本，任何结果均不得回填到 A–D |

前端记录由 `evaluation/record_observations` 控制。扩展回环由 `loop_closure/multi_source_en` 控制，`btc_enabled` 和 `proximity_radius_m` 用于各来源消融。新增行为默认关闭。回退时使用原配置与保留的原始先验，不设置可选索引路径。固定地图运行不得启用制图或回环。前端记录、离线求解、资产生成和评分均可在各组 `*.command.json`、参数清单和日志中追溯。

### 复核现有记录

```bash
P0="$PWD/validation/hawkins_p0_20261212_1446"
P1="$PWD/validation/hawkins_p1_20261212_repeat"
P1_REVIEW="$PWD/validation/hawkins_p1_20261212_postreview"
/usr/bin/python3 "$out/run_comparison.py" audit --run "$P0"
/usr/bin/python3 "$out/run_comparison.py" audit --run "$P1"
/usr/bin/python3 "$out/run_comparison.py" audit --run "$P1_REVIEW"
/usr/bin/python3 "$out/test_score_runs.py" -v
/usr/bin/python3 "$out/test_online_probe.py" -v
(cd build/yh_livo && ctest --output-on-failure)
```

各批证据分别保留 `protocol.json`、`frozen.json`、`results.json` 和 `seal.json`。索引只使用 C 与去程派生资产。复核时需保留原绝对路径和分离的批次目录。封存目录外编写补充报告，避免改变摘要。首批 P1 的静止段存在 IMU 收包差异，不能当作有效对照，单独保留供排错。P1 为第一次通过证据复算的整批实验。P1_REVIEW 对应修复审查发现的版本，单独报告，不合并分母。

复核完成后，可以在工作区根目录重新生成数值附表，并运行针对留存批次的跨模块检查。

```bash
/usr/bin/python3 "$out/summarize_comparison.py" "$P0" "$P1"
# 需要当前二进制与 P1 封存版本一致，并保留额外隔离复跑和文件访问记录
/usr/bin/python3 validation/observability_evidence/verify_boundaries.py "$P0" "$P1_REVIEW"
/usr/bin/python3 validation/observability_evidence/review_handoffs.py "$P0" "$P1" "$P1_REVIEW"
```

## 退化建图与无初值重定位

[2026-12-12 实测结论](degenerate_report.md)及[逐图、逐起点明细](degenerate_tables.md)。正式方案 C5 × L6 的平移 RMSE 为 1.482 m，重定位 0/4，四段无输入溢出。全局性能未达标，保留原默认配置。

本轮使用 `hawkins-degenerate-v1`，仅评估 Hawkins Long Corridor。执行前加载 ROS、工作区与项目私有库，并设置 `OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1`。从项目根目录执行[本轮验证命令](../../openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization/tasks.md#5-最终配对实测)。五个子命令共用一个全新的绝对路径。禁止把输出置于输入、历史批次或数据集目录中。失败后保留目录。

`plan` 在创建目录前校验 29 条基线摘要、两个旧批次逐文件封存记录、六个去程输入和切片边界。它冻结工作机、程序与库摘要、八组求解、两张地图共 36 次定位、固定阈值和线程数。所有阶段仅接受与登记完全相同的计划。默认配置保留原行为。建图只读取去程，定位只接收固定资产及当前消息，参考轨迹仅进入独立评分进程。
可随时用 `check --run "$run"` 检查计划、运行环境和历史输入是否漂移。退出码 2 表示协议或证据无效。

### 两阶段采集与盲评

在工作区根目录使用下列命令。要求系统已有 ROS Noetic、`bwrap`、`/usr/bin/time` 和本项目编译依赖。先按任务表通过构建、基线与全量测试。每条命令单独检查退出码，保留完整日志。采集时不要同时启动其他回放。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_HOME="$PWD/.ros"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/scripts:$PYTHONPATH"
v=validation/hawkins_v2
r=openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization
run="$PWD/validation/hawkins_degenerate_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 -B "$v/run_degenerate.py" plan --lock "$r/baseline.sha256" --out "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" mapping --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" localization --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" score --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" audit --run "$run"
```

| 阶段 | 输入、输出与判定 |
|---|---|
| `mapping` | 外部 1× 复查 B 里程计，再以封存的同一个 B 为初值。C0 原命令求解后独立检查留出回波。C1、C4、C5 重关联两轮。C1f、C2、C3v、C3n 固定初值和关联对照。输出各组 `mapping/offline_summary.yaml`、留出点、时间、峰值内存及命令退出码。 |
| `localization` | 每图从冻结去程独立重建索引和射线，旧 C 索引要求字节相同。每次启动全新的 ROS master，读取参数服务器实际值，与启动命令展开值核对。输出目录为 `localization/<图>/<组>/localization/<起点>`。 |
| `score` | 先验图各自只做一次去程刚体对齐。全部真值计算写入 `scoring/results.json`。全局误差、局部锚点诊断、前端时钟和 239 s 固定尾窗分别统计。参考文件只在此阶段和复算阶段读取。 |
| `audit` | 核对封存文件清单、输入和输出摘要、实际参数、三路传感器、事件和 ROS 包，独立重算并逐字段比较。退出 0 仅表示复算一致。 |

L0 为原定位，L1 只开整圈，L2 只开原多假设，L3 同开两项，L4 在 L3 上增加异步复核，L5 进一步检查方向与独立远场，L6 再增加跨视角视觉。C 跑 L0–L6，C5 跑 L0、L6。每组固定 4 个起点，均为 40 s。C5 无有效地图时保留 8 条未运行记录。进程退出 1 表示有证据的性能或算法失败，可继续独立对照和复算。退出 2 表示证据或协议无效，先查对应日志后另起批次。

### 实现入口

* `offline_mapping --manifest FILE --output NEW_DIR --profile PROFILE` 接受仅含 variant 字段的 JSON。省略 profile 保留旧求解。每组输出均能用 `offline_mapping --verify DIR` 独立复载。旧 C0 另用 `offline_mapping --manifest FILE --holdout DIR --output NEW_CHECK_DIR`。
* `build_map_index MANIFEST MAPPING NEW_INDEX --evidence NEW_FILE` 生成 v1 索引与可选附属文件。加载时核对地图、元数据、轨迹、来源清单、标定、索引和文件本身。射线以 0.25 m 网格索引，近场按原始序号每 32 个采 1 个，远场保留有效回波。没有观测支撑的区间记未知。
* `localization/` 下新增的 `async_verify_en`、`direction_check_en`、`cross_view_en` 默认关闭。异步与方向需要多假设，跨视角需要方向检查。方向检查必须提供 `evidence_path`、`evidence_sha256` 和 `map_index_path`。`sensor_queues.csv` 保存累计峰值与输入丢弃，`verification.jsonl` 按代号保存搜索、复核、替换、取消、交接和实际提交。
