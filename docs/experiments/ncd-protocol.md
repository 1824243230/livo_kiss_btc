# SA-LIVO 回环检测与重定位验证方案

用 **Quad-Easy 的两圈真实重访验证回环检测**，再用 **Quad-Easy 建成的固定地图和独立采集的 Quad-Medium 验证无初值重定位**。两项实验分别判定。本文给出冻结的验收口径、可执行命令和本地 cam0 实测结果。

| 实验 | 输入与运行方式 | 要回答的问题 |
|---|---|---|
| A · 回环检测 | 完整运行 Quad-Easy，同一配置分别关闭、开启回环 | 第二圈回到第一圈走过的位置时，后端能否加入正确约束？有没有把不同位置误连？ |
| B · 固定地图重定位 | 固定 A 中开启回环时导出的地图，重启节点，用 Quad-Medium 冷启动 | 没有初始位姿时，系统能否找到地图中的正确位置和朝向，并持续输出有效位姿？ |

所有命令在仓库根目录执行。首次运行可先看[建图与定位快速入门](ncd.md)。下文的 `src/sa_livo/Log/` 路径指向原实验机上的记录，仅在恢复对应批次后可用。

## 1. 数据与运行环境

两段数据均来自 2021 Multi-Cam 的 Collection 1。Easy 以正常步速绕庭院两圈，约 198 秒。Medium 也走两圈，约 190 秒，步速更快且部分路段有相机转动。下载下表中的文件、同一 Collection 的 `cam_calibration/` 和 2021 设备目录的 `os_imu_lidar_transforms.yaml`。两份 bag 合计约 21 GB。[官方序列说明](https://ori-drs.github.io/newer-college-dataset/multi-cam/) · [官方 bag 与标定目录](https://huggingface.co/datasets/ori-drs/newer_college_dataset/tree/main/2021-ouster-os0-128-alphasense/collection%201%20-%20newer%20college) · [官方真值文件](https://huggingface.co/datasets/ori-drs/newer_college_dataset/tree/main/2021-ouster-os0-128-alphasense/collection%201%20-%20newer%20college/ground_truth)

| 序列 | ROS1 bag | 对应真值 |
|---|---|---|
| Quad-Easy | `2021-07-01-10-37-38-quad-easy.bag` | `ground_truth/gt-nc-quad-easy.csv` |
| Quad-Medium | `2021-07-01-11-31-35_0-quad-medium.bag` | `ground_truth/gt-nc-quad-medium.csv` |

工作区的 `dataset/` 下有两个与 bag 同名的子目录。各目录直接存放该序列的 bag 和 GT CSV。主实验使用物理 cam0 和 `ncd2021_c1`。两个目录中的 `cam3-results-imucam.txt` 属于另一物理相机。Base 到 Alphasense IMU 的变换取自固定版本的官方设备模型，提供 `halo.urdf.xacro` 及同目录 `alphasense.urdf.xacro`。[官方模型版本](https://github.com/ori-drs/halo_description/tree/650f40096896423b49585804069309dfff370db8/urdf)

**复现整次实验。** 使用 ROS Noetic、已构建的 `fastlivo_mapping` 与 ROS 系统 Python 3（NumPy、SciPy、OpenCV 和 PyYAML）。另一个终端先运行 `roscore`，再在工作区按顺序执行下列命令。每次新实验取新的 `RUN`，目录由 `prepare` 创建。默认以真值轨迹中段返回起点的位置划分 Easy 两圈，亦可在准备阶段用 `--split` 指定独立确定的绝对时间。

```bash
cd /home/hyh/Sa-livo_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
RUN="$PWD/src/sa_livo/Log/ncd_acceptance/cam0-02"
RIG="$PWD/.deps/src/halo_description/urdf/halo.urdf.xacro"
/usr/bin/python3 scripts/evaluate_ncd.py prepare --run "$RUN" --camera cam0 --dataset "$PWD/dataset" --rig "$RIG"
/usr/bin/python3 scripts/evaluate_ncd.py mapping --run "$RUN" --mode both
/usr/bin/python3 scripts/evaluate_ncd.py localize --run "$RUN" --start all
/usr/bin/python3 scripts/evaluate_ncd.py score --run "$RUN"
```

`mapping` 输出 `off/` 和 `on/`；`localize` 对完整回放和每个冻结起点分别启动节点，在 `medium/<起点>/attempt-*/` 保存独立试次。要重跑某一起点，传 `--start full` 或清单中对应的 `static_...`。离线 `score` 直接读取已封存证据。返回码 0 表示两项通过，1 表示至少一项未通过，2 表示缺少证据或运行错误，原因见报告或标准错误。评分代码、数值库或门槛变更后，用 `score --run "$RUN" --revision <新版本名>` 将新结果保存在 `rescored/<新版本名>/`。

核对两个 bag 都包含 OS0-128 点云 `/os_cloud_node/points`（10 Hz）、Alphasense IMU `/alphasense_driver_ros/imu`（200 Hz）和压缩图像 `/alphasense_driver_ros/cam0/compressed`（30 Hz）。抽查消息头时间递增、三流有共同覆盖，记录各自首尾时间。用 Collection 1 标定核对相机内参和雷达至 IMU 的外参。所有运行固定同一版本的配置，留存输入与配置的 SHA-256。[项目传感器配置](../../src/sa_livo/config/ncd.yaml) · [相机配置](../../src/sa_livo/config/camera_ncd.yaml) · [官方标定说明](https://ori-drs.github.io/newer-college-dataset/multi-cam/calibration-multi/)

## 2. 真值和坐标系

- **时间。** 官方 CSV 含秒、纳秒、平移及四元数 `qx,qy,qz,qw`。按传感器消息头时间关联真值。建议在相邻真值之间对平移做线性插值、对旋转做 SLERP。超出真值范围或相邻真值间隔超过 0.2 秒的样本标记为缺失，报告剔除数量与可评覆盖率。[官方真值定义](https://ori-drs.github.io/newer-college-dataset/ground-truth/)
- **传感器原点。** 官方位姿是设备底座 `Base` 在测量世界系中的位姿，本项目状态对应 Alphasense IMU。约定 `T_A_B` 将 B 系坐标变到 A 系。用标定链计算 `T_world_imu = T_world_base × T_base_imu`，并以已知传感器轴向和安装偏移核对变换方向。[官方坐标系和设备模型](https://ori-drs.github.io/newer-college-dataset/multi-cam/platform-multi/)
- **固定地图。** 只用 Easy 的 `optimized_trajectory.tum` 与同一时刻的 Easy IMU 真值，求地图到测量世界系的刚体变换 `T_world_map`（SE(3)，尺度固定为 1）。保存矩阵及拟合残差。Medium 所有定位输出统一用 `T_world_map × T_map_imu` 评分。用 Medium 自身重新拟合会掩盖定位到错误地点的整体偏差。

## 3. 实验 A · 在 Quad-Easy 上验证自然回环

上面的 `mapping` 命令分别用 `ncd.launch` 的 `loop_enabled:=false/true` 与 `direct_bag_path` 读取同一份完整 Easy bag。两次生效参数保存在清单，运行命令、退出状态与地图身份在各组的 `run.json` 中。[NCD 启动入口](../../src/sa_livo/launch/ncd.launch) · [回环参数](../../src/sa_livo/config/btc_loop.yaml)

1. **核对完整性。** 两次 `raw_trajectory.tum` 均应覆盖两圈。查看开启回环一组的 `backend_summary.json`，核对 `finished`、子图数和跳帧数，同时检查 `submaps.csv` 和 `submaps/<id>.pcd`。前端未走完、后端未导出或严重缺帧时，先记录缺失区间。
2. **先标真实重访。** 用 Easy 真值划分两圈，冻结分界时间。对第二圈每个查询子图，在第一圈中找时间相隔至少 30 秒、锚点真值距离不超过 8 m 的子图。把两片点云按各自锚点的 IMU 真值变到同一系，体素下采样至 0.2 m。分别计算两方向最近邻距离不超过 0.4 m 的点所占比例，两个比例均达到 35% 才标为真重访。保留全部合格历史目标。阈值是本方案的标注约定，先冻结标签再读取检测结果。
3. **逐边核验。** 以 `graph_edges.csv` 中 `loop=1` 的唯一边为最终输出，以 `loops.csv` 的候选、拒绝原因和接受记录定位漏检环节。对边 `(a,b)`，将测量与真值 `inverse(T_world_imu_a) × T_world_imu_b` 比较。建议以真点云重叠、平移残差 ≤ 0.5 m、旋转残差 ≤ 5° 同时成立判为正确。对所有最终边核对地点和相对位姿，第一圈内部等额外真实重访也应按相同几何方法核验。
4. **报告与判定。** Q 为第二圈全部查询，P/N/U 分别为有机会、无机会和机会未知，P 中 H/M/V 分别为命中、漏检和命中未决。记录 Q=P+N+U 与 P=H+M+V。V=0 时给出已知机会召回 H/P；完整清单另报保守下界 H/(P+U) 和标签覆盖率 (P+N)/Q。分母为零写 `null`。缺锚点导致总体不可恢复时，全体下界与覆盖率留空。通过要求至少一条正确跨圈边、召回率 ≥50%、误边数为零、图边和所有查询均可评；可证实误边单独否决。两组轨迹在共同时间范围评估 ATE RMSE 与首尾相对误差。

## 4. 实验 B · 在 Quad-Medium 上验证无初值重定位

固定 `on/optimized_map.pcd` 及同目录的 `optimized_map.pcd.yaml`。核对点云非空，元数据含实际重力、地图版本、`frame_id: map` 和 `calibration_id: ncd2021_c1`，记录两文件哈希。缺失地图或元数据时记录建图导出失败，定位实验待测。地图可用时，即使 A 的回环召回率未达标，B 仍可独立测量。[定位启动文件](../../src/sa_livo/launch/localization.launch) · [定位默认参数](../../src/sa_livo/config/localization.yaml)

1. **预选起点。** 先保留一次完整 Medium 回放，观察真实冷启动。另用 Medium 的原始 IMU、雷达和真值预选地图覆盖内的不同静止片段，每个片段取一个起点并留足后续跟踪时间。默认静止门槛含至少 1 秒、5 帧、IMU 波动和相对锚帧的点云运动约束。记录每个起点相对 bag 起始的秒数、实际静止时长和剩余真值覆盖。起点在查看定位输出前固定，同一静止段重复回放只算一个样本。完整回放若与某个起点重合也只计一次。
2. **运行与取证。** 每个起点使用同一冻结地图，从新定位进程冷启动。工具先实读 `/use_sim_time=true`，启动暂停的 `rosbag play --clock`，等待节点和录制器连接后以 1 倍速释放播放。记录选段内推进的 `/clock`、定位状态、节点已处理进度、发布位姿以及雷达与 IMU 的消息头、到达时间。时钟未推进、倒退或跳出选段时保留环境错误。同一合格起点从新目录重跑，只计一次。播放结束后等待末次处理进度并封存证据。

3. **逐次评分。** 用 `/localization/progress.header.stamp` 标记节点已处理的传感器时间，用 `/localization/pose.header.stamp` 关联真值。以首个已处理雷达时间为零点，记录首次同时满足 `TRACKING`、`valid=true` 并发布正确位姿的耗时。建议要求 **30 秒内正确定位，随后连续 5 秒保持有效跟踪**。该窗口内每个连续 0.5 秒区间均应有可评分位姿，所有可评分位姿的位置误差 ≤ 0.5 m、姿态角误差 ≤ 5°。另列整个可评区间的有效位姿覆盖率、平移与旋转误差 P50/P95，以及任何错误进入有效跟踪的事件。[状态消息](../../src/sa_livo/msg/LocalizationStatus.msg) · [处理进度消息](../../src/sa_livo/msg/LocalizationProgress.msg)
4. **区分失败原因。** 对每个起点保存 `state_name`、`attempt_id`、`reason` 和首末传感器时间。持续 `WAIT_STATIONARY` 且尝试数为零，说明匹配未触发。进入 `RELOCALIZING` 后被拒，说明已尝试匹配。经过 `VERIFYING` 或 `RECOVERING` 但没有正确有效位姿，记录最后到达的阶段。系统宣布有效跟踪而位姿超限，记作错误定位。
5. **汇总判定。** 分别报告完整回放结果，以及预选合格起点的“成功数 / 总数”。合格起点即使一直等待静止也计入分母。首轮建议至少有 **3 个不同合格起点，成功率 ≥ 80%，且错误定位为 0**。仅有 1–2 个合格起点时，给出逐次结果和已验证的能力，整体成功率标记为样本不足。无合格静止窗口时，完整回放仍可说明默认初始化在这段数据上的表现，匹配器能力另记为证据不足。

## 5. 本地 cam0 实测

| 项目 | 结果 |
|---|---|
| Easy 回环 | 未通过。181 个子图、0 跳帧。第二圈 90 个查询均有真实重访，命中 2、漏检 88，机会未知及命中未决均为 0。精确率 2/2，召回率及保守下界均为 2/90（2.22%），覆盖率 100%。 |
| Easy 轨迹 | 两组共同可评 3,974 个时刻。关闭 / 开启回环的平移 ATE RMSE 分别为 0.0712 / 0.0802 m，首尾相对平移误差 0.1426 / 0.0935 m。 |
| Medium 冷启动 | 实际处理 190.89 s、1,910 条进度。直到结束仍在等待静止，匹配启动 0 次，位姿输出 0 条。 |
| Medium 总体 | 证据不足。1,556 个留足 35 s 后续观察且在 Easy 覆盖内的候选时间中，满足真值静止门槛的为 0，独立起点数为 0，成功率留空。另有 Easy 留出圈对齐 P95 为 0.152 m、1.33°，超过 0.10 m、1° 门槛。 |

原始输入、固定地图及完整 ROS 录制都保存在运行目录。首轮清单在评分代码定稿前生成，首轮评分版本单独封存；修订评分保留了同一份真实输入和原始回放。输入清单 `src/sa_livo/Log/ncd_acceptance/cam0-01/manifest.json` · 修订评分 `src/sa_livo/Log/ncd_acceptance/cam0-01/rescored/final/summary.json` · 候选静止段筛选计数 `src/sa_livo/Log/ncd_acceptance/cam0-01/selection.json`

## 6. 离线运动重定位与 Easy 图边消融

沿用第 1 节的 ROS Noetic 环境和原 cam0 验收目录。先构建两个可执行文件。新实验使用独立目录，在另一个终端启动专用 roscore；两个 collect 命令按顺序执行。匹配和评分都可离线运行。

```bash
cd /home/hyh/Sa-livo_ws
source /opt/ros/noetic/setup.bash
./build.sh fastlivo_mapping ncd_motion_match
source devel/setup.bash
BASE="$PWD/src/sa_livo/Log/ncd_acceptance/cam0-01"
STUDY="$PWD/src/sa_livo/Log/ncd_research/cam0-02"
/usr/bin/python3 scripts/research_ncd.py collect --sequence medium --run "$BASE" --output "$STUDY"
/usr/bin/python3 scripts/research_ncd.py collect --sequence easy --run "$BASE" --output "$STUDY"
/usr/bin/python3 scripts/research_ncd.py match --batch bound --run "$BASE" --output "$STUDY"
/usr/bin/python3 scripts/research_ncd.py score --batch bound --run "$BASE" --output "$STUDY"
```

本地已封存的 `cam0-01` 可直接用最后一条命令复算，将 `STUDY` 改为 `$PWD/src/sa_livo/Log/ncd_research/cam0-01`。每个命名批次保留自己的搜索证据。评分内容改变时添加 `--revision <名称>`。查询点云已经过 SA-LIVO 去畸变，在各自锚 IMU 系表达；重力取自查询前一秒旋转补偿后的 IMU 加速度均值，运动加速度会影响该估计。

| Medium 预定偏移 | 查询子图 | 全图搜索耗时 | 两个后续子图复核 |
|---|---:|---:|---|
| 20 s | 21 | 31.71 s | 搜索超时 |
| 65 s | 71 | 30.21 s | 搜索超时 |
| 110 s | 114 | 30.16 s | 搜索超时 |
| 155 s | 159 | 19.55 s | 160、161 均通过 |

四次均实际调用 KISS。几何复核通过 1/4。第 155 秒候选的两次 GICP 平移修正仅 2.85 cm、3.13 cm，按归档 Easy 变换计算的位置和姿态诊断误差却达 **25.00 m、89.74°**，提示可能匹配到了另一个几何相似的位置。Easy 对齐超过预定门槛，四个查询的可认证定位成功率留空。这组结果也说明仅凭相邻子图的几何一致性来判定全局位置会有风险。匹配原始证据 `src/sa_livo/Log/ncd_research/cam0-01/match-bound.json` · 离线实验摘要 `src/sa_livo/Log/ncd_research/cam0-01/research_summary.json`

| Easy 最终批量图的回环边 | 留出三维平移 P95 | 水平 P95 | 高度绝对误差 P95 | 姿态 P95 |
|---|---:|---:|---:|---:|
| 无 | 12.82 cm | 4.27 cm | 12.61 cm | 1.19° |
| 仅 69→155 | 17.53 cm | 14.51 cm | 14.17 cm | 1.32° |
| 仅 70→154 | 16.52 cm | 5.51 cm | 16.16 cm | 1.40° |
| 两条一起 | 15.20 cm | 10.70 cm | 13.97 cm | 1.33° |

本次固定里程计和求解器后，69→155 单独加入时对水平误差的影响最大，70→154 单独加入时高度误差最高；两条一起的结果介于两组单边实验之间。无回环时高度 P95 已有 12.61 cm，仍需独立标定或测量控制点区分前端高度估计、重力方向和 Base→IMU 外参的影响。静止条件的逐窗口数据 `src/sa_livo/Log/ncd_research/cam0-01/stationary_windows.json` · 分轴指标与图边身份 `src/sa_livo/Log/ncd_research/cam0-01/research_summary.json`

## 7. Easy 地图精度与 Medium 运动重定位对照

物理 cam0 的零时移与官方 +1.80080033 ms 时移回放各有 5,971 条压缩图像记录。对照记录了图像头时间与实际进入同步器的时间，最大误差分别为 119 ns 和 144 ns。三个传感器话题、原始 bag、标定原件和评分规则保存在批次协议中。协议 `src/sa_livo/Log/ncd_accuracy/cam0-01/protocol.json` · 封存输入索引 `src/sa_livo/Log/ncd_accuracy/cam0-01/scored/evidence.json`

| Easy 第二圈 | 实测 P95 | 判定 |
|---|---|---|
| 关闭回环，仅改相机时移 | 高度 12.617 → 12.552 cm，1,986 个共同留出时刻 | 改善 0.65 mm，仍有约 12.6 cm 高度误差 |
| 相同时移和分帧，视觉贡献置零 | 高度 12.552 → 12.664 cm | 5,968 个曝光事件的点与 IMU 身份相同。正常视觉更新在该回放中略微降低了高度误差 |
| 原生纯 LIO | 高度 12.791 cm，同一支持上的 LIVO 为 12.553 cm | 两种模式的分帧不同，作为端到端对照 |
| 原图，两条边整体降至 0.25 权重，在同一快照求解 | 三维 15.20 → 15.12 cm，姿态 1.330 → 1.334° | 姿态略差，组合收益判据未通过 |
| 官方时移与 0.25 边权，实际导图 | 三维 **15.06 cm，姿态 1.22°**。同一时移、原权重重放为 16.70 cm、1.25° | 两项均超过 10 cm、1°。回环精确率 2/2、召回率 2/90、误边 0 |

Easy 的 1 秒静止窗口逐个 IMU 起点检查，合格数为 0。首批 30 个样本也缺完整真值姿态覆盖。初始化引起的高度偏差仍缺独立证据。时移改变后，回环端点从 69→155、70→154 变为 75→160、77→161。边权贡献在各自冻结图上求解。两次时移地图回放之间发生过重建，映射库的二进制哈希不同，快照内干预使用同一求解器。共同时间、逐轴指标、边矩阵和地图身份 `src/sa_livo/Log/ncd_accuracy/cam0-01/scored/report.json`

| Medium 起点 | 历史地图，原顺序 30 s | 历史地图，轮转 30 s | 历史地图，轮转 90 s | 候选地图，轮转 30 s |
|---:|---|---|---|---|
| 20 s | 未完成 | 未完成 | 单一几何候选，诊断偏差 3.1 cm、1.09° | 未完成 |
| 65 s | 未完成 | 未完成 | 未完成，两个地点均通过三次复核 | 未完成 |
| 110 s | 未完成 | 未完成 | 未完成 | 未完成 |
| 155 s | 单一几何候选，诊断偏差约 25 m、90° | 未完成 | 单一几何候选，仍偏约 25 m、90° | 未完成 |

155 秒旧候选单独复核时，子图 160、161、162 均通过。Easy 第一、二圈附近锚点给出 **25.00 m、90.04°** 和 **24.98 m、89.98°** 的诊断偏差。不同地点的一致局部结构仍可通过 GICP。轮转方案还会在无候选且块内存在空间间隙时继续分块搜索，改变了总工作量。原预算下前三个起点新增的完整有效几何结论为 0/3。额外的 40 秒真实观测单列，各地图均未通过独立对齐，真实正例和四起点的认证成功率均不可评。正式静止批次 1,556 个窗口、0 个合格起点、成功率为 `null`。候选、分块、远距复核与局部锚点 `src/sa_livo/Log/ncd_accuracy/cam0-01/scored/report.json`

合成回归场景中，唯一位置误差约 0.17 mm、0.0012°，相隔 30 m 的两处位置被判为歧义。更换柱体布局、查询位姿以及地图和扫描的采样种子后，独立留出场景的唯一位置和重复位置均被拒绝，泛化目标未通过。两次冻结证据评分的报告完全相同。回归场景 `src/sa_livo/Log/ncd_accuracy/cam0-01/component-controls-knxu1gza/control.json` · 独立留出 `src/sa_livo/Log/ncd_accuracy/cam0-01/heldout-controls-74s6swep/control.json` · 独立复算 `src/sa_livo/Log/ncd_accuracy/cam0-01/independent-score/report.json`

### 从封存证据复算

在工作区根目录运行。目标目录应为新目录。该命令重算地图对齐、图边干预、静止和运动评分，无须再次回放两份 bag。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
NCD_CAPTURE="$PWD/src/sa_livo/Log/ncd_accuracy/cam0-01"
/usr/bin/python3 scripts/score_accuracy_ncd.py --output "$NCD_CAPTURE" \
  --evidence "$NCD_CAPTURE/scored/evidence.json" --dest "$NCD_CAPTURE/rescore-local"
cmp "$NCD_CAPTURE/scored/report.json" "$NCD_CAPTURE/rescore-local/report.json"
```

### 从 bag 重新运行

新实验目录保存各尝试的参数、输入、可执行文件和结果哈希。静止对照入口按 IMU 窗口选择起点，有合格观测时为 A、B、C 截取同一段输入。匹配器读取传感器数据。参考轨迹及真值替边只在评分侧使用。全段旧候选重验和四起点无提示搜索分别运行。

```bash
source /opt/ros/noetic/setup.bash
./build.sh fastlivo_mapping ncd_graph_study ncd_motion_match
source devel/setup.bash
NCD_BASE="$PWD/src/sa_livo/Log/ncd_acceptance/cam0-01"
NCD_HISTORY="$PWD/src/sa_livo/Log/ncd_research/cam0-01"
NCD_NEW="$PWD/src/sa_livo/Log/ncd_accuracy/cam0-02"
/usr/bin/python3 scripts/accuracy_ncd.py prepare --output "$NCD_NEW" \
  --run "$NCD_BASE" --study "$NCD_HISTORY" \
  --official "$PWD/src/sa_livo/Log/ncd_accuracy/cam0-01/camchain-imucam.yaml"
/usr/bin/python3 src/sa_livo/tests/run_ros_test.py --timeout 7200 -- \
  /usr/bin/python3 scripts/accuracy_ncd.py replay --output "$NCD_NEW" \
  base shift no_visual lio original_graph shift_graph weighted medium
/usr/bin/python3 src/sa_livo/tests/run_ros_test.py --timeout 7200 -- \
  /usr/bin/python3 scripts/accuracy_ncd.py stationary-controls --output "$NCD_NEW"
/usr/bin/python3 scripts/motion_ncd_study.py --output "$NCD_NEW" recheck original round_robin slow
/usr/bin/python3 scripts/motion_ncd_study.py --output "$NCD_NEW" --candidate round_robin
/usr/bin/python3 scripts/motion_ncd_study.py --output "$NCD_NEW" controls
/usr/bin/python3 scripts/score_accuracy_ncd.py --output "$NCD_NEW" --dest "$NCD_NEW/scored"
```

补采后可在评分命令增加 `--static-run <补充正式验收目录>`。评分器验证原地图和标定身份、独立 bag、同一套静止选段规则和回放时钟，并单列补采样本与成功率。[评分入口](../../scripts/score_accuracy_ncd.py)

## 8. NCD 候选检索、地图与长基线运动重定位

在工作区根目录运行以下命令可独立复算已封存的第二阶段实验。输出目录必须尚未存在。`report.json` 的 `loops` 按 90 个真实重访机会计分，`live_combined` 对照在线后端与冻结图，`motion` 为每种地图和预算保留各自的查询记录。每条记录分别给出搜索时长、最长观测等待和复核计算时长。地图上线前需同时满足独立留出圈的平移 P95 ≤ 0.10 m 和旋转 P95 ≤ 1°。

```bash
source devel/setup.bash
NCD_STUDY="$PWD/src/sa_livo/Log/ncd_accuracy/cam0-01"
NCD_STAGE="$PWD/src/sa_livo/Log/ncd_stage2/cam0-01"
/usr/bin/python3 scripts/score_ncd_stage2.py score --study "$NCD_STUDY" \
  --run "$NCD_STAGE" --seal "$NCD_STAGE/evidence.json" --output "$NCD_STAGE/rescore-local"
cmp "$NCD_STAGE/independent/report.json" "$NCD_STAGE/rescore-local/report.json"
```

### 从同一批传感器输入重跑

使用仓内 KISS 源码重新安装描述子索引接口，再编译 catkin 工作区。下例沿用本机第三方依赖的既有构建目录。Easy 两次原始回放分别补采真实协方差和与平面方向相关的量。第三次回放使用研究开关在线运行 BTC 与里程计近邻并联。三次都使用首轮冻结的 bag、topic 和 cam0 时移。

```bash
cmake --build .deps/build/kiss --target install -j2
./build.sh
source devel/setup.bash
NCD_STUDY="$PWD/src/sa_livo/Log/ncd_accuracy/cam0-01"
NCD_STAGE="$PWD/src/sa_livo/Log/ncd_stage2/cam0-02"
ros_replay() {
  /usr/bin/python3 src/sa_livo/tests/run_ros_test.py --timeout 1800 -- \
    /usr/bin/python3 scripts/ncd_stage2_capture.py --study "$NCD_STUDY" "$@"
}
ros_replay --case weighted --output "$NCD_STAGE/graph-repeat"
ros_replay --case shift --output "$NCD_STAGE/height-repeat"
ros_replay --case weighted --retrieval combined --output "$NCD_STAGE/live-combined"
/usr/bin/python3 scripts/ncd_btc_study.py capture --study "$NCD_STUDY" --capture "$NCD_STAGE/btc-sealed"
/usr/bin/python3 scripts/ncd_loop_study.py capture --study "$NCD_STUDY" \
  --repeat "$NCD_STAGE/graph-repeat" --capture "$NCD_STAGE/loops"
/usr/bin/python3 scripts/ncd_loop_study.py score --study "$NCD_STUDY" \
  --capture "$NCD_STAGE/loops" --output "$NCD_STAGE/loop-final"
/usr/bin/python3 scripts/ncd_height_study.py --study "$NCD_STUDY" \
  --replay "$NCD_STAGE/height-repeat" --output "$NCD_STAGE/height-verified"
for variant in weighted combined; do
  /usr/bin/python3 scripts/ncd_motion_stage2.py prepare --study "$NCD_STUDY" \
    --graphs "$NCD_STAGE/loops" --map "$variant" --output "$NCD_STAGE/motion-$variant"
done
for batch in timed full extend controls challenge; do
  /usr/bin/python3 scripts/run_ncd_motion_matrix.py "$batch" --study "$NCD_STUDY" --run "$NCD_STAGE"
done
/usr/bin/python3 scripts/score_ncd_stage2.py seal --study "$NCD_STUDY" \
  --run "$NCD_STAGE" --seal "$NCD_STAGE/evidence.json"
/usr/bin/python3 scripts/score_ncd_stage2.py score --study "$NCD_STUDY" \
  --run "$NCD_STAGE" --seal "$NCD_STAGE/evidence.json" --output "$NCD_STAGE/independent"
```

正式起点为 20、65、110、155 s。40 s 是旧回归样本，85 s 是在查看其排名前冻结的额外真实对照。30 s 组按同机、同核集合及双线程比较，240 s 组用于核验固定查询的对应和决策；搜索完整性与数值等价分别评分。封存旧 155 s 位姿的挑战使用旧地图。重试使用新目录，通过批次根目录的 `layout.json` 将实验名映射到选用的尝试目录，评分时该映射一并校验。[匹配批次](../../scripts/run_ncd_motion_matrix.py) · [联合评分](../../scripts/score_ncd_stage2.py)
