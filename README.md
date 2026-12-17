# LIVO · KISS-Matcher · BTC

ROS 1 工作区，使用 LiDAR、IMU 和相机进行实时里程计估计。BTC 用于建图回环和固定地图重定位的地点检索。重定位时，KISS-Matcher 对候选子图做全局粗配准，small_gicp 在先验地图中精配准，经过独立扫描复核后恢复 SA-LIVO 跟踪。

**已修复 LIVO 退化增强全开时的建图启动失败与轨迹发散问题。** [Hilti exp18 原始频率回放](#hilti-exp18-走廊退化对照)中，使用 `enhanced:=true` 可完成全程建图，位置 RMSE 为 7.46 cm。

## 构建

构建脚本默认使用 ROS Noetic、GCC 9 和 Python 3。请先安装 ROS 依赖、PCL、OpenCV、Eigen、Sophus 1.22.10、Ceres 2.1.0、small_gicp 和 KISS-Matcher 的依赖。Livox 硬件驱动需要 Livox SDK2，Velodyne 解码工具需要 velodyne_pointcloud。详见[构建脚本](scripts/build_ros1.sh)和[主包依赖](src/sa_livo/CMakeLists.txt)。脚本默认在工作区的 `.deps/install` 下查找 Sophus。

```bash
./build.sh
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

## Quad-Easy 建库与 Quad-Medium 冷启动

在工作区根目录加载上述环境后，使用同一物理相机 cam0。建图输出目录须为新目录。

```bash
run_dir="$PWD/src/sa_livo/Log/btc_run"
bash dataset/ncd/run_ncd_direct.sh easy --camera cam0 --loop --output "$run_dir/easy"
map="$run_dir/easy/optimized_map.pcd"
medium=2021-07-01-11-31-35_0-quad-medium
roslaunch sa_livo ncd.launch camera:=cam0 map_path:="$map" btc_index_path:="$map.btc" \
  direct_bag_path:="$PWD/dataset/$medium/$medium.bag" output_dir:="$run_dir/medium" \
  save_relocalization_queries:=true
```

建图结束时保存 `optimized_map.pcd`、`optimized_map.pcd.yaml` 和 `optimized_map.pcd.btc`。BTC 文件内含提取配置、描述子、雷达系子图和优化后的六自由度位姿，加载时校验索引内容及对应 PCD。复制地图时请保留这三个文件。

Quad 离线建图在回环优化完成后读取同一包的 `/os_cloud_node/imu`，利用独立加速度观测和轨迹速度变化估计倾斜及高度残差。高度采用有界的短时预测，单个子图最多调整 10 厘米，倾角最多调整 2°。轨迹、地图、重力元数据和 BTC 位置使用同一组修正，逐子图的改动保存在 `inertial_refinement.csv`。数据缺失、时间断裂或重力方向不一致时保留原图。该设置依赖 Quad 的 Ouster 坐标轴和标定，其他传感器可将 `loop_closure/lidar_imu_topic` 留空。实时重定位只需要原有传感器输入。

也可用以下命令按 1 倍速回放 Medium，记录 ROS 状态和位姿。该命令会启动独立的 ROS master。

```bash
/usr/bin/python3 dataset/ncd/run_ncd_localization.py medium "$map" --camera cam0 --output "$run_dir/full_run"
```

定位启动文件默认自动发现相邻的 `.btc` 文件。选用 `gravity_search` 或 `map_index_path` 时，自动模式保留所选搜索方式。旧地图缺少索引时沿用原有地图搜索。显式指定 BTC 路径时，若索引缺失、损坏、与地图不符或与其他搜索配置冲突，节点会报错。

`btc_top_k` 默认取 5。KISS-Matcher 估计当前雷达到候选子图的变换，结合子图的优化位姿转换到地图系。small_gicp 先用候选子图精配准，再用两次新扫描在固定地图上复核。开启查询记录后，输出目录的 `verification.jsonl` 保存候选子图编号、BTC 得分、配准和复核结果。

候选歧义或复核失败时，节点默认间隔 5 秒重试，每轮最多尝试 3 次。直接读包的 BTC 模式以传感器时间计算重试间隔。订阅 `/localization/status` 查看状态和拒绝原因，`TRACKING` 且 `valid=true` 时使用 `/localization/pose`。可调用 `rosservice call /localization/relocalize` 重新触发。

实时节点在全局搜索期间用降采样点云估计帧间运动，失败时回到原分辨率。查询和复核仍使用原分辨率。跟踪阶段如果相机积压超过默认的 0.2 秒，节点把相邻图像对应的雷达切片合并，保留雷达点和 IMU 观测。只有在新图像已有雷达和 IMU 覆盖时才跳过旧图像，位姿过期保护继续生效。

离线工具 `ncd_motion_match` 在 BTC 搜索完整且出现多个相近地点时，会分别在两帧独立点云上复核每个候选地点。两次复核反推的起始位姿必须一致。比较时未匹配点按对应距离上限计入误差，两帧均领先其他有效候选至少 `ambiguity_rmse`（默认 0.05 米）才接受。平局、仅一帧领先或两帧支持不同地点时仍会拒绝。可在结果 YAML 的 `hypotheses` 中查看各候选的复核记录。

## Hilti exp18 走廊退化对照

### 修复验证

在 `Hilti-2021_exp18_corridor_lower_gallery_2` 原始数据上，两组全开配置均在首个位姿后约 0.15 秒首次写入正式地图。工作区 19 项回归测试全部通过。

| 建图模式 | 修复前允许入图帧数 | 修复后允许入图帧数 | 位置 RMSE | 姿态 RMSE |
|---|---:|---:|---:|---:|
| LIVO 退化增强全开 | 0 / 4,154 | 3,390 / 4,154 | 7.46 cm | 1.386° |
| LIO 退化增强全开 | 0 / 4,088 | 2,672 / 4,088 | 9.00 cm | 1.755° |
| LIO 仅开启退化保护 | 2 / 4,088 | 4,088 / 4,088 | 10.08 cm | 1.812° |

表中误差来自修复后的无回环轨迹。各组在 766 个共同 IMU 真值时刻插值并做无尺度 SE(3) 对齐。末尾约 22.7 秒缺少真值，未计入评分。另按 LIVO 自身的位姿时刻对齐检查，起步 0.3 秒内有 4 次姿态误差超过 5°，峰值为 5.26°。

### 运行方法

[`hilti_exp18.launch`](src/sa_livo/launch/hilti_exp18.launch) 建图默认启用 [pv10+i900+be0.1+κth0.03 LIO](src/sa_livo/config/hilti_exp18_lio.yaml)。平面方差项乘以 10，用前 900 条 IMU 样本初始化，激光束角误差为 0.1°，平面度比值阈值为 0.03。视觉仍按原始图像时刻运行并切分点云，联合更新中的视觉权重为零。传入 `map_path` 的已有地图定位流程沿用原配置。

在工作区根目录加载 ROS 环境后，直接读取原始 bag。各组保留 cam0、PandarXT-32 和 IMU 的原始消息与采集时间，沿用标定时差，关闭回环。`img_rate_hz=0` 表示关闭相机限频。

```bash
bag="$PWD/data/Hilti-2021_exp18_corridor_lower_gallery_2/exp18_corridor_lower_gallery_2.bag"
output="$PWD/src/sa_livo/Log/exp18_$(date +%Y%m%d_%H%M%S)"
run_exp18() {
  local name="$1"
  shift
  roslaunch sa_livo hilti_exp18.launch direct_bag_path:="$bag" output_dir:="$output/$name" \
    loop_enabled:=false record_observations:=true "$@"
}
run_exp18 enhanced enhanced:=true
# 可选对照
run_exp18 lio
run_exp18 lio_enhanced lio_only:=true enhanced:=true
run_exp18 baseline lio_only:=false
run_exp18 visual frontend_profile_file:="$PWD/src/sa_livo/config/hilti_exp18_visual.yaml"
```

检查日志中的 `[ DIRECT BAG ] finished` 和 `[ CAMERA INPUT ]`，本包应读入 4,376 张 cam0 图像、1,094 帧雷达和 43,656 条 IMU，且 `rate_filtered`、`queue_evictions` 均为零。初始化和缺少有效雷达点的图像时刻记录在 `rejected_observations.csv`。

`enhanced:=true` 单独使用时在原始 LIVO 参数上加载[退化增强配置](src/sa_livo/config/hilti_exp18_degeneracy.yaml)。同时指定 `lio_only:=true` 可保留上述 LIO 参数并叠加增强配置。`frontend_profile_file` 可替换增强配置，例如上面的 `visual` 仅开启[局部视觉质量评估](src/sa_livo/config/hilti_exp18_visual.yaml)。方向求解优先于相对先验和自适应阈值，两者不会叠加放大方向门控。

方向模式在启动阶段把之前的雷达切片暂存于独立索引，最长 0.5 秒、最多 32 个切片。时间回退或惯性传播中断后，旧索引不能再用于匹配。后续观测通过几何支持、可观测性和方差检查才写入正式地图，之前暂存的点不会补写。可通过 `observations.csv` 的 `admitted`、`reason` 与 `livo_quality.csv` 的 `map_blocked` 核对。

纯 LIO 下，视觉权重为零不会被计作视觉失效。LIVO 起步时仍融合有效的视觉信息，首次成功使用达到质量阈值的视觉观测后，低视觉质量才参与退化保护。完全缺少观测时，启用姿态保持的系统会保留当前时刻的 IMU 姿态预测，避免转弯时反复恢复旧朝向。

### Super-LIO 前端选项

在上面的 `run_exp18` 函数定义后执行以下命令。两组均启用退化增强，保持原始传感器频率。默认启动和单独传入 `enhanced:=true` 时保留原算法。已有地图定位沿用原有 BTC、KISS-Matcher 和 small_gicp 流程。

```bash
run_exp18 super_livo super_lio:=true
run_exp18 super_lio super_lio:=true lio_only:=true
```

本项目参考 [Super-LIO 的 OctVoxMap 和观测更新](https://github.com/Liansheng-Wang/Super-LIO/tree/c13c5de2b7c714f1a7242fb9867d41a9ead53c74/src/super_lio)，将邻域搜索适配到已有的八叉树平面地图。切片仍按原时刻参与估计，点与平面的协方差、SAIF 可观测性和正式入图检查均保留。

| 参数 | [LIVO](src/sa_livo/config/hilti_exp18_super_livo.yaml) | [纯 LIO](src/sa_livo/config/hilti_exp18_super_lio.yaml) | 作用 |
|---|---|---|---|
| `lio/ordered_neighbors_en` | 开 | 开 | 本格缺失或匹配失败时，按到体素的最小距离检查最多 7 个相邻格。通过范围和协方差检验后，每点只保留似然最大的一个平面。 |
| `lio/neighbor_radius_ratio` | 0.25 | 0.25 | 邻格最小距离上限相对于根体素边长的比例，取值在 (0, 0.5]。0.5 m 根体素对应 0.125 m 上限。 |
| `preprocess/closest_to_center_en` | 关 | 开 | 将扫描体素质心替换为距中心最近的真实回波，保留原始点字段。 |
| `lio/selective_reassoc_en` | 关 | 开 | 第一次位姿修正后只重查跨格、残差超限或发生明显移动的未匹配点，每个切片最多重查一次。 |

临时地图阶段沿用原有采样与关联方式。正式地图建立后，按 2 m 参考距离估算位姿不确定性，低于测距噪声才允许启用新策略。视觉参与时，选择性重搜还要求已建立跟踪、视觉权重至少为 0.5 且未触发退化保护。纯 LIO 不使用视觉评分。邻域搜索和选择性重搜适用于固定尺寸八叉树关联，即 `saif/baseline_lio_association_en=true`，且关闭 `lio/adaptive_support_en` 和 `lio/adaptive_voxel_en`。选择性重搜与 `lio/reassoc_each_iter_en` 互斥。

以下六组对照均使用退化增强全开的 Hilti exp18 配置，按上文的 766 个共同真值时刻评估，关闭回环。粗体标出 `super_lio:=true` 选用的配置。LIVO 优先缩短建图停顿并降低位置误差，姿态 RMSE 增加了约 0.036°。纯 LIO 下三项组合的位置误差最低。结果只覆盖本次走廊序列。

| 新增功能 | LIVO 位置 / 姿态 RMSE | LIVO 入图数 | 纯 LIO 位置 / 姿态 RMSE | 纯 LIO 入图数 |
|---|---:|---:|---:|---:|
| 全关 | 7.46 cm / 1.386° | 3,390 | 9.00 cm / 1.755° | 2,672 |
| 真实点采样 | 9.91 cm / 1.811° | 3,369 | 8.24 cm / 1.639° | 2,763 |
| 邻域搜索 | **7.15 cm / 1.422°** | **3,554** | 8.49 cm / 1.760° | 2,884 |
| 选择性重搜 | 8.12 cm / 1.396° | 3,431 | 9.35 cm / 1.951° | 2,767 |
| 邻域搜索和选择性重搜 | 7.79 cm / 1.493° | 3,530 | 11.24 cm / 1.543° | 2,724 |
| 三项全开 | 12.82 cm / 1.894° | 3,460 | **7.99 cm / 1.724°** | **2,847** |

串行复跑时，推荐配置将 LIVO 最长连续未入图时间从 4.475 秒缩短至 1.950 秒，纯 LIO 从 1.700 秒缩短至 1.150 秒。单次离线回放的前端 P99 耗时有所增加，LIVO 从 14.12 ms 增至 14.65 ms，纯 LIO 从 15.22 ms 增至 19.27 ms。这些计时不包含完整的传输和调度延迟。序列末尾约 22.7 秒缺少真值，仅检查轨迹连续性和入图状态。

可用[回放脚本](scripts/run_hilti_frontend.sh)复现实验。每次运行分别保存参数、日志和轨迹。[评分脚本](scripts/evaluate_hilti_frontend.py)校验相机时间戳、雷达及 IMU 切片摘要、轨迹覆盖和入图条件。输出中的 `REVIEW` 提醒检查这次步行数据中超过 10 m/s 的峰速或超过 5 秒的入图停顿。LIVO 单开真实点采样时最长停顿为 5.025 秒，触发该提示。

```bash
bash scripts/run_hilti_frontend.sh livo control recommended
bash scripts/run_hilti_frontend.sh lio control recommended
# 依次比较原算法、真实点、邻域搜索、选择性重搜、搜索与重搜、三项同时启用
bash scripts/run_hilti_frontend.sh livo
bash scripts/run_hilti_frontend.sh lio
```

## Hawkins Long Corridor

- [启动文件](src/sa_livo/launch/hawkins_corridor.launch)和[数据准备与回放说明](validation/hawkins_v2/README.md)
- [离线建图与重定位报告](validation/hawkins_v2/degenerate_report.md)和[后续漂移分析](validation/hawkins_drift/README.md)
- [系统规格](openspec/specs)和[变更归档](openspec/changes/archive)

正式批次在 0.5 m、5° 的全局精度和连续跟踪要求下，四组冷启动均未通过。结果仅覆盖这次 Hawkins 采集。

## 复现实验所需文件

仓库包含源码、配置、测试、输入清单和报告。原始及转换后的 ROS bag、生成的地图与索引、完整回放记录和本地构建依赖需单独准备。实验文档中的数据路径对应原工作区。

历史批次的输入清单锁定了文件摘要和绝对路径 `/home/hyh/salivov1`。在其他路径运行 `test_degenerate_input_boundary` 会触发路径校验。复核该批次时请按原路径恢复输入。缺少旧回放结果时，`test_original_scores_preserved` 会跳过。
