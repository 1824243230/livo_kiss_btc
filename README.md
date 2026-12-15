# LIVO · KISS-Matcher · BTC

ROS 1 工作区，使用 LiDAR、IMU 和相机进行实时里程计估计。BTC 用于建图回环和固定地图重定位的地点检索。重定位时，KISS-Matcher 对候选子图做全局粗配准，small_gicp 在先验地图中精配准，经过独立扫描复核后恢复 SA-LIVO 跟踪。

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

## Hawkins Long Corridor

- [启动文件](src/sa_livo/launch/hawkins_corridor.launch)和[数据准备与回放说明](validation/hawkins_v2/README.md)
- [离线建图与重定位报告](validation/hawkins_v2/degenerate_report.md)和[后续漂移分析](validation/hawkins_drift/README.md)
- [系统规格](openspec/specs)和[变更归档](openspec/changes/archive)

正式批次在 0.5 m、5° 的全局精度和连续跟踪要求下，四组冷启动均未通过。结果仅覆盖这次 Hawkins 采集。

## 复现实验所需文件

仓库包含源码、配置、测试、输入清单和报告。原始及转换后的 ROS bag、生成的地图与索引、完整回放记录和本地构建依赖需单独准备。实验文档中的数据路径对应原工作区。

历史批次的输入清单锁定了文件摘要和绝对路径 `/home/hyh/salivov1`。在其他路径运行 `test_degenerate_input_boundary` 会触发路径校验。复核该批次时请按原路径恢复输入。缺少旧回放结果时，`test_original_scores_preserved` 会跳过。
