# Quad-Easy 建库与 Quad-Medium 冷启动

请按照[根目录 README](../../README.md) 在仓库根目录构建工作区并加载 ROS 环境。以下命令均在仓库根目录运行。建图和定位都使用同一台物理相机 cam0。

## 用 Quad-Easy 建图

将两份 ROS bag 分别放入 `dataset/2021-07-01-10-37-38-quad-easy/` 和 `dataset/2021-07-01-11-31-35_0-quad-medium/`，文件名为所在目录名加 `.bag`。使用[直接回放脚本](../../scripts/ncd/run_ncd_direct.sh)开启回环并导出地图。建图输出目录 `$run_dir/easy` 须为新目录。重复运行时请更换 `run_dir`。

```bash
run_dir="$PWD/src/sa_livo/Log/btc_run"
bash scripts/ncd/run_ncd_direct.sh easy --camera cam0 --loop --output "$run_dir/easy"
map="$run_dir/easy/optimized_map.pcd"
```

建图结束后，复制地图时请一起保留以下三个文件。

| 文件 | 用途 |
|---|---|
| `optimized_map.pcd` | 回环优化后的点云地图 |
| `optimized_map.pcd.yaml` | 地图元数据 |
| `optimized_map.pcd.btc` | BTC 提取配置、描述子、雷达系子图及优化后的六自由度位姿 |

Quad 离线建图在回环优化完成后读取同一包的 `/os_cloud_node/imu`，利用独立加速度观测和轨迹速度变化估计倾斜及高度残差。高度采用有界的短时预测，单个子图最多调整 10 厘米，倾角最多调整 2°。轨迹、地图、重力元数据和 BTC 位置使用同一组修正，逐子图的改动保存在 `inertial_refinement.csv`。

数据缺失、时间断裂或重力方向不一致时保留原图。该设置依赖 Quad 的 Ouster 坐标轴和标定，其他传感器可将 `loop_closure/lidar_imu_topic` 留空。实时重定位只需要原有传感器输入。

## 用 Quad-Medium 冷启动

在同一终端继续执行，沿用上一步的 `run_dir` 和 `map`。下面两种方式分别将结果写入 `medium/` 和 `full_run/`。

### 直接读包并保存候选查询

```bash
medium=2021-07-01-11-31-35_0-quad-medium
roslaunch sa_livo ncd.launch camera:=cam0 map_path:="$map" btc_index_path:="$map.btc" \
  direct_bag_path:="$PWD/dataset/$medium/$medium.bag" output_dir:="$run_dir/medium" \
  save_relocalization_queries:=true
```

[启动文件](../../src/sa_livo/launch/ncd.launch)默认自动发现相邻的 `.btc` 文件。选用 `gravity_search` 或 `map_index_path` 时，自动模式保留所选搜索方式。旧地图缺少索引时沿用原有地图搜索。加载时会校验索引内容和对应的 PCD。显式指定 BTC 路径时，若索引缺失、损坏、与地图不符或与其他搜索配置冲突，节点会报错。

`btc_top_k` 默认取 5。KISS-Matcher 估计当前雷达到候选子图的变换，结合子图的优化位姿转换到地图系。small_gicp 先用候选子图精配准，再用两次新扫描在固定地图上复核。开启查询记录后，输出目录的 `verification.jsonl` 保存候选子图编号、BTC 得分、配准和复核结果。

### 按 1 倍速记录 ROS 状态和位姿

[定位回放脚本](../../scripts/ncd/run_ncd_localization.py)会启动独立的 ROS master。输出目录 `$run_dir/full_run` 也须为新目录。

```bash
/usr/bin/python3 scripts/ncd/run_ncd_localization.py medium "$map" --camera cam0 --output "$run_dir/full_run"
```

## 判断定位是否有效

订阅 `/localization/status` 查看状态和拒绝原因。仅在状态为 `TRACKING` 且 `valid=true` 时使用 `/localization/pose`。候选歧义或复核失败时，节点默认间隔 5 秒重试，每轮最多尝试 3 次。直接读包的 BTC 模式以传感器时间计算重试间隔。可调用 `rosservice call /localization/relocalize` 重新触发。

实时节点在全局搜索期间用降采样点云估计帧间运动，失败时回到原分辨率。查询和复核仍使用原分辨率。跟踪阶段如果相机积压超过默认的 0.2 秒，节点把相邻图像对应的雷达切片合并，保留雷达点和 IMU 观测。只有在新图像已有雷达和 IMU 覆盖时才跳过旧图像，位姿过期保护继续生效。

离线工具 `ncd_motion_match` 在 BTC 搜索完整且出现多个相近地点时，会分别在两帧独立点云上复核每个候选地点。两次复核反推的起始位姿必须一致。比较时未匹配点按对应距离上限计入误差，两帧均领先其他有效候选至少 `ambiguity_rmse`（默认 0.05 米）才接受。平局、仅一帧领先或两帧支持不同地点时仍会拒绝。可在结果 YAML 的 `hypotheses` 中查看各候选的复核记录。

如果只需评估无回环前端，请参阅[多序列前端实测报告](../../validation/dataset_20261217_1057/README.md)。该报告中的 Quad-Easy 与 Quad-Medium 分别独立运行，未使用固定地图定位。
