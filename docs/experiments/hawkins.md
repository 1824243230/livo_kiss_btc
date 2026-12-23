# Hawkins Long Corridor

请按照[根目录 README](../../README.md) 在仓库根目录构建工作区并加载 ROS 环境。下方复跑文档中的命令以仓库根目录为工作目录。

**正式批次的四组冷启动均未通过。** 全局精度门槛为 0.5 m、5°，同时要求连续跟踪。静止起点发布的 279 帧全部超限，三个运动起点均未发布位姿。结果仅覆盖这次 Hawkins 采集。

## RC2 单次 LIVO 建图

CMU SubT-MRS 的 `SubT_MRS_Hawkins_Long_Corridor_RC` 序列使用 RC2 平台。[原始输入配置](../../src/yh_livo/config/long_corridor_livo_profile.yaml)记录原包和话题。[建图配置](../../src/yh_livo/config/long_corridor.yaml)保留原始 MEI 标定和两个传感器到 IMU 的变换，运行时使用校正后的针孔内参及换算后的雷达到相机外参。

从原包开始时，使用已构建的 `decode_velodyne_bag` 和 `rectify_mei_bag`，前者需要 ROS Noetic 的 `velodyne_pointcloud`。两步都按消息头时间写包。相机由 24 Hz 采样到 10 Hz，建图时不再限频。

```bash
source devel/setup.bash
mkdir -p "$PWD/outputs"
input="$(mktemp -d "$PWD/outputs/rc2_XXXXXXXX")"
rosrun yh_livo decode_velodyne_bag \
  "$PWD/dataset/Long_Corridor_Rosbag/raw_data_core_2023-07-25-03-01-44.bag" \
  "$input/decoded.bag" "$(rospack find velodyne_pointcloud)/params/VLP16db.yaml" --images
rosrun yh_livo rectify_mei_bag "$input/decoded.bag" "$input/livo.bag" \
  "$PWD/validation/hawkins_corridor/rectify.yaml"
```

解码器默认保留 2 到 150 米的回波，沿用历史输入。若要测试近场回波，在解码命令的 `--images` 后追加 `--min-range 0.6`，并使用新的输出目录。Hawkins LIVO 配置的 `preprocess/blind` 为 0.6 米，只过滤包中已有的点。调整盲区无法恢复解码时丢弃的回波。改变解码范围也会改变每三点抽取一点的采样相位。比较近场贡献时，使用同一份 0.6 米解码包分别测试两种前端盲区。

单次联合更新使用 `saif/bootstrap_overlap_en` 保护启动交接。首帧获准入图后，优先在正式地图中匹配。如果首次线性化通过创新检验的独立区域少于 6 个，使用只读临时地图重试。两套观测只选一套参与更新。临时地图在第二次入图、时间不连续、提交失败或达到原有寿命上限时释放，未通过检查的点不会复制到正式地图。双事件模式跳过该交接。旧版 `lio_only:=true` 默认关闭交接并保留 2 米盲区。

已有校正包时，直接将 `input` 设为包含 `livo.bag` 和 `valid_mask.png` 的绝对目录。[单次建图入口](../../src/yh_livo/launch/mapping_long_corridor.launch)默认订阅 `/velodyne_points`、`/imu/data` 和 `/camera_1/image_rect`，关闭回环。以下命令将彩色地图和 15 cm 体素降采样地图写入 `src/yh_livo/Log/PCD/`。重复保存时可用 `seq_name` 指定新的文件名前缀。

```bash
roslaunch yh_livo mapping_long_corridor.launch \
  direct_bag_path:="$input/livo.bag" use_rviz:=true save_pcd:=true
```

外部播放校正包时，去掉 `direct_bag_path`，传入 `image_valid_mask:="$input/valid_mask.png"`。旧版未加 `--images` 的解码包使用 `lio_only:=true`，对应 IMU 话题为 `/handsfree/imu`。若要在校正包上仅测试 LIO，同时指定 `lio_only:=true imu_topic:=/imu/data`。

### 实时航向与离线复算

Hawkins 单次联合建图默认启用 `gyro_heading/enabled`。在首个位姿之前需要约 0.5 秒的静稳 IMU 数据，按 200 Hz 设计。节点只用截至当前位姿的 IMU 样本估计静稳时的陀螺仪零偏，积分绕世界竖直方向的转角。它对比 LIVO 的转角，以 1 秒时间常数平滑差值，再用相邻两次修正角的均值旋转位移增量。每一步的长度不变，不需要车型或运动学参数。详见[航向计算](../../src/yh_livo/include/gyro_heading.h)和[独立输出](../../src/yh_livo/src/mapper/LIVMapperLoop.cpp)。

在已设置 `input` 的工作区终端，用一个新目录运行。实验按传感器时间处理校正包。

```bash
source devel/setup.bash
run="$(mktemp -d "$PWD/outputs/rc2_heading_XXXXXXXX")"
roslaunch yh_livo mapping_long_corridor.launch \
  direct_bag_path:="$input/livo.bag" output_dir:="$run" \
  use_rviz:=false save_pcd:=false > "$run/launch.log" 2>&1
wc -l "$run/raw_trajectory.tum" "$run/gyro_trajectory.tum"
```

- `/gyro_heading/pose` 发布 `geometry_msgs/PoseStamped`，坐标系为原世界坐标系名追加 `_gyro_heading`。启用评估输出时，`gyro_trajectory.tum` 保存该轨迹。此坐标系与原地图之间没有固定的 TF。原始里程计、`raw_trajectory.tum`、TF、协方差、地图和回环都继续采用原估计。
- 静稳初始化失败、IMU 时间倒退或间断超过约 20 ms 时检查日志和帧数。修正输出可能停止，原始 LIVO 继续按原有策略工作。`lio_only:=true` 会关闭修正。其他配置默认关闭该功能。切换到固定地图定位、双事件模式或后端平滑试验时，使用关闭该项的配置。
- 使用以下[离线工具](../../src/yh_livo/tools/offline/refine_gyro_heading.py)时，输入为原始 LIVO 位姿与同一采集的 IMU。它读取完整历史，用重访点对保留原估计的相对位移和航向，拟合缓慢变化的零偏。没有独立匹配验证的重访只能作为软约束。点对不足或传入 `--mode constant` 时按首尾转角差估计常值零偏。命令使用 ROS Noetic 的 Python 环境、NumPy 和 SciPy。IMU 时间偏移默认为 0，若修改了建图时的偏移需同步设置 `--imu-offset`。

```bash
bag="$PWD/data/Long_Corridor_Rosbag/raw_data_core_2023-07-25-03-01-44.bag"
tool=src/yh_livo/tools/offline/refine_gyro_heading.py
/usr/bin/python3 "$tool" "$run/raw_trajectory.tum" "$bag" "$run/offline.tum"
```

可选[速度修正](../../src/yh_livo/tools/offline/imu_velocity.py)需要同次运行的状态日志。下次建图会改写该日志，应提前复制。重力模长取自此次配置，初始化模长取自本次启动日志。该实验会改变局部距离，回程测距一致性变差，默认不使用。每次输出均需采用新文件名。

```bash
cp src/yh_livo/Log/mat_out.txt "$run/mat_out.txt"
acc=$(sed -nE 's/.*IMU initialized: mean acceleration ([0-9.]+).*/\1/p' "$run/launch.log")
/usr/bin/python3 "$tool" "$run/raw_trajectory.tum" "$bag" "$run/constant.tum" \
  --mode constant --velocity-output "$run/constant_velocity.tum" \
  --states "$run/mat_out.txt" --gravity-norm 9.7946 --initial-acc-norm "$acc"
```

使用[专用评分脚本](../../scripts/evaluate_hawkins.py)比较完整回放。默认参考为 `data/Long_Corridor_Rosbag/ground_truth_path.csv`，可用 `--reference` 指定其他存放位置。脚本检查各轨迹的时间戳一致，要求 2,756 个位姿且覆盖 1,385 个参考时刻中的 1,366 个。按参考时刻插值位姿，位置采用线性插值，旋转采用球面线性插值。每条轨迹只做一次全程固定尺度 SE(3) 对齐，保留全部匹配误差。短片段及不同帧率的数据不适用。

```bash
/usr/bin/python3 scripts/evaluate_hawkins.py \
  "$run/raw_trajectory.tum" "$run/gyro_trajectory.tum" "$run/offline.tum"
```

同一份 RC2 数据的三种预处理组合上，独立实时轨迹的位置 RMSE 为 0.9435 至 0.9880 米。使用历史解码包时，原始位姿为 1.4745 米，实时修正为 0.9790 米，离线重访为 0.9322 米。两个重点区间的 20 秒纵向相对误差仍约 2 米。上述结果只适用于这次采集，与后文固定地图冷启动的验收指标分开。

### 两项默认关闭的实验选项

- `time_offset/imu_time_offset` 的单位为秒，默认 0。数值加到 IMU 测量时间上。例如 `-0.009` 表示提前 9 毫秒。原消息和传感器输入统计保持不变。Hawkins 的角运动对比支持测试这一延迟，但完整回放未显示稳定的精度收益。
- `sa_vio/plane_patch_warp_en` 用激光锚点的局部切平面将参考图像块投影到当前帧。启用时需要 `local_quality_en`、`patch_information_en`，并将 `patch_search_px` 置零。长廊回程的实验中曾出现明显的纵向漂移，建议仅用于对照实验。

## 数据准备与复跑

按[数据准备与回放说明](../../validation/hawkins_v2/README.md)准备转换后的 VLP-16、IMU 和校正后的 10 Hz 相机数据。原始 Velodyne 包不能直接传给建图节点。历史批次的输入清单锁定了路径和摘要，复核旧记录前请核对[根目录 README](../../README.md)中的复现说明。

[启动文件](../../src/yh_livo/launch/hawkins_corridor.launch)默认在建图时开启回环。传入 `map_path` 后只执行固定地图定位。回程定位使用单独生成的去程先验地图及同名 `.yaml` 元数据。

## 结果与验收条件

- [离线建图与重定位报告](../../validation/hawkins_v2/degenerate_report.md)列出正式批次的评分、冷启动条件和各起点的失败原因。
- [后续漂移分析](../../validation/hawkins_drift/README.md)记录进一步排查的结果。
- [系统规格](../../openspec/specs)和[变更归档](../../openspec/changes/archive)保留相关需求与历史方案。
