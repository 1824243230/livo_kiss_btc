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

外部播放校正包时，去掉 `direct_bag_path`，传入 `image_valid_mask:="$input/valid_mask.png"`。旧版未加 `--images` 的解码包使用 `lio_only:=true`，对应 IMU 话题为 `/handsfree/imu`。若要在校正包上复现旧版 LIO，同时指定 `lio_only:=true imu_topic:=/imu/data`。

### 激光掠射回波与 RC2 纯 LIO 对照

在长走廊里，激光沿墙面擦过时，光斑拉长，点到平面残差更容易受墙面起伏和遮挡边缘影响。大量这样的回波会左右姿态和沿廊位移。新实现给每条已匹配的射线计算入射角权重，直接参与原始滤波状态和协方差更新。地图继续使用通过原有准入检查的滤波结果。算法只使用激光与已有传播姿态，不依赖车体方向、轮速或参考轨迹。

- [入射角计算](../../src/yh_livo/include/surface_information.h)使用预测姿态把去畸变后的激光点向量旋转到世界系。射线始于激光原点，杆臂在两端相减时抵消。以单位法向与射线夹角为 θ，额外残差方差为 `s² sin²θ / max(cos²θ, 0.01)`。噪声参数 `s` 是 45 度处的标准差增量系数，单位为米。这是估计器的经验模型，尚未经设备标定。
- [信息组装](../../src/yh_livo/src/frontend/voxel_map.cpp)先按原始方差和预测不确定度做创新检验。通过后，用原始方差与总方差的比值同步缩放激光信息矩阵和向量。法向正对光束时保持满权。近切向时保留原入射角权重的下限，纯 LIO 为 0.04，联合更新为 0.60。其他稳健核和同一空间块的去相关仍然生效。仅在启用 `saif/observability_en`、已有地图且预测位姿不确定度符合要求的非临时更新中使用。
- 对 RC2 校正包，`rc2_lio:=true` 关闭相机、掩膜和航向辅助输出，使用 `/imu/data`，保持方向可观性融合和启动保护。默认 RC2 联合配置使用 `lio/grazing_noise_m=0.0025`，RC2 纯 LIO 使用 0.015。传入其他 `params_file` 时保留其设置。启动参数 `grazing_noise_m:=0` 可关闭权重做同模式对照。旧 `lio_only:=true` 默认继续使用旧前端和旧话题。其他数据集默认关闭。
- 纯 LIO 按扫描末点时刻更新。位姿保存在 `src/yh_livo/Log/result/<seq_name>.txt`，相应质量表后缀为 `_quality.csv`。不要取纯 LIO 输出目录中的空 `raw_trajectory.tum`。联合模式仍使用输出目录中的 `raw_trajectory.tum`。重复运行须更换前缀，避免覆盖先前的位姿文件。

从仓库根目录加载环境，先按前文准备包含 `livo.bag` 的 `input`。以下命令依次运行纯 LIO 基线和新前端，并在完全一致的扫描时钟上评分。

```bash
source devel/setup.bash
trial="$(mktemp -d "$PWD/outputs/rc2_lio_XXXXXXXX")"
prefix="$(basename "$trial")"
roslaunch yh_livo mapping_long_corridor.launch rc2_lio:=true \
  direct_bag_path:="$input/livo.bag" output_dir:="$trial/off" \
  seq_name:="${prefix}_off" grazing_noise_m:=0
roslaunch yh_livo mapping_long_corridor.launch rc2_lio:=true \
  direct_bag_path:="$input/livo.bag" output_dir:="$trial/on" \
  seq_name:="${prefix}_on"
/usr/bin/python3 scripts/evaluate_hawkins.py --lio \
  "src/yh_livo/Log/result/${prefix}_off.txt" "src/yh_livo/Log/result/${prefix}_on.txt"
```

评分脚本的 `--lio` 要求 2,735 个位姿、1,367 个参考时刻。默认联合模式要求 2,756 个位姿、1,366 个参考时刻。每个模式单独对照。输出 `ax_95` 和 `ax_150` 分别是参考起点后 95–125 秒和 150–185 秒内，约 20 秒位移误差在参考弦方向上的 RMSE。只统计完全落在区间内、参考弦长至少 5 米的窗口。全程 ATE 保留全部重叠样本。

#### RC2 全程对照结果

以下各列为关闭权重 → 启用权重的 RMSE，单位为米。对每条原始前端轨迹只做一次 SE(3) 刚体对齐，不拟合时间偏移或尺度。纵向值来自相对位姿，不依赖全局对齐。历史包和近场包来自同一次采集，分别在解码时保留 2 米和 0.6 米以外的回波。两者都参与了参数选择。

| 前端 | 解码 | 全程位置 ATE | 去程 20 秒纵向 | 回程 20 秒纵向 |
| --- | --- | ---: | ---: | ---: |
| 纯 LIO | 历史 | 1.7690 → 1.6938 | 2.1415 → 1.9917 | 2.2171 → 2.0822 |
| 纯 LIO | 近场 | 1.7855 → 1.7136 | 2.1366 → 1.9920 | 2.2148 → 2.0755 |
| 联合 LIVO | 历史 | 1.4745 → 1.4397 | 1.9894 → 1.9876 | 2.1015 → 2.1118 |
| 联合 LIVO | 近场 | 1.4832 → 1.4820 | 2.0133 → 2.0117 | 2.1333 → 2.1768 |

纯 LIO 的全程位置误差下降约 4%，同时 1 秒相对旋转 RMSE 在历史包上由 0.574° 升至 0.632°，近场包由 0.580° 升至 0.617°。联合 LIVO 的回程纵向误差略有上升。将联合模式的 `grazing_noise_m` 提到 0.005 后，历史包与近场包的 ATE 分别为 4.2924 和 1.4308 米。加大降权会改变视觉与激光的平衡，不能直接套用纯 LIO 的值。此处的降权可以减小已有观测中的偏差，无法从平行墙面恢复缺失的沿廊几何约束。尚需独立序列验证。

### 实时位置修正

RC2 的联合 LIVO 默认增加 `/inertial_offset/pose`，类型为 `geometry_msgs/PoseStamped`，坐标系名是原世界坐标系名追加 `_inertial_offset`。评估目录中保存 `inertial_trajectory.tum`。它使用截至当前帧的 IMU、加速度偏置和独立航向位姿。输出保留航向修正后的姿态，单独调整位置。原始里程计、地图、TF、回环和 `/gyro_heading/pose` 继续使用各自原有结果。两条辅助轨迹都不可直接当作地图坐标系下的位姿。

[逐帧计算](../../src/yh_livo/include/inertial_offset.h)在相邻图像时刻之间插值姿态与加速度零偏，对转到世界系并扣除重力的比力做梯形积分。末尾不足一段采样时保持最后一个实际测量值。比较 IMU 和航向轨迹的区间平均速度，用相邻残差的差分消去未知的初速度。两个串联的一阶滤波器提取速度残差的变化，沿近期速度二阶矩的主方向估计位置偏移。方向不明确时自动减小权重，观察到的位置不变时冻结修正。偏移上限为 2 米。平滑时间常数控制历史样本的权重，发布时无需等待未来帧。

默认 `gyro_heading/inertial_tau_s` 为 4 秒。传入 `inertial_tau_s:=0` 关闭额外的位置修正，保留航向输出。两种纯 LIO 模式均关闭该功能。离开此 RC2 配置时，需显式启用航向分支并指定正时间常数。IMU 断档、时间倒退或图像位姿间隔超过 0.2 秒时，检查日志和辅助输出帧数。修正分支会停止，原始前端按已有策略处理。

使用前文的近场解码包（解码时加 `--min-range 0.6`）复跑。从仓库根目录执行，先设置 `input` 为该包的目录。

```bash
source devel/setup.bash
run="$(mktemp -d "$PWD/outputs/rc2_inertial_XXXXXXXX")"
roslaunch yh_livo mapping_long_corridor.launch \
  direct_bag_path:="$input/livo.bag" output_dir:="$run" \
  seq_name:="$(basename "$run")" inertial_tau_s:=4 save_pcd:=false
/usr/bin/python3 scripts/evaluate_hawkins.py \
  --reference "$PWD/dataset/Long_Corridor_Rosbag/ground_truth_path.csv" \
  "$run/raw_trajectory.tum" "$run/gyro_trajectory.tum" "$run/inertial_trajectory.tum"
```

另建目录，将时间常数改为 5 秒可复试本次最低 ATE。表中每行使用同一处理链，按原参考时钟对齐 1,366 个重叠时刻。各列为位置 ATE RMSE，单位为米。所有行来自同一次采集，已用于开发选参。

| 解码下限 / 前端盲区 | 入射角权重 | 原始 LIVO | 实时航向 | 实时位置 4 秒 | 实时位置 5 秒 |
| --- | --- | ---: | ---: | ---: | ---: |
| 0.6 / 2 米 | 关闭 | 1.4317 | 0.9435 | 0.8434 | 0.8299 |
| 0.6 / 0.6 米 | 开启 | 1.4820 | 0.9988 | 0.8102 | 0.7722 |
| 2 / 0.6 米 | 开启 | 1.4397 | 0.9781 | 0.8684 | 未回放 |

5 秒设置下，近场包 0.6 米盲区的 1 秒平移 RPE 从 0.1059 米增加至 0.1110 米，20 秒平移 RPE 从 0.9036 米下降到 0.8349 米。对前端未抽中的激光回波做独立端墙检查，去程 19 对窗口内，位移弦长减墙面法向距离变化的中位数在 4 秒和 5 秒设置下分别为 −0.249 和 −0.543 米。较强的修正增加了与测距的偏差，因此保留 4 秒为默认。该方法只能利用已有运动和惯性信息，主运动方向与激光几何弱方向可能不同。偏置误差、姿态误差、长时间恒速和转弯都可能降低修正可靠性。尚未达到 0.1 米目标。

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

此前关闭入射角权重时，同一份 RC2 数据的三种预处理组合上，独立实时轨迹的位置 RMSE 为 0.9435 至 0.9880 米。使用历史解码包时，原始位姿为 1.4745 米，实时修正为 0.9790 米，离线重访为 0.9322 米。两个重点区间的 20 秒纵向相对误差仍约 2 米。上述结果只适用于这次采集，与后文固定地图冷启动的验收指标分开。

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

## 长廊弱方向恢复实验

本实验的指标来自外部订阅的首发 `/aft_mapped_to_init`。估计器只能接收校正后的点云、相机和 IMU。参考轨迹 `dataset/Long_Corridor_Rosbag/ground_truth_path.csv` 仅在运行结果封存后交给评分程序。一次 RC2 采集的多次回放不能增加独立样本数。既有的航向、速度修正话题、优化地图与离线轨迹均不参与更新和主评分。

### 复现实验

工作区使用 ROS Noetic 的系统 Python。下列命令在仓库根目录运行。每个组使用独立的本机 ROS master。试验目录必须是新路径。B0 需要实施前源码、对应二进制和标定，快照存放在 `outputs/corridor_recovery/B0`。该目录的 `manifest.json` 记录实际输入摘要，`snapshot` 包含未跟踪的构建输入。重新构建前应完成两次 B0 采集。复用已封存的 B0 时从新版本构建步骤开始。

```bash
source devel/setup.bash
/usr/bin/python3 -B scripts/hawkins_recovery.py freeze --group B0
/usr/bin/python3 -B scripts/hawkins_recovery.py capture --group B0
/usr/bin/python3 -B scripts/hawkins_recovery.py verify --group B0 --report outputs/corridor_recovery/baseline.json
```

在保留 B0 的同一工作区构建新版本并执行后续组。使用 `--root` 可指定另一批实验的全新根目录，所有步骤使用相同路径。每条报告命令使用新的文件名，省略 `--report` 只打印评分。

```bash
./build.sh -DCATKIN_ENABLE_TESTING=ON
./test.sh
source devel/setup.bash
/usr/bin/python3 -B scripts/hawkins_recovery.py freeze --group B
/usr/bin/python3 -B scripts/hawkins_recovery.py prefix
/usr/bin/python3 -B scripts/hawkins_recovery.py matrix
/usr/bin/python3 -B scripts/hawkins_recovery.py verify --group J --report outputs/corridor_recovery/report.json
/usr/bin/python3 -B scripts/hawkins_geometry_audit.py --runs outputs/corridor_recovery/runs --output outputs/corridor_geometry/final.json
```

如调度中断，通过 `capture --group G --trial 2` 一类命令恢复缺失的运行。已有目录保持只读，失败记录需保留。每轮记录输入计划和实际投递单调时刻、观测者回调时刻、发布摘要与地图准入。先根据原始头时间和点云末点确定同步所需的最后计划时刻，再计算到主里程计首次接收的时间。门槛为 P95 严格小于 100 ms 并且没有持续积压或漏帧。完整性、实时性和精度分开判定。实现前的旧二进制无内部单调处理和提交打点，只能由旧程序提供的发布账本、同步头和外部订阅证据核对端到端时间。

### 参数与来源

`saif/recovery/mode` 缺省为 `off`。实验只通过每次运行的独立参数文件启用。S 将 `mode` 设置为 `shadow`、`stage` 设置为 `joint`。G、V、I、J 在 `active` 模式下依次使用 `selection`、`plane`、`increment`、`joint`。B 使用与 B0 相同的原配置。回退时在新会话使用原配置，清空试验历史。所有对照均使用相同的校正包和相机有效区域掩码，固定 OMP 4 线程和 OpenBLAS 1 线程。

保留 VLP-16 点云排序前的扫描头和原始索引。常规分支使用每三个点中的第一个，辅助分支只使用第二个，第三个保留作独立核查。新分支要求原始点时间与线束编号。激光候选使用与常规分支相同的惯性运动补偿和自适应平面匹配。通过消去旋转的平移信息与先验比较识别弱方向，阈值为 1，连续三帧超过 1.5 才解除。按条件方差下降量与残差行数的比值选择候选。每个事件的候选上限为 128 组，更新最多 24 组，参考窗口最多 5 帧和 2 秒。

平面辅助分支只处理有效掩码中未被直接视觉覆盖的纹理。线束不足、掠射、超出支撑边界、遮挡和匹配歧义都会使对应观测失效。通过克隆位姿的交叉协方差传播历史相关性。I 在弱子空间按可观测秩进行 99% 卡方检验，J 按未消费支持的条件增益保留历史。无运动学模型、车体方向或速度先验。输出的 `recovery_events.csv` 和 `recovery_sources.csv` 单独记录事件和来源，常规 CSV 的列序保持不变。

### 留出测距

运行 `scripts/hawkins_geometry_audit.py` 时省略 `--runs` 仅进行预核查。脚本从原始测量复算标定、像素校正、环号、点时钟和端墙位移。正式复核还要核验每轮的清单和来源记录。每段至少需要五对没有共用端点、由同一静态表面和多条线束支持的窗口。缺少支持时只报告覆盖和排除原因，不删去任何评分时刻。

### 2026-12-24 实测结论

**未达到 0.1000 m，保留默认关闭。** 7 组各以 1 倍速回放两次。每次均收到 2,756 个主位姿和配套 TF，对 1,385 个参考时刻中的全部 1,366 个重叠时刻评分。下表各组两轮精度相同。时延按轮次列出，单位为毫秒。历史独立航向修正话题的误差与这里的首发主里程计不能直接比较。

| 组别 | 全程 ATE RMSE (m) | 去程纵向 (m) | 回程纵向 (m) | 20 s RPE (m) | P95 (ms) |
|---|---:|---:|---:|---:|---:|
| B0 旧版 | 1.4820 | 2.0117 | 2.1768 | 0.9394 | 32.46 / 33.04 |
| B 新版缺省关闭 | 1.4820 | 2.0117 | 2.1768 | 0.9394 | 32.57 / 34.02 |
| S 仅诊断 | 1.4820 | 2.0117 | 2.1768 | 0.9394 | 46.16 / 55.06 |
| G 激光选择 | 8.5586 | 2.0244 | 9.1098 | 3.2967 | 70.96 / 49.80 |
| V 加入平面辅助视觉 | 4.1987 | 2.0034 | 2.7221 | 1.2081 | 44.96 / 44.73 |
| I 加入增量检验 | 4.1987 | 2.0034 | 2.7221 | 1.2081 | 50.26 / 46.00 |
| J 加入窗口保留策略 | 4.1987 | 2.0034 | 2.7221 | 1.2081 | 46.39 / 46.77 |

J 两轮各 2,749 帧的平移弱子空间投影为单位阵，4 帧有二维弱子空间，3 帧未识别出弱方向。没有单独识别出走廊纵向的帧。125 对端点互异的 20 秒窗中，弦长误差 RMSE 从 B 的 2.1143 m 增至 J 的 2.4595 m。达到全程 0.1 m 的必要条件为该指标不超过 0.4675 m。增加平面辅助视觉后，回程误差较 G 降低，但仍高于 B。

V、I、J 每轮 143 帧有视觉候选，340 组全部入选。I、J 的最大归一化创新平方为 2.674，未触发冲突拒绝。V、I、J 共六次的主消息摘要序列和观测来源文件相同。此序列没有显示增量检验和窗口替换的额外收益。后续优先在合成场景和影子模式验证相对特征值间隔与弱轴稳定性，无法分辨弱轴时保留常规解。该假设尚未实包验证。

**证据限制**

- 14 次均满足软件 P95 与无累计积压条件。J 第二轮 P99 为 245.21 ms，最大为 916.13 ms。B0 和 B 缺少内部处理开始与提交的独立单调时刻。B0 未预先固定六个传递依赖库和采集脚本的摘要。
- S、G、V、I、J 每轮有 13 个事件的候选池末点达到或超过原图像头时刻，最大差 157 ns。双精度秒转换为整数纳秒存在舍入。记录的来源全部早于图像。尚不能保证整个候选池在原始纳秒边界内。三路后缀替换测试的 77 个已完成前缀事件均相同。
- 留出回波的有效多线端墙配对为去程 0/50、回程 0/75。几何诊断缺证，无法据此判断真值偏差。全部结果只来自一次采集。

显式关闭的补充测试在独立 ROS master 中回放开头 15 秒，监测真值文件是否被打开。107 个事件的主话题、TF、提交与准入结果均与 B0、B、S 的对应前缀相同，监测到零次打开。此短测不计入正式 14 次回放。复跑时另选空目录。

```bash
source devel/setup.bash
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -B src/yh_livo/tests/run_ros_test.py --timeout 150 -- \
  /usr/bin/python3 -B scripts/test_hawkins_explicit_off.py --dest outputs/corridor_recovery/explicit-off-recheck
```

本地证据包括[全量报告](../../outputs/corridor_recovery/README.md)、[误差曲线](../../outputs/corridor_recovery/errors.png)、[未舍入指标](../../outputs/corridor_recovery/metrics.csv)、[分组诊断](../../outputs/corridor_recovery/diagnostics.csv)及[标定与留出核查](../../outputs/corridor_geometry/final.json)。

## 长走廊激光退化实验

本批次使用 `outputs/corridor_lio/rc2_lio_01`。参考只在采集封存后由独立进程读取。每轮以传感器头时间一倍速、独立 ROS master 运行。在运行目录执行以下命令，复现时为 batch 指定一个未使用的目录。旧版源码、可执行程序与加载库在 P0 快照中，必须先在原始版本采集两轮，再切换到新版本。禁止使用新程序补录 P0。

```bash
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4
batch="$PWD/outputs/corridor_lio/rc2_lio_01"
corridor_run() { /usr/bin/python3 -B scripts/hawkins_corridor_lio.py "$@" --root "$batch"; }
corridor_run freeze --group P0
corridor_run capture --group P0
corridor_run verify --group P0
```

P0 两轮各收到 2756 个主位姿及配套 TF，1366 个真值时刻参与固定尺度 SE(3) 评价。位置 RMSE 均为 1.482008 m，P95 时延为 113.905 和 35.800 ms。P0 没有内部处理起止时间。每轮独立判断时延和精度，保留波动。

### 新版模式和复现方式

本批次固定使用校正后的约 10 Hz 主图、VLP-16 和 IMU。只验证原在线联合建图路径。默认 `saif/corridor_lio/mode=off`、`saif/corridor_lio/zero_visual=false`。关闭旧 `saif/recovery/mode`，不启用 24 Hz 光流或车辆约束。新模式要求独立的评估输出目录。通过采集工具切换互斥组，回退时关闭两个新选项并重启，不复用试验中的地图和窗口。

下列前 3 条命令仅用于新批次在 P0 验封并完成新版本编译后执行一次。现有批次已经完成注册、字段检查与留出点提取。复核现有批次时，从第二段开始，保持已登记的源文件、可执行程序、动态库、输入和线程设置不变。

```bash
corridor_run freeze --group B
corridor_run audit-fields
/usr/bin/python3 -B scripts/corridor_holdout.py "$batch"
```

```bash
corridor_run prefix &&
corridor_run matrix &&
corridor_run verify --group all &&
corridor_run verify --group all
```

正式矩阵已有两轮 P0，新程序的九组各需两轮独立 ROS 回放。每次复算同时核查位姿、TF、三路传感器、时延、封存及组别。F 是唯一预定主候选。两轮均要求全程位置 RMSE ≤ 0.1 m、P95 < 100 ms 且无累计积压。还须通过零视觉对照、分支归因和入图检查才考虑启用。

### 2026-12-25 实施进度

**未通过实包验收，默认保持关闭。** 新版需要的 ROS 回环连接被沙箱限制。已取得用户授权，沙箱外短测自动审批及重试仍超时被拒绝，正式进度为 2/20 轮。未取得新版首发时延或精度。工作区缺失的旧派生包、掩码和摘要从本机回收站复制恢复，已核验输入身份。

另用独立离线驱动完成九组各两轮全程诊断。每轮位姿数为 2,756，重叠真值数为 1,366。以下数据仅用于同一驱动内的比较。

| 离线组 | 位置 RMSE (m) | 回程纵向误差 (m) | 准入帧 |
|---|---:|---:|---:|
| B 默认关闭 | 4.1305 | 2.8304 | 2754 |
| S 影子 | 4.1305 | 2.8304 | 2754 |
| C 单位投影 | 1.4710 | 2.1175 | 2754 |
| H 硬投影 | 13.6741 | 5.2973 | 2726 |
| K 投影与结构 | 2310.7161 | 6.6747 | 1810 |
| I 投影与强度 | 14.7941 | 12.0344 | 2494 |
| F 联合 | 13.0502 | 9.5421 | 2729 |
| Z0 零视觉基线 | 1.7323 | 2.2236 | 2754 |
| Z 零视觉联合 | 9.3324 | 5.2311 | 2077 |

同一离线驱动下旧版、B 和 S 的共同状态列相同。离线旧版与真实 P0 的同刻位置最大相差 16.5337 m，原因待查。该驱动自行同步输入，缺少实际发布和订阅，不能跨执行方式归因。F 在 909 个投影事件中仅有 184 个事件接纳跨帧激光补强。K 在首帧后 198.924 s 起连续 767 帧未入图，发散尾段计入评分。详见[实验报告](../../outputs/corridor_lio/rc2_lio_01/README.md)、[离线未舍入指标](../../outputs/corridor_lio/rc2_lio_01/diagnostic/summary/metrics.csv)和[留出证据](../../outputs/corridor_lio/rc2_lio_01/diagnostic/summary/results.json)。

另开[补充离线对照](../../outputs/corridor_lio/rc2_identity_probe_01/README.md)，只在诊断驱动中将联合组改成单位投影。两次联合 RMSE 均为 1.4713 m，两次零视觉均为 1.7324 m。两轮各组的位姿文件和激光来源文件逐字节一致。相比不加跨帧激光的 C，单位投影下的联合组没有显示净改善。[全程误差曲线](../../outputs/corridor_lio/rc2_identity_probe_01/errors.png)仅展示该离线对照。
