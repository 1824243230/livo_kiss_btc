# NTNU ARL · Fyllingsdalen 隧道

`dataset/shuju/tunnel.bag` 与 [LiDAR Degeneracy Datasets 官方原包](https://huggingface.co/datasets/ntnu-arl/lidar_degeneracy_datasets/blob/main/tunnel.bag) 的 SHA-256 一致。采集时间为 2023-09-01，约 324 秒。[数据集说明](https://github.com/ntnu-arl/lidar_degeneracy_datasets)记载无人机在挪威卑尔根自行车隧道内飞过一段约 500 m 长、8 m 宽的直道。

**本序列没有相机图像，也没有公开的逐时刻位姿真值。** 可在本项目运行激光惯性里程计（LIO）。本配置保留毫米波雷达供后续实验，当前前端只使用激光点云和外置 IMU。

## 直接测试

在工作区根目录运行。已有 `tunnel_lio.bag` 时无需安装 Ouster SDK。启动文件默认每次创建独立的输出目录，也可通过 `output_dir` 指定新目录。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:${LD_LIBRARY_PATH:-}"
mkdir -p "$PWD/logs"
out="$(mktemp -d "$PWD/logs/ntnu_tunnel.XXXXXX")"
roslaunch yh_livo ntnu_tunnel.launch \
  direct_bag_path:="$PWD/dataset/shuju/tunnel_lio.bag" output_dir:="$out"
wc -l "$out/raw_trajectory.tum"
```

`raw_trajectory.tum` 是前端估计，`state.csv` 记录重力及偏置。纯 LIO 的逐帧匹配统计写在 `src/yh_livo/Log/result/ntnu_tunnel_quality.csv`，同名运行会重写该统计文件。输出目录内的视觉相关 CSV 只有表头。运行参数见 `src/yh_livo/config/ntnu_tunnel.yaml`。

## 输入和标定

| 文件或话题 | 内容与约定 |
| --- | --- |
| `tunnel.bag` | 原始 ROS 1 包，3,472,651,034 字节。含 103,759 个 Ouster 激光包、内置 IMU 包及同步触发消息。 |
| `tunnel_lio.bag` | 解码后的 ROS 1 包。以下三个话题均按消息头时间写入。 |
| `/os_cloud_node/points` | OS0-128，10 Hz。共 3,241 帧、161,865,886 个有效第一回波点。坐标单位 m，`range` 单位 mm，`t` 为相对帧首列的纳秒数。 |
| `/vectornav_node/uncomp_imu` | VectorNav VN100，200 Hz，64,848 条。角速度 rad/s，加速度 m/s²。 |
| `/radar/cloud` | TI IWR6843AOP-EVM，10 Hz，3,242 帧，含径向速度。该话题是毫米波雷达点云。 |
| [calibration.yaml](calibration.yaml) | [官方 CAD 外参](https://github.com/ntnu-arl/lidar_degeneracy_datasets#extrinsics)、Ouster 厂内变换和[论文表 I](https://arxiv.org/pdf/2403.05332#page=5)的毫米波雷达参数。 |
| `ouster_metadata.json` | 从原包三条相同的元数据中原样导出。序列号 122306000154，含 128 组俯仰角与方位角、逐行偏移和光束原点。 |

变换 `T_A_B` 满足 `p_A = R_A_B p_B + t_A_B`。YAML 的平移用米，Ouster 原始 JSON 变换中的平移用毫米。官方 CAD 表只标注 LiDAR，本配置按[作者驱动默认的 os_sensor 点云坐标系](https://github.com/ntnu-arl/ouster-ros/blob/dev/sensor_sync_replay/launch/replay.launch#L16-L25)解释。SDK 已应用 `T_os_sensor_os_lidar`，前端只需应用 `T_vectornav_os_sensor`。Ouster 内置 IMU 与外置 VN100 是两个不同的坐标系。公开资料未提供这台 VN100 的比例因子、零偏标定及 Allan 噪声参数，算法使用项目默认协方差。

## 从原包重建

脚本先核对官方 SHA-256，再预读元数据和触发器。`--decode` 额外生成约 5.21 GB 的点云包，需要 ROS Noetic、NumPy 和 `ouster-sdk==0.10.0`。本工作区的 SDK 位于 `.deps/ouster-sdk`。复现时使用新目录以保护现有文件。

```bash
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$PWD/.deps/ouster-sdk:${PYTHONPATH:-}"
mkdir -p "$PWD/logs"
/usr/bin/python3 scripts/prepare_ntnu_tunnel.py dataset/shuju/tunnel.bag \
  --out "$(mktemp -d "$PWD/logs/ntnu_decode.XXXXXX")" --decode
```

首尾两帧不完整，保留帧号 97–3337。根据[同步驱动的计数规则](https://github.com/ntnu-arl/ouster-ros/blob/dev/sensor_sync_replay/src/lidar_packet_handler.h#L249-L339)，对每一列取硬件时间整数秒减 1 匹配 `trigger_2.frame_id`，再把纳秒余数加到该触发器的时间。每个完整扫描都跨过一次 10 Hz 触发边界，逐列计算可消除硬件秒计数的跳变。解码后首列时间为 1693536404.253536176，最后一帧最后一个有效点时间为 1693536728.349117400，均落在 VN100 记录区间内。

运行 `/usr/bin/python3 scripts/test_prepare_ntnu_tunnel.py -v` 可核对触发计数、CAD 旋转、厂内变换和点云格式。文件测试读取 `dataset/shuju` 下的本地数据。

## 真值与评测边界

[官方文件列表](https://huggingface.co/datasets/ntnu-arl/lidar_degeneracy_datasets/tree/main)没有配套轨迹，状态记录在 [ground_truth/status.yaml](ground_truth/status.yaml)。[论文实验 2](https://arxiv.org/pdf/2403.05332#page=5)在不同休息区起降，表 III 的动捕误差属于实验 1。500 m 是隧道直道的近似长度，不能据此插值轨迹或计算位置 RMSE。

[另一套 Fyllingsdalen 记录](https://huggingface.co/datasets/ntnu-arl/unified_autonomy_stack_datasets)有 Leica 参考轨迹，使用 AR-1、相机和 25 Hz 毫米波雷达。不要把它的轨迹用于此包。只有获得与本次飞行、时间基准和测量坐标系匹配的独立真值后，才可计算 ATE。现阶段可对比估计轨迹的前进距离、回退区段及匹配残差。
