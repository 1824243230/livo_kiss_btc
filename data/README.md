# 本地数据索引

工作区的 `dataset` 是指向 `data` 的相对链接。两种写法访问同一份文件。命令均从工作区根目录运行，先加载 `source devel/setup.bash`。

| 序列 | 可直接回放的输入，相对于 `data/` | 参考轨迹 | 操作说明 |
| --- | --- | --- | --- |
| M2DGR gate_01 | `gate/gate_01_livo.bag` | `gate/gate_01.txt`，Xsens | [LIVO 与 ATE](../docs/experiments/m2dgr-gate/README.md) |
| NTNU Fyllingsdalen | `shuju/tunnel_lio.bag` | 此次飞行无公开轨迹真值 | [LIO 与触发同步](../docs/experiments/ntnu-tunnel/README.md) |
| Hawkins RC2 | `Long_Corridor_Rosbag/prepared/min_range_0.6m/livo.bag` | `Long_Corridor_Rosbag/ground_truth_path.csv` | [在线修正与地图](../docs/experiments/hawkins-online-mapping.md) |
| Hawkins 早期对照 | `Long_Corridor_Rosbag/prepared/min_range_2m/livo.bag` | 同一条 Hawkins 参考轨迹 | [历史实验](../docs/experiments/hawkins.md) |

Gate 和 NTNU 序列各自保留原始 `.bag`、适配项目的回放包及传感器标定。Hawkins 的两套输入使用不同的最小量程，配套的 `valid_mask.png` 和解码记录与各自的包放在一起。Hawkins 的原始标定位于 `Long_Corridor_Rosbag/calib/`，其中 `camera_intrinsics.yaml` 为 MEI 相机内参，`sensor_extrinsics.yaml` 为激光雷达、相机到 IMU 的外参。此工作区没有 Hawkins 原始采集包。

传感器运行参数在 [src/yh_livo/config/](../src/yh_livo/config/README.md)，数据准备与评分入口见 [scripts/](../scripts/README.md)。`data/ncd` 链接到 `scripts/ncd`，以兼容原有命令。数据文件在本地保存，仓库只跟踪此索引和兼容链接。
