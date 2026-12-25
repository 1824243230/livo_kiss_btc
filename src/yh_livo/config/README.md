# 本地数据集与传感器配置

从工作区根目录运行 `source devel/setup.bash`。下表中的目录均相对于 `dataset/`。每个启动文件会把对应的传感器参数加载到 `/laserMapping`。

| 数据目录 | 建图入口及选项 | 传感器配置 | 相机内参 |
| --- | --- | --- | --- |
| `Hilti-2021/UZH_Tracking_Area_Run_2` | [hilti_uzh.launch](../launch/hilti_uzh.launch) | [Ouster 64 线](hilti_2021.yaml)，`livox:=true` 切换至 [Livox](hilti_2021_livox.yaml) | [cam0](camera_hilti_2021.yaml)，1440×1080，10 Hz |
| `Hilti-2021_exp18_corridor_lower_gallery_2` | [hilti_exp18.launch](../launch/hilti_exp18.launch) 加 `robust_livo:=true` | [Phasma25、PandarXT-32](hilti_2022.yaml) | [cam0](camera_hilti_2022.yaml)，720×540，40 Hz |
| `Hilti-2022` 中的 exp07 | [hilti_exp07.launch](../launch/hilti_exp07.launch) | [Phasma25](hilti_2022.yaml)，`camera:=cam2` 切换至 [cam2 外参](hilti_2022_cam2.yaml) | [cam0](camera_hilti_2022.yaml) 或 [cam2](camera_hilti_2022_cam2.yaml)，720×540，40 Hz |
| `2021-07-01-10-37-38-quad-easy` 和 `2021-07-01-11-31-35_0-quad-medium` | [ncd.launch](../launch/ncd.launch) | [Ouster OS0-128、AlphaSense](ncd.yaml) | [cam3](camera_ncd_cam3.yaml)，720×540，30 Hz 压缩图像 |
| `Long_Corridor_Rosbag` | [mapping_long_corridor.launch](../launch/mapping_long_corridor.launch) | [VLP-16、Epson IMU](long_corridor.yaml) | MEI 校正为 640×480 针孔图像，24 Hz 采样至 10 Hz |
| `shuju/tunnel_lio.bag` | [ntnu_tunnel.launch](../launch/ntnu_tunnel.launch) | [Ouster OS0-128、VectorNav VN100](ntnu_tunnel.yaml) | 无相机，使用 LIO |
| `gate/gate_01_livo.bag` | [m2dgr_gate.launch](../launch/m2dgr_gate.launch) | [VLP-32C、Handsfree A9](m2dgr_gate.yaml) | RealSense D435i 彩色针孔，640×480，15 Hz |

## 直接回放

前五个 bag 可直接读取。运行时传入绝对路径，例如以下 UZH 序列。

```bash
source devel/setup.bash
roslaunch yh_livo hilti_uzh.launch \
  direct_bag_path:="$PWD/dataset/Hilti-2021/UZH_Tracking_Area_Run_2/UZH_Tracking_Area_Run_2.bag" \
  use_rviz:=true
```

Hawkins 的原始包保存了 Velodyne 数据包和鱼眼图像。请按[解码与校正说明](../../../docs/experiments/hawkins.md)使用 `--images` 解码，再传入与 `valid_mask.png` 同目录的 `livo.bag`。归一化过程采用消息头时间。

NTNU Fyllingsdalen 使用 [隧道数据说明](../../../docs/experiments/ntnu-tunnel/README.md)中的 `tunnel_lio.bag`。原始 `tunnel.bag` 中的 `/radar/cloud` 是毫米波雷达，激光原始包需要先解码。该序列未公开轨迹真值。

M2DGR gate_01 的雷达点时间从接近帧尾的位置起算。先按[预处理和评测说明](../../../docs/experiments/m2dgr-gate/README.md)换算到帧首。启动文件默认读取派生包。评测时使用官方安装外参将 Handsfree 的估计位姿换算到 Xsens 参考点。

## 标定约定

- `extrinsic_R/T` 表示雷达到 IMU 的变换，`Rcl/Pcl` 表示雷达到相机的变换。平移单位为米，图像时移以秒加到消息头时间上。
- UZH 使用 `/alphasense/imu`。Ouster 点云的坐标系是 `os_sensor`，外参包含其在 `os_lidar` 下的 −36 mm 轴向平移。Livox 和 Ouster 共用同一相机与 IMU，按启动参数选用其中一个雷达。
- exp18 文件夹内的 `calibration.yaml` 标注 Phasma25，与 exp07 相同。exp18 入口保留原来的默认 LIO 对照模式。exp07 的独立 cam2 文件内部使用 `cam0` 键，按 `rostopic` 绑定物理相机。
- 两个 Quad 包旁的 Kalibr 报告对应物理 cam3，时移为 +1.7733 ms。雷达到 IMU 的变换沿用项目已有的 Collection 1 标定。`camera:=cam0` 使用此前的对照配置。
- 目录中的 Avia、MARS 和 Oxford Spires 等其他配置供各自数据集使用。

可用 `roslaunch --dump-params yh_livo hilti_exp07.launch camera:=cam2` 查看合并后的配置。`./test.sh -R 'dataset_calibration|long_corridor_config'` 会检查启动参数，并使用本地可用的标定文件核对变换。
