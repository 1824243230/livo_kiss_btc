# M2DGR gate_01 夜间绕门测试

[上海交通大学 M2DGR 序列表](https://github.com/SJTU-ViSYS/M2DGR#dataset-sequences)中的 gate_01 采于 2021-07-31，时长约 172 秒。原始文件位于工作区 `dataset/gate/`。前端使用激光、惯性和彩色图像，不使用 GNSS、参考轨迹或回环优化。

## 复测

在已编译的工作区根目录运行。当前已生成 `gate_01_livo.bag`，只需运行以下命令。每次测试应使用新目录。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
mkdir -p logs
run="$(mktemp -d "$PWD/logs/m2dgr_gate.XXXXXX")"
roslaunch yh_livo m2dgr_gate.launch output_dir:="$run/mapping"
/usr/bin/python3 scripts/evaluate_m2dgr_gate.py "$run/mapping/raw_trajectory.tum" \
  --gt dataset/gate/gate_01.txt --out "$run/evaluation"
```

按[官方激光里程计评测方法](https://github.com/SJTU-ViSYS/M2DGR#evaluation)用 evo 复核。命令不启用尺度校正。后一个文件只规范了原始轨迹的空格，保持各列数据不变。

```bash
evo_ape tum dataset/gate/gate_01.txt "$run/evaluation/xsens_estimated.tum" -a -r trans_part --t_max_diff 0.01
evo_ape tum dataset/gate/gate_01.txt "$run/evaluation/handsfree_estimated.tum" -a -r trans_part --t_max_diff 0.01
```

## 文件与传感器

| 文件 | 说明 |
| --- | --- |
| `gate_01.bag` | 原始包，16,373,999,247 字节，包含全部设备。 |
| `gate_01.txt` | [官方 Xsens 真值](https://github.com/SJTU-ViSYS/M2DGR/blob/main/GT/gate_01.txt)，100 Hz，18,084 条 TUM 位姿。[室外位置采用 ECEF 坐标](https://github.com/SJTU-ViSYS/M2DGR/issues/13#issuecomment-1066538767)。 |
| `calib/calibration_results.txt` | [原始标定表](https://github.com/SJTU-ViSYS/M2DGR/blob/44acebee11a750768fee140bdcfce52209860f4b/calib/calibration_results.txt)，包括其他鱼眼相机、热红外、事件相机、IMU 和天线的公开参数。附原仓库许可证。 |
| [calibration.yaml](calibration.yaml) | 本次用到的内参、畸变、噪声、传感器到激光雷达的外参及文件校验值。 |
| `gate_01_livo.bag` | 仅包含表中三路传感器，按消息头时间排序，保留所有图像、IMU 和点。 |

| 输入 | 话题 | 数量 |
| --- | --- | ---: |
| Velodyne VLP-32C，32 线，10 Hz | `/velodyne_points` | 1,722 帧 |
| Handsfree A9，标称 150 Hz | `/handsfree/imu` | 24,545 条 |
| RealSense D435i RGB，640×480，标称 15 Hz | `/camera/color/image_raw/compressed` | 2,490 张 |

`src/yh_livo/config/m2dgr_gate.yaml` 为前端运行参数。相机采用[官方针孔模型及径向畸变](https://github.com/SJTU-ViSYS/M2DGR/blob/main/config/my_params_camera.yaml)。配置把原始外参分别求逆，得到激光到 Handsfree 和激光到彩色相机的变换。矩阵按行排列，平移单位为米。IMU 协方差按标称频率乘以噪声密度平方换算，以配合本项目乘以时间步长平方的传播公式。图像及 IMU 均沿用原始时间，不拟合时间偏移。图像最大间隔 0.806 秒，未插帧。

## 雷达时间预处理

原包的 `time` 是相对接近帧尾的消息头的秒数。81,813,988 个点中有 81,173,576 个偏移为负。项目预处理会过滤负值，因此启动文件默认读取派生包。转换脚本逐帧取最小偏移，将该偏移加到帧时间戳并从每个点的时间中减掉。整包核对的最大时间舍入误差为 4.23 ns 以内。

仅在派生包缺失时执行以下命令。需要另存时可传入 `--out 新路径.bag`，再用启动参数 `direct_bag_path` 指向该文件。

```bash
/usr/bin/python3 scripts/prepare_m2dgr_gate.py dataset/gate/gate_01.bag
/usr/bin/python3 scripts/test_m2dgr_gate.py -v
```

## 位置误差口径

算法输出 Handsfree IMU 位姿。[作者明确室外真值参考系为 Xsens](https://github.com/SJTU-ViSYS/M2DGR/issues/107#issuecomment-2556620464)，[两台 IMU 的相对旋转可按单位阵处理](https://github.com/SJTU-ViSYS/M2DGR/issues/62#issuecomment-1512758832)。评测脚本以官方 Xsens IMU 安装点为基准，按下式转换估计轨迹，原始估计和真值均保留。

```text
t_HX = [0.43160, 0.00014, 0.01130] m
p_WX(t) = p_WH(t) + R_WH(t) t_HX
```

主结果使用 Xsens 安装点。另保留直接将 Handsfree 轨迹与真值比较的结果，方便对照常见的原始 TUM 评测。车辆转弯时两点间的世界坐标偏移随姿态变化，单次全局平移无法消除这项差异。换算只使用固定安装标定和估计姿态。两个结果分别采用最近时间匹配、10 ms 阈值、零时间偏移和全程 SE(3) 刚体对齐，固定尺度为 1。

2026-12-26 本地回放覆盖 172.113 秒，全部 2,485 个输出位姿均匹配到真值，最大时间差 4.999 ms 以内。两种结果已用 evo 独立复核。

| 估计参考点 | 三维位置 RMSE | 中位数 | P95 | 最大值 |
| --- | ---: | ---: | ---: | ---: |
| Xsens IMU，按标定换算 | 0.2958 m | 0.2878 m | 0.4256 m | 0.4906 m |
| Handsfree IMU，直接比较 | 0.1353 m | 0.1170 m | 0.2420 m | 0.3820 m |

本次结果在工作区 `logs/gate_test_20261226/evaluation/`，包括 `summary.json`、`errors.csv`、`trajectory.png` 与两份 evo 报告。原始里程计轨迹位于 `logs/gate_test_20261226/mapping/raw_trajectory.tum`。
