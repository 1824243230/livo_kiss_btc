# RC2 长走廊独立位姿输出

本实验沿用 [Hawkins 单次 LIVO 建图](hawkins.md) 的相机、IMU 和 VLP-16 输入。使用 0.6 米解码下限和 0.6 米前端盲区。原始 LIVO 主输出和固定地图定位分别按既有标准评估。

本文描述 `corridor_mapping:=false` 的历史独立输出。需要主里程计、TF 和点云在同一坐标系时，请使用[在线修正建图](hawkins-online-mapping.md)。

## 运行

先按 Hawkins 文档准备 `livo.bag` 和同目录的 `valid_mask.png`，在仓库根目录加载环境。将 `input` 设为校正包所在目录。运行器在专用 ROS master 中采集，输出需在同一文件系统下的新目录中保存。

```bash
source devel/setup.bash
input="$PWD/outputs/hawkins_team/input"
batch=$(mktemp -d "$PWD/outputs/rc2_spatial_XXXXXXXX")
run="$batch/poses"
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -B \
  src/yh_livo/tests/run_ros_test.py --timeout 780 -- \
  /usr/bin/python3 -B scripts/run_hawkins_spatial.py "$run" --input "$input" --paced
/usr/bin/python3 -B scripts/evaluate_hawkins.py "$run"/*_trajectory.tum
```

去掉 `--paced` 可由节点直接读取校正包。加 `--tau 5` 可测试较保守的修正，加 `--grazing-noise 0.0025` 恢复原联合前端的掠射权重。默认运行器参数是 10 秒和 0.015 米。直接使用原启动文件时，新分支默认关闭。可显式传入以下参数启用。

```bash
roslaunch yh_livo mapping_long_corridor.launch \
  image_valid_mask:="$input/valid_mask.png" grazing_noise_m:=0.015 \
  corridor_tau_s:=10.0 record_observations:=true save_pcd:=false
```

## 输出和边界

- [在线算法](../../src/yh_livo/include/corridor_pose.h)从[主运动方向的惯性修正](../../src/yh_livo/include/inertial_offset.h)得到候选位姿，使用邻近历史位姿的局部刚体变换进行加权。只用截至当前输出时刻的观测，以现有航向修正分支为前提。两种纯 LIO 模式关闭此输出。
- `/corridor/pose` 为独立的 `geometry_msgs/PoseStamped`，坐标系名追加 `_corridor`。使用 `corridor_trajectory.tum` 评估。位姿修正不回写滤波器、地图、主里程计、TF 或回环，切勿混用坐标系。IMU 时钟或位姿不连续时检查该输出是否停止。
- [回放脚本](../../scripts/run_hawkins_spatial.py)会检查各路 2,756 个位姿的时间和覆盖，一倍速时也核对外部订阅值。结束后自动调用[离线平滑](../../src/yh_livo/tools/offline/refine_corridor.py)，使用同次回放的完整轨迹，写出 `offline_trajectory.tum`。不覆盖已有结果。
- 此次采集的全程 ATE RMSE 为原主输出 1.4820 米、调整掠射权重后的主输出 1.4015 米、10 秒在线 0.2514 米、离线 0.2279 米。5 秒在线为 0.7138 米。原评分程序用 1,366 个重叠参考时刻做一次固定尺度 SE(3) 对齐。参数在同一采集上选择，尚未达到 0.1 米。
- [端墙核查](../../scripts/hawkins_wall_check.py)使用每三点中的第三个回波。假设连续观测同一静止端面，去程 26 对多线束 10 秒窗的位移弦长减法向墙距变化，中位数为参考 −1.017 米、10 秒在线 −0.742 米、5 秒在线 −0.143 米。低 ATE 方案存在测距不一致，平面关联和标定也可能影响诊断。实机使用前应做独立验证。

```bash
/usr/bin/python3 -B scripts/hawkins_wall_check.py --phase 2 \
  --bag "$input/livo.bag" "$run"/{raw,corridor,offline}_trajectory.tum
```
