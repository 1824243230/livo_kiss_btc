# Hawkins RC2 在线修正里程计与建图

在 [mapping_long_corridor.launch](../../src/yh_livo/launch/mapping_long_corridor.launch) 中设置 `corridor_mapping:=true` 即可启动。默认关闭，关闭时[历史对照实验](hawkins-corridor-pose.md)仍可复跑。此模式适用于重力对齐、200 Hz IMU、单次联合更新的 LIVO。不能与纯 LIO、固定地图定位、回环、BA、IMU 高频外推、局部平面或残差点云、旧版彩色 PCD 保存混用。

## 运行

下面从仓库根目录运行，`input` 指向[本地 0.6 m 输入](../../data/README.md)。若从原包重新准备，按[解码步骤](hawkins.md)使用 `--images --min-range 0.6`，把 `input` 改为校正后的 `livo.bag` 和 `valid_mask.png` 所在目录。在线节点可订阅相同的三个话题。退出时用 Ctrl+C 正常关闭并等待 PCD 写完。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
input="$PWD/data/Long_Corridor_Rosbag/prepared/min_range_0.6m"
roslaunch yh_livo mapping_long_corridor.launch corridor_mapping:=true \
    image_valid_mask:="$input/valid_mask.png"
```

节点以 `camera_init` 为全局坐标系，发布 `/aft_mapped_to_init`、到 `aft_mapped` 的 TF、`/path`、`/corridor/pose` 和 `/cloud_registered`。点云是获准入图的去畸变激光采样点，含强度。全局地图按 `pcd_save/filter_size_pcd` 增量累积体素质心，默认 0.15 m。每次正常结束在 `output_dir` 生成 `corridor_map.pcd`。保留 `save_pcd:=false` 即可，它控制旧版彩色保存器。体素边长和定位误差分别测量。

## 复跑并验证

以下命令在隔离的 ROS master 上按消息头时间以 1 倍速发送三路传感器。输出路径需为全新目录。验证用的 `corridor_audit` 会额外保存全部入图点，内存和磁盘用量随点数增加，平时可关闭。

```bash
run="$(mktemp -d)/online"
/usr/bin/python3 -B src/yh_livo/tests/run_ros_test.py --timeout 440 -- \
    /usr/bin/python3 -B scripts/replay_corridor_online.py --bag "$input/livo.bag" \
    --sensor src/yh_livo/config/long_corridor.yaml --out "$run" \
    --arg corridor_mapping:=true --arg corridor_audit:=true
m="$run/mapping"
gt="$PWD/data/Long_Corridor_Rosbag/ground_truth_path.csv"
/usr/bin/python3 -B scripts/evaluate_hawkins.py --reference "$gt" \
    "$run/odom.tum" "$run/tf.tum"
/usr/bin/python3 -B scripts/evaluate_hawkins.py --reference "$gt" \
    "$m/raw_trajectory.tum" "$m/local_trajectory.tum"
/usr/bin/python3 -B scripts/evaluate_corridor_map.py --trajectory "$run/odom.tum" \
    --reference "$gt" --map "$m/corridor_raw.pcd" --frames "$m/corridor_frames.bin" \
    --downsampled "$m/corridor_map.pcd" --leaf 0.15 --output "$run/map.json"
/usr/bin/python3 -B scripts/hawkins_wall_check.py --phase 2 --bag "$input/livo.bag" \
    --reference "$gt" "$run/odom.tum" "$m/local_trajectory.tum" > "$run/wall.json"
```

[回放程序](../../scripts/replay_corridor_online.py)记录外部订阅的每条位姿和 TF，并比对发布记录、时间戳、坐标系、主轨迹和点云摘要。延迟从该帧所需三路数据计划齐备时刻算到订阅者接收，另存实际发送时刻的统计。检查 P95 小于 100 ms 且无持续积压。时间统计覆盖校正包的在线消费，原始数据预处理和关闭时的 PCD 序列化单独处理。已完成的采集可用 `--verify --out "$run"` 复核。

[地图评分](../../scripts/evaluate_corridor_map.py)按 1,366 个重叠真值时刻拟合一次 SE(3)，全程不调整尺度和时钟。对同一批 IMU 系回波分别用在线位姿和插值真值位姿投影。逐点配对误差保留所有角度误差及远处回波的影响。双向最近邻误差衡量表面距离和覆盖，可能低估沿墙方向的错位。程序还核查每帧坐标和最终体素质心。参考点云假设真值机体系与 IMU 系相同，共享测距、去畸变和选点误差。缺少独立测绘点云时，只能检验投影和地图一致性。

## 状态与地图如何保持一致

1. 局部滤波器在连续坐标系 O 中做 IMU 传播、激光匹配和视觉更新。局部体素平面、视觉锚点和 IMU 历史均留在 O 中，`local_trajectory.tum` 和 `observations.csv` 记录这一层。
2. [提交估计](../../src/yh_livo/src/mapper/LIVMapper.cpp)时，在同一次传感器版本检查和互斥锁内使用截至当帧的 IMU 与局部后验估计全局位姿。惯性时间常数默认 11 s，掠射噪声 0.015 m。对空间邻域中共享历史的观测，使用 `(1 + density)^(-3)` 降低新候选及其存储锚点的权重。历史独立诊断模式保留一次幂。这里没有引入未来帧、真值、离线平滑或独立的第二次 IMU 更新。
3. [全局状态](../../src/yh_livo/src/mapper/corridor_mapping.cpp)采用 `T_MO = T_MI · inverse(T_OI)`。位置、姿态、速度和重力在 M 系中表达，偏置与曝光不变。条件协方差按 `J P Jᵀ` 旋转全部相关块，姿态块随误差定义处理。该协方差以当帧变换为已知量，未包括变换本身的不确定性。速度是旋转后的物理速度，不含变换随时间的变化率。
4. 主轨迹 `raw_trajectory.tum`、TF 和地图共用这次提交。局部地图拒绝的帧不会写入全局地图。全局插入使用 `T_MI · T_IL · point_L`，历史点保留插入时的变换。校正或时间连续性丢失时停止该次建图，重新启动新会话。

参数使用本条走廊数据选择。复跑能验证实现和实时性，跨数据集泛化及实机精度仍需独立数据检验。

## 帧一致性与中断处理

新模式以图像消息头时间加标定偏移得到整数纳秒。主里程计、TF、路径、视觉位姿、入图点云、审计和 TUM 使用同一个时刻。滤波器内部仍使用秒单位的浮点数积分。回放以参数服务器中实际生效的开关决定是否订阅点云，新采集按整数纳秒严格核对，之前的采集保留原有时间容差。

- 提交前检查姿态、齐次变换、速度、偏置、重力与协方差。整帧坐标、强度和体素索引全部有效后才累加地图。未通过准入的位姿只保留空的审计帧。
- 发布主里程计、TF 和点云前再次检查 IMU 的连续性与当前帧的版本。检测到已建图会话时钟回跳、IMU 间断或直接读包失败时，节点以错误状态结束，不导出本次会话的最终 PCD。目录中可能已写入诊断轨迹和部分审计记录，排除输入问题后使用新输出目录重启。
- 开启审计后，验证器逐帧检查发布点云和未合并点云，再重算最终地图的体素质心。关闭审计时仍验证主轨迹与修正轨迹一致，并检查 PCD 是否有效。

## 2026-12-25 实测

基于 `f4753a0` 的本地改动。使用同一份 0.6 m 解码包，1 倍速发送 2,800 张图像、55,957 条 IMU 和 2,777 帧激光。2,756 个主位姿和 TF 完整匹配。两帧初始化位姿未入图，在线发布的 2,754 帧点云共 1,588,943 个点。逐帧核对后重新计算 230,269 个体素质心，与输出 PCD 的 float32 坐标完全一致。

| 轨迹 | 位置 RMSE | P95 | 最大误差 |
| --- | ---: | ---: | ---: |
| 本次局部前端 | 1.4015 m | 2.8668 m | 3.1494 m |
| 原独立走廊修正，10 s | 0.2514 m | 0.4000 m | 0.8526 m |
| 本次主里程计和 TF，11 s | 0.1730 m | 0.2855 m | 0.4926 m |

首次回放中，主里程计和点云的 P95 延迟分别为 17.28 和 18.05 ms，无持续积压。1 帧主里程计超过 100 ms，最大 155.29 ms。关闭审计直接读包复跑，主轨迹、局部轨迹和体素地图与实时结果逐字节一致。关闭修正建图并用历史参数复跑，原主轨迹、航向轨迹、独立走廊轨迹和局部观测日志与基线逐字节一致。

修复时间戳和异常中断处理后，使用相同输入再次按 1 倍速回放。主里程计、TF、路径和视觉位姿的 2,756 个发布时刻与图像时钟逐帧相同。与首次回放相比，主里程计时钟最大偏差由 119 ns 降至 0 ns。主轨迹的坐标和姿态未变，未合并点云和体素 PCD 逐字节相同。复测主里程计和点云的 P95 延迟分别为 23.78 和 23.81 ms，最大为 40.94 和 40.25 ms。两次测试均未出现持续积压。

相对同一批回波的真值位姿投影，体素地图到参考和反向最近邻 RMSE 分别为 0.1125 m、0.1287 m。全量回波逐点配对 RMSE 为 0.2480 m，超过 0.20 m，10 m 内为 0.1935 m。端墙检查使用每三点中的第三个回波，假定连续观测同一静止端面。在 10 s 多线束窗口内，位移弦长减墙距变化量的中位数为去程 −0.919 m、返程 −1.127 m，参考轨迹对应为 −1.017 m、−0.918 m。需继续检查平面关联、标定和参考轨迹的一致性。此结果不能作为全场景 20 cm 绝对测绘精度的保证。
