# 搜索期间的局部运动诊断

[drift.py](drift.py) 只分析已评分封存批次的 comparison 时刻。这里用查询锚点和当前扫描结束时刻之间的**相对运动**衡量局部里程计，计算不包含冻结地图或检索候选。取传感器外参 T_imu_lidar，先把两次参考位姿均转换为 LiDAR 位姿，再用前者的逆左乘后者。平移误差按初始 LiDAR 坐标系分量给出，角误差按估计增量与参考增量逆的乘积取旋转向量。X 轴不一定等于走廊轴，rz 是旋转向量的 z 分量。原有全局验收仍以正式评分器为准。

新旧版本的比较只取起点、锚点时间、原始扫描 ID、扫描结束时间以及外参完全相同的样本。异步调度改变采样时段或提前结束时，全部样本 RMSE 之间的差异不一定是里程计改进。两批比较时刻没有交集时不能直接比较。首个比较时刻之前的逐帧运动没有记录，不能据此反推具体哪一帧开始失准。

旧版 [分量统计](old.log) 和 [原始分量](old.csv) 给出 205 s 起点的 176 个时刻，局部运动平移 RMSE 为 1.728 m，角度 RMSE 为 2.191°。首次比较时局部运动误差 1.927 m，X、Y、Z 分量为 +1.915、+0.214、+0.014 m。到首次提名时，X 分量为 +0.520 m，Y 分量已增至 +1.404 m。155 s 第 5 次查询首次比较时 X 分量为 −8.183 m。两次旧批次的 205 s 共同样本为 132 帧，局部运动 RMSE 一致。

[gyro.py](gyro.py) 直接从传感器回放文件提取 IMU，使用扫描时刻插值和区间中点积分陀螺仪数据。此交叉检查不读真值，未估计硬件偏置，差异不能单独归因于任一传感器。[旧批次结果](gyro.log)中，205 s 首次比较时 GICP 相对姿态与原始陀螺积分的旋转差 z 分量约 1.26°，26.24 s 时约 2.38°。

在项目根目录加载 ROS 和 Python 环境后执行以下命令。输出 CSV 使用独占创建模式，应使用新路径。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export PYTHONPATH="$PWD/scripts:$PYTHONPATH" OPENBLAS_NUM_THREADS=1
d=validation/hawkins_drift/diagnosis
old=validation/hawkins_consensus/runs/confirmed
/usr/bin/python3 -B "$d/drift.py" "$old" --baseline validation/hawkins_consensus/runs/final
/usr/bin/python3 -B "$d/gyro.py" "$old"
```

[acceleration.py](acceleration.py) 仅使用局部运动诊断流与原始 IMU，不读取真值。将 LiDAR 位置转换到 IMU 中心，以相邻区间割线速度差除以两中点时间间隔，比较连续两区间 IMU 采样的最大比力模长加上 9.81 m/s²。若时间同步、姿态、IMU 和位移均准确，这一差分加速度是实际加速度的非负加权平均。采样包络仅供检查离散轨迹的一致性，不能作为采样间的严格证明或直接用于修改验收门限。

[基线](acceleration.log)显示，205 s 诊断流中 21/288 个区间对超出这个宽松包络，1.332 s 时位置差分加速度达 113.66 m/s²，包络为 23.54 m/s²。155 s 诊断流有 49/267 个区间对超出。使用相同探针格式的文件可按以下命令复核。

```bash
/usr/bin/python3 -B "$d/acceleration.py" "$d"/../motion/baseline-*.dat
```
