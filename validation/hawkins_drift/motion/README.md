# 搜索期间局部运动的配对检查

在每个起点固定相同的首帧和原始扫描序列。先抽取雷达和 IMU，屏蔽全图匹配返回，只运行 RelocalizationManager 的局部运动分支。配置使用移动查询、多假设和方向验证，未读取真值。测试用的空闲索引不参与局部配准。保留每帧的局部位姿、速度和重力状态。初始版本的 liblocalization.so 与上一批次 [confirmed 的程序清单](../../hawkins_consensus/final-runtime.sha256) 对应，SHA-256 以 40a0a079 开头。

封存流后，用独立评分脚本按查询起始时刻和相对秒数读取相同的参考刚体运动，使用相同的 IMU 到 LiDAR 外参。[评分脚本](score_stream.py)和[输出](robust_scored.log)分别给出多种时间跨度的平移和旋转 RMSE。探针会持续搜索到指定的最后一帧，不触发横墙换锚、消歧或交接。因此这些误差不代表实际的全局定位结果。

| 起点 | 共同区间 s | 比较帧数，不含首帧 | 平移 RMSE 旧 → 新 m | 旋转 RMSE 旧 → 新 ° |
|---|---:|---:|---:|---:|
| 155 s | 6.152 | 61 | 4.7859 → 0.1254 | 1.0379 → 0.9667 |
| 205 s | 29.146 | 289 | 1.7100 → 0.6056 | 1.7850 → 1.5912 |
| 239 s | 16.349 | 162 | 1.8962 → 0.8249 | 0.9763 → 1.0514 |

155 s 旧程序的第一次尝试在第 62 帧后中断。将最长共同区间限制在 6.152 s。未将旧程序第 5 次重查后的比较用于首帧对照。新程序持续处理了 260 帧，26.113 s 内 RMSE 为 0.7318 m。239 s 的平移改善伴随小幅角度退化。上表使用隔离编译的 robust 探针，release 使用本次 ROS 正式构建的动态库，三段流逐元素最大绝对差不超过 1.0e−13。[加速度检查](release_check.log)使用相邻帧的速度变化、原始比力、重力模长与杆臂估计的宽松上界，只筛查明显不合物理的运动。即使没有超界，缓慢的偏差仍会积累。

## 实现和回归

1. 首次成功配准后，将相对速度分别转到两帧坐标系，按每点相对帧尾的时间重新补偿平移，重新配准，确认两帧近场裁剪都满足点数下限。旧实现的[直线和脉冲测试](red.log)会失败。
2. 通过 IMU 传播角运动，将体素量化和地图噪声作为扫描级观测噪声下限。对位置与速度使用同一位移创新的 α–β 更新，避免连续差分将瞬时配准错误放大到下一帧。重力可信后加入比力增量，基于位置和加速度方差选择响应时间。用柯西权重降低异常创新对速度的影响。未可信阶段使用一倍位置标准差，可信后使用两倍创新标准差。前一版本在[连续两帧扰动](observer_red.log)时仍会失败。
3. 在实际积分边界内插角速度，即使重力未确定也补偿两端杆臂速度差。按拟合时刻消除已经计入重力的角方差。[杆臂与交替扫描间隔](angular-red.log)、[重力未就绪时的干扰](lever-red.log)复现了前版的偏差。
4. 对整帧共同位姿误差保留三轴方差下限，避免使用同一扫描的大量回波过早锁定重力。只用未使用重力辅助的局部位置继续拟合，可信后冻结。原横墙测试假设启动后约一秒重力立即可信，[旧断言](../ctest-early-tilt.log)和此条件冲突。新测试要求此时仍未就绪，两帧横墙也不准换锚。在原有 16 帧上限内必须转为可信，随后仍逐项检查瞬时、持续、已知、无关和重试次数耗尽的情况。

## 复核

在仓库根目录加载 ROS 和本工作区的环境变量，使用现有封存数据。命令不会重新运行正式回放。

```bash
d=validation/hawkins_drift
for name in sealed obs robust release; do sha256sum -c "$d/motion/$name.sha256" || exit 1; done
/usr/bin/python3 -B "$d/motion/score_stream.py" "$d/runs/main" --final
/usr/bin/python3 -B "$d/diagnosis/acceleration.py" "$d"/motion/release-{155,205,239}.dat
devel/lib/sa_livo/relocalization_lifecycle_test --case SearchMotionContinuity
devel/lib/sa_livo/relocalization_lifecycle_test --case FreshTransverseWall
```

[extract.py](extract.py) 生成原始流。[probe.cpp](probe.cpp) 与 build.py 可编译当前生产库对应的探针。每次重新编译旧版对照需使用同版头文件和动态库，以免类布局不同。三个输入使用的参数如下，新的输出请另存。

```bash
m=validation/hawkins_drift/motion
/usr/bin/python3 -B "$m/build.py" "$m/probe.cpp" rerun+probe
"$m/rerun" "$m/155.bin" 1517157374.9073522 260 > "$m/rerun-155.dat"
"$m/rerun" "$m/205.bin" 1517157424.9099989 290 > "$m/rerun-205.dat"
"$m/rerun" "$m/239.bin" 1517157458.9056082 163 > "$m/rerun-239.dat"
```
