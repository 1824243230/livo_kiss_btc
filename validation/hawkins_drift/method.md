# Hawkins C5 与 L6 复核说明

仅使用 Hawkins Long Corridor。对照组为 [confirmed](../hawkins_consensus/runs/confirmed/)。在线 B、传感器标定和评分程序保持一致。每轮在隔离环境中仅从封存的去程 LiDAR、IMU、相机和在线 B 原始记录重新执行 C5，复载地图并建立新索引。L6 按静止、155、205、239 秒四个冷启动分别执行 40 秒 1 倍速回放。真值只进入封存之后的评分与只读误差分析。

全局校准使用去程确定的单个刚体变换。全局平移与旋转要求为 0.5 m 和 5°，30 秒内开始至少 5 秒的连续正确跟踪，间隔不超过 0.5 秒，发布越界即失败。诊断使用三种独立口径。

- [局部运动](diagnosis/drift.py)只比较从查询锚点到同一扫描的相对变换，单独处理 LiDAR 和 IMU 的外参。两次查询必须同一起点、锚点、原始扫描 ID、时刻和标定。搜索阶段未输出比较的区间另做[阻塞匹配回调的实测](motion/README.md)。
- [四个阶段](stages.py)按在线首个获得提名的候选回查锚点和首次比较。每批次内部固定同一候选。候选方向、去畸变和地图变化后，两批次的查询位姿可能不同。预检失败也会记录拟合结果，未发布的位姿不计入成功跟踪。不同阶段和批次的世界位置误差不可直接相减分解。
- [全局与局部评价](compare.py)来自原评分程序。局部评分只用来诊断对冻结地图的贴合程度，不能替代全局验收。速度基准另有[同输入的匹配预取与法向并行](speed/README.md)和[同输入的近邻搜索与几何复验](speed/gicp/README.md)。两组输入不同。完整回放为单次实测，主机未隔离，回放期间有低优先级诊断、构建和测试任务，不能推断稳定的分位耗时。

## 回放与验证

仓库根目录执行。新建独立批次，禁止覆写已有封存结果。性能评分为 1 时仍执行审计。任何证据异常均应停止。

```bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
./build.sh --make-args -j3 -l18
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_HOME="$PWD/.ros"
export PYTHONPATH="$PWD/scripts:$PYTHONPATH"
v=validation/hawkins_v2
d=validation/hawkins_drift
sha256sum -c openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization/baseline.sha256
(cd build/sa_livo && ctest -j2 -V --output-on-failure)
for test in test_score_runs test_online_probe test_refined; do /usr/bin/python3 -B "$v/$test.py" -v; done
/usr/bin/python3 -B validation/degenerate_evidence/verify_multiline.py
out="$PWD/$d/runs/replay_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 -B "$v/run_refined.py" mapping "$out"
/usr/bin/python3 -B "$v/run_refined.py" localization "$out"
score=0
/usr/bin/python3 -B "$v/run_refined.py" score "$out" || score=$?
if [ "$score" -gt 1 ]; then exit "$score"; fi
/usr/bin/python3 -B "$v/run_refined.py" audit "$out"
prev="$PWD/validation/hawkins_consensus/runs/confirmed"
/usr/bin/python3 -B "$d/compare.py" "$prev" "$out"
/usr/bin/python3 -B "$d/stages.py" "$prev" "$out"
/usr/bin/python3 -B "$d/diagnosis/drift.py" "$out" --baseline "$prev"
/usr/bin/python3 -B validation/hawkins_consensus/recall/inspect_sealed.py "$out"
/usr/bin/python3 -B validation/hawkins_consensus/recall/measure.py "$out"
exit "$score"
```

## 过程中发现的退化

[首轮 main](main-compare.log)改善了 205 s 和 239 s 的局部运动，但 155 s 发生反向错误交接，首帧偏差约 28.79 m、178.08°。此组发布 114 帧全部超限。首轮用加速度包络和同起点阻塞探针复现了走廊轴向速度塌陷。

[第二轮 second](second-compare.log)抑制速度突变，155 s 没有再交接错误反向解。239 s 第一次查询的重力估计偏斜，导致持续低估位移，在[首次比较](diagnosis/second.log)时局部误差为 12.758 m。速度变化连续仍不足以证明轨迹正确。该轮也有静止组全局超限。

最终版基于扫描级位置不确定度推迟重力辅助，补偿惯性杆臂和初始速度，并复核全部起点。离线建图三次使用同一版本，按初始静止段加计模长标定后剩余的两维方向信息独立构造姿态和加计偏置先验。未加入航向真值、手工走廊方向或回程约束。两轮均记录 202 个起始静止样本、两个切向自由度，标准差 0.05993 m/s²。此先验只进入含先验的信息谱。
