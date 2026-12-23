# Hawkins 固定地图消歧的试验方法

本次只改变既有多假设方向复核和异步确认流程，默认启动参数仍关闭这些实验开关。未改变 BTC、KISS-Matcher 粗配准、small_gicp 的重叠率或可观测性门限。C5 地图继续使用同一封存的去程 LiDAR、IMU、相机数据。两轮均重新构建地图索引，回放结束后评分才读取真值。此数据已多次用于开发检查，不能推断通用性能。

## 证据与决策

- 同一查询、连续局部运动、同一组候选内，比较相同的留出远距回波。只缓存计数和运动，最多 256 次观测，且受原查询超时约束。候选扩展、会话改变、失效会撤销旧比较资格。视觉每帧缓存按同一图像、模型、会话、时间和位姿复用，重新验证多视图投票，保留可靠冲突。
- 强支持仍需至少 6 个独立单元、3 个扇区、非单平面和不低于 75% 的已知支持率。两次支持要满足视差或原地深度条件。分别排除虚拟反向与每个异地竞争解。反证需要同一扫描中本方有至少 6 个支持且多于冲突，另一方至少 6 个冲突、支持率不超过 40%，双方支持率差至少 25 个百分点。每对需重复独立反证。未解决的新反证阻止提名，重复反证使旧排除失效。未知不参与计数。当前无支持、总支持不占优或存在多个胜出者时不提名。
- `nominee` 为方向复核给出的唯一候选。异步模式中，先在当前近场扫描上进行一次 GICP 预检，要求实测位姿和反推的原查询锚点均一致。没通过则保留竞争解直到原截止时间。只有 `winner` 可以进入两帧全新独立扫描的终验。预检的拟合值不改变候选也不参与两帧计数。
- 如异步终验在原扫描边界完成，可在出队前交接。时钟回退、超时、版本变化、传感器断流或 IMU 边界超前均不可交接。原本的传播上限 0.20 m 和 3° 不变。恢复观察期后才允许发布。

## 复核命令

在项目根目录加载与项目一致的 ROS 环境，执行以下命令。

```bash
source /opt/ros/noetic/setup.bash
./build.sh --make-args -j3 -l18
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export ROS_HOME="$PWD/.ros" ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost
export PYTHONPATH="$PWD/scripts:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4
d=validation/hawkins_consensus
v=validation/hawkins_v2
batch="$PWD/$d/runs/confirmed"
(cd build/yh_livo && ctest -j2 -V --output-on-failure)
for name in test_score_runs test_online_probe test_refined
do
  /usr/bin/python3 -B "$v/$name.py" -v
done
/usr/bin/python3 -B "$v/run_refined.py" audit "$batch"
/usr/bin/python3 -B "$d/recall/inspect_sealed.py" "$batch"
/usr/bin/python3 -B "$d/recall/measure.py" "$batch"
```

audit 复算并核对完整性，性能结论单独读取 `results.json`。要新建批次，使用空路径执行原方案的 mapping、localization、score、audit 四个子命令。score 返回 1 代表性能未过，仍需执行 audit。历史探索轮保留在 `runs/final`，目录名来自第一次批次生成。其二进制摘要与当前版本不同，请用 [当时的审计记录](audit-pilot.log) 和 [探索轮诊断](recall/pilot-report.log) 核实。
