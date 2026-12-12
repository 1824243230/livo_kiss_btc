# LIVO · KISS-Matcher · BTC

ROS 1 工作区，使用 LiDAR、IMU 和相机进行实时里程计估计。去程结束后可离线优化并冻结先验地图。回环检测使用 BTC，固定地图重定位使用 KISS-Matcher 粗配准和 small_gicp 精配准。

## 构建

构建脚本默认使用 ROS Noetic、GCC 9 和 Python 3。请先安装 ROS 依赖、Livox SDK2、PCL、OpenCV、Eigen、Sophus 1.22.10、Ceres 2.1.0、small_gicp 和 KISS-Matcher 的依赖。详见[构建脚本](scripts/build_ros1.sh)和[主包依赖](src/sa_livo/CMakeLists.txt)。脚本默认在工作区的 `.deps/install` 下查找 Sophus。

```bash
./build.sh
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

## Hawkins Long Corridor

- [启动文件](src/sa_livo/launch/hawkins_corridor.launch)和[数据准备与回放说明](validation/hawkins_v2/README.md)
- [离线建图与重定位报告](validation/hawkins_v2/degenerate_report.md)和[后续漂移分析](validation/hawkins_drift/README.md)
- [系统规格](openspec/specs)和[变更归档](openspec/changes/archive)

正式批次在 0.5 m、5° 的全局精度和连续跟踪要求下，四组冷启动均未通过。结果仅覆盖这次 Hawkins 采集。

## 复现实验所需文件

仓库包含源码、配置、测试、输入清单和报告。原始及转换后的 ROS bag、生成的地图与索引、完整回放记录和本地构建依赖需单独准备。实验文档中的数据路径对应原工作区。

历史批次的输入清单锁定了文件摘要和绝对路径 `/home/hyh/salivov1`。在其他路径运行 `test_degenerate_input_boundary` 会触发路径校验。复核该批次时请按原路径恢复输入。缺少旧回放结果时，`test_original_scores_preserved` 会跳过。
