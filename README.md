# LIVO · KISS-Matcher · BTC

ROS 1 Noetic 多传感器里程计、回环建图和固定地图重定位工作区。SA-LIVO 融合激光雷达、IMU 和相机，BTC 检索候选地点，KISS-Matcher 做全局粗配准，small_gicp 精配准后再用独立扫描复核。

[数据集与传感器配置](src/yh_livo/config/README.md) · [开发指南](docs/development.md) · [主包源码](src/yh_livo/src/) · [实验与结果索引](validation/README.md) · [系统规格](openspec/specs/)

## 前端设计

| 环节 | 实现思路 | 源码 |
| --- | --- | --- |
| 运动补偿 | 按 IMU 读数积分得到运动轨迹，结合雷达与 IMU 的外参，逐点补偿采集时刻与更新时刻之间的旋转和平移。 | [IMU_Processing.cpp](src/yh_livo/src/frontend/IMU_Processing.cpp) |
| 采样策略 | 默认使用体素内点的质心。开启 `closest_to_center_en` 后，可保留距体素中心最近的真实回波及其原始字段。 | [scan_voxel_grid.h](src/yh_livo/include/scan_voxel_grid.h) |
| 数据关联 | 本格匹配失败后可按距离搜索最多 7 个邻格。首次位姿修正后，可对跨格、残差超限等受影响的点做一次选择性重关联。 | [voxel_map.cpp](src/yh_livo/src/frontend/voxel_map.cpp) |
| 初始化 | 用 IMU 样本估计重力方向。可选静止窗口同时估计陀螺仪偏置。建图初期几何约束不足时，使用临时地图提供匹配参考。 | [IMU 初始化](src/yh_livo/src/frontend/IMU_Processing.cpp) · [建图启动](src/yh_livo/src/mapper/LIVMapper.cpp) |

**退化恢复**采用独立雷达扫描交叉确认。Hilti 的 `robust_livo:=true` 配置保留质心采样，开启有序邻格搜索，关闭选择性重关联。入图受阻时，系统在 200 ms 内检查两组互不重叠的扫描，同时核对联合估计和雷达自身的方向约束。通过检查的当前切片仍需满足常规入图条件。具体配置和适用范围见 [Hilti 对照实验](docs/experiments/hilti.md)。

## 构建与测试

在仓库根目录执行。默认使用 GCC 9、系统 Python 3 和 Release 构建。需要 ROS Noetic、PCL、OpenCV、Eigen、Sophus 1.22.10、Ceres 2.1.0、small_gicp 和 KISS-Matcher 的依赖。Livox 硬件驱动需要 Livox SDK2，Velodyne 解码工具需要 velodyne_pointcloud。详见[构建脚本](scripts/build_ros1.sh)和[主包依赖](src/yh_livo/CMakeLists.txt)。脚本默认在 `.deps/install` 下查找 Sophus。

```bash
./build.sh
source /opt/ros/noetic/setup.bash
source devel/setup.bash
./test.sh
```

`./test.sh -N` 列出测试，`./test.sh -L frontend` 只运行前端回归。涉及 ROS 的集成测试会在本机启动临时 master。

## 选择实验

[6 个数据包的位置 RMSE 报告](validation/rmse_0f945fb/README.md)汇总了 Quad、Hilti、Hawkins 和 UZH 的 11 组建图结果，附[误差曲线](validation/rmse_0f945fb/rmse.png)和[评分表](validation/rmse_0f945fb/results.csv)。

| 任务 | 运行说明 | 关键入口 |
| --- | --- | --- |
| M2DGR gate_01 夜间 LIVO 与真值评测 | [时间换算、标定与 ATE](docs/experiments/m2dgr-gate/README.md) | [m2dgr_gate.launch](src/yh_livo/launch/m2dgr_gate.launch) |
| NTNU Fyllingsdalen 隧道 LIO | [原始包解码与轨迹检查](docs/experiments/ntnu-tunnel/README.md) | [ntnu_tunnel.launch](src/yh_livo/launch/ntnu_tunnel.launch) |
| Hilti exp18 走廊退化与入图连续性 | [参数和对照结果](docs/experiments/hilti.md) | [hilti_exp18.launch](src/yh_livo/launch/hilti_exp18.launch) |
| Batch-LIO 思路在联合前端的验证 | [Hilti 和 NCD 的精度、耗时与复跑步骤](validation/batch_frontend_20261223/README.md) | [配置](src/yh_livo/config/batch/) · [对照脚本](scripts/benchmark_batch_frontend.py) |
| NCD Quad-Easy 建图与 Medium 冷启动 | [快速入门](docs/experiments/ncd.md) · [验收方案](docs/experiments/ncd-protocol.md) | [ncd.launch](src/yh_livo/launch/ncd.launch) |
| Hawkins RC2 在线修正里程计和建图 | [运行与逐帧核查](docs/experiments/hawkins-online-mapping.md) | [mapping_long_corridor.launch](src/yh_livo/launch/mapping_long_corridor.launch) · `corridor_mapping:=true` |
| Hawkins 长走廊建图和重定位 | [数据准备与结论](docs/experiments/hawkins.md) | [hawkins_corridor.launch](src/yh_livo/launch/hawkins_corridor.launch) |

已有 Hilti exp18 数据时，可直接运行两组前端对照。脚本按原始时间戳读包，关闭回环并分别保存轨迹、观测、启动参数和日志。

```bash
OUTPUT_DIR="$PWD/outputs/hilti_$(date +%Y%m%d_%H%M%S)" \
  bash scripts/run_hilti_frontend.sh livo recommended robust
```

[14 次前端回放报告](validation/dataset_20261217_1057/README.md)记录了 Hilti 和 NCD 各组的精度与覆盖范围。在 Hilti 上，增强配置改善了退化段相对运动误差和入图连续性，全程位置 RMSE 由 7.148 cm 增至 7.380 cm。其他场景需单独验证。

## 工作区

| 目录 | 内容 |
| --- | --- |
| [src/yh_livo/](src/yh_livo/) | 主包的实现、公开头文件、ROS 消息、配置、启动文件和测试 |
| [src/](src/) 下其他包 | BTC、KISS-Matcher、Livox 驱动和视觉工具库 |
| [scripts/](scripts/README.md) | 构建、回放、数据检查和评分入口 |
| [docs/](docs/development.md) · [openspec/](openspec/) | 开发指南、[参考论文](docs/papers/DALIO.pdf)、实验方法、系统规格和变更归档 |
| [data/](data/README.md) | 原始数据、预处理后的回放输入、真值与标定 |
| `logs/` · `outputs/` · `src/yh_livo/Log/` | 本地实验批次、指定输出和节点共享调试文件。轨迹、地图和评分跟随各批次保存 |
| `.deps/` · `build/` · `devel/` | 本地依赖、当前工作区的构建目录与 ROS 运行环境 |
| [validation/](validation/README.md) | 按实验批次保留的报告、验证脚本和证据清单 |

## 复现实验所需文件

仓库包含源码、配置、测试、输入清单和报告。原始及转换后的 ROS bag、生成的地图与索引、完整回放记录和本地构建依赖需单独准备。实验文档中的历史数据路径对应原工作区。

Hawkins 历史批次的输入清单锁定了文件摘要和绝对路径 `/home/hyh/salivov1`。在其他路径运行 `test_degenerate_input_boundary` 会触发路径校验。复核该批次时请按原路径恢复输入。缺少旧回放结果时，`test_original_scores_preserved` 会跳过。
