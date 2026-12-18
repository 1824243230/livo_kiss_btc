# Hawkins Long Corridor

请按照[根目录 README](../../README.md) 在仓库根目录构建工作区并加载 ROS 环境。下方复跑文档中的命令以仓库根目录为工作目录。

**正式批次的四组冷启动均未通过。** 全局精度门槛为 0.5 m、5°，同时要求连续跟踪。静止起点发布的 279 帧全部超限，三个运动起点均未发布位姿。结果仅覆盖这次 Hawkins 采集。

## 数据准备与复跑

按[数据准备与回放说明](../../validation/hawkins_v2/README.md)准备转换后的 VLP-16、IMU 和校正后的 10 Hz 相机数据。原始 Velodyne 包不能直接传给建图节点。历史批次的输入清单锁定了路径和摘要，复核旧记录前请核对[根目录 README](../../README.md)中的复现说明。

[启动文件](../../src/sa_livo/launch/hawkins_corridor.launch)默认在建图时开启回环。传入 `map_path` 后只执行固定地图定位。回程定位使用单独生成的去程先验地图及同名 `.yaml` 元数据。

## 结果与验收条件

- [离线建图与重定位报告](../../validation/hawkins_v2/degenerate_report.md)列出正式批次的评分、冷启动条件和各起点的失败原因。
- [后续漂移分析](../../validation/hawkins_drift/README.md)记录进一步排查的结果。
- [系统规格](../../openspec/specs)和[变更归档](../../openspec/changes/archive)保留相关需求与历史方案。
