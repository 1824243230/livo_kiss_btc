# 固定地图文件与加载

## Purpose

约定建图与定位之间交换的 PCD 和 YAML 格式，以及定位会话对先验点云和体素地图的使用方式。

实现与场景依据见 [地图导出](../../../src/sa_livo/src/LIVMapper.cpp)、[元数据生成与地图发布](../../../src/sa_livo/src/LIVMapperLocalization.cpp)、[先验地图读取](../../../src/sa_livo/src/localization_map.cpp)、[体素地图](../../../src/sa_livo/src/voxel_map.cpp) 和 [元数据、外参与地图不变性测试](../../../src/sa_livo/tests/relocalization_pipeline_test.cpp)。

## Requirements

### Requirement: 地图文件与元数据配对

固定地图定位 SHALL 接收 PCD 和 YAML 两个输入。`localization.launch` 的 `metadata_path` 默认取完整 `map_path` 加 `.yaml`。

#### Scenario: 从回环建图导出定位地图
- **WHEN** 后端正常结束，`optimized_map.pcd` 已存在，IMU 已初始化且估计重力有限、模长与 `imu/gravity_norm`（默认 9.81 m/s²）的偏差不超过 0.5 m/s²
- **THEN** 节点写入 `optimized_map.pcd.yaml`，记录单位 `m`、配置的地图坐标系和标定标识、地图版本以及当前世界坐标系的三分量重力。

### Requirement: 加载时核对点格式、坐标系与标定

加载器 SHALL 接受小端 PCD 中各有一个分量的浮点 x/y/z 字段，每个坐标可为 FLOAT32 或 FLOAT64。元数据须包含 `units`、`frame_id`、`version`、`calibration_id` 和 `gravity`。

#### Scenario: 标定或单位不匹配
- **WHEN** 地图单位不是 `m`，或 `frame_id`、`calibration_id` 与本次定位配置不一致
- **THEN** 节点在启动阶段拒绝该地图。同样会被拒绝的元数据包括空版本号，以及非三分量、非有限或模长与 9.81 m/s² 相差超过 0.5 m/s² 的重力。

#### Scenario: 准备搜索地图
- **WHEN** 点格式和元数据有效
- **THEN** 加载器剔除非有限点并按 `fine_resolution` 下采样。剩余点少于 `min_query_points` 时拒绝地图。小地图使用一个搜索块，大地图按配置生成有重叠的搜索块并准备特征索引。

### Requirement: 定位会话只读使用先验地图

定位节点 SHALL 将加载后的点云作为固定地图，使用配置的地图坐标系锁存发布 `/localization/prior_map`（`sensor_msgs/PointCloud2`）。

#### Scenario: 恢复位姿后继续跟踪
- **WHEN** 定位恢复成功并持续处理新的扫描
- **THEN** 新扫描可用于与先验地图匹配，固定体素地图跳过常规点插入和滑窗移除。恢复时重置的是跟踪状态，先验地图继续用于后续定位。
