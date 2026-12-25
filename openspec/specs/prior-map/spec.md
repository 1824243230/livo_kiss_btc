# 固定地图文件与加载

## Purpose

约定建图与定位之间交换的 PCD 和 YAML 格式，以及定位会话对先验点云和体素地图的使用方式。

实现与场景依据见 [地图导出](../../../src/yh_livo/src/mapper/LIVMapper.cpp)、[元数据生成与地图发布](../../../src/yh_livo/src/mapper/LIVMapperLocalization.cpp)、[先验地图读取](../../../src/yh_livo/src/localization/localization_map.cpp)、[体素地图](../../../src/yh_livo/src/frontend/voxel_map.cpp) 和 [元数据、外参与地图不变性测试](../../../src/yh_livo/tests/relocalization_pipeline_test.cpp)。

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

### Requirement: 离线地图整体验收与冻结

离线建图 SHALL 在新目录中同时核验轨迹、点云、重力、标定、地图版本、来源与覆盖信息。只有证据完整、内容一致且几何可用的版本可作为候选固定地图，质量验收另行报告。

#### Scenario: 中断不替换旧地图

- **WHEN** 构建正常版本，随后模拟求解失败、空点云或写入期间中断
- **THEN** 正常版本能从独立进程按记录的摘要加载。失败批次没有可选取的完成版本，旧地图和全部旧结果摘要保持不变。

### Requirement: 固定地图可选附属数据

定位 SHALL 以只读方式使用与地图绑定的几何、覆盖和视觉索引，保留原有点云与元数据接口。

#### Scenario: 旧地图与错绑索引

- **WHEN** 加载仅包含点云和元数据的旧地图、具有匹配索引的新地图及篡改或错配的显式索引
- **THEN** 旧地图可走几何路径。新地图只读取核验通过的附属数据，显式索引错配时停止本次加载并说明原因。跟踪与恢复前后地图和索引摘要相同。

### Requirement: 去程可见性和多视角地标的可追溯加载

系统 SHALL 允许从已核验的去程记录及其对应的冻结轨迹派生可选只读证据。证据区分已观测自由空间、实体和未知区域，保留地标支持视角及独立来源。旧地图无需新增文件仍能按原模式使用。

#### Scenario: 附属证据错配或缺失

- **WHEN** 分别加载仅有旧地图、同源附属数据、被篡改的数据和使用另一份轨迹、时钟或标定导出的同名数据
- **THEN** 旧模式不变。显式请求的证据缺失或错配时在定位前报错。正确加载的地图和附属数据在恢复前后摘要不变。

#### Scenario: 射线遮挡与重复视角

- **WHEN** 同一表面由多个去程视角观测，含重复点、遮挡后的空间和未观测区域
- **THEN** 可追溯有效射线起止、有效距离和地标视角，重复来源只计一次。遮挡后方及无覆盖区域保持未知，不作为冲突。
