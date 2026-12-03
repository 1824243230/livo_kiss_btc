# 前端里程计与体素建图

## Purpose

根据同步观测估计 IMU 机体位姿，维护建图会话的体素地图，并向 ROS 和评估文件输出带时间戳的结果。

实现与场景依据见 [节点主循环及发布逻辑](../../../src/sa_livo/src/LIVMapper.cpp)、[惯性传播](../../../src/sa_livo/src/IMU_Processing.cpp)、[视觉观测](../../../src/sa_livo/src/sa_vio.cpp)、[信息融合](../../../src/sa_livo/src/saif.cpp)、[前端评估输出](../../../src/sa_livo/src/LIVMapperLoop.cpp) 和 [估计结果测试](../../../src/sa_livo/tests/estimation_result_test.cpp)。

## Requirements

### Requirement: 按传感器配置更新位姿

前端 SHALL 在雷达和 IMU 启用、图像关闭时按扫描执行 LIO 更新。在 SA-LIVO 单次联合更新模式中，前端 SHALL 对配对的 LIO/VIO 事件先作惯性传播和点云去畸变，再使用同一时刻的雷达与视觉观测更新一次位姿。

#### Scenario: 视觉信息不足
- **WHEN** 联合更新的视觉质量权重为零，雷达观测和惯性传播均可用
- **THEN** SAIF 融合的观测信息由雷达贡献。视觉权重非零时，视觉信息矩阵和向量均按该权重加入，并按联合信息矩阵各特征方向的权重进行衰减。

#### Scenario: 配对前的传播未完成
- **WHEN** 当前惯性事件仍在初始化，或其传播已被拒绝
- **THEN** 主循环跳过该事件的观测更新，等待新的同步事件。

#### Scenario: 仅启用雷达
- **WHEN** 图像和 IMU 均关闭、雷达启用且有可用扫描
- **THEN** 同步器按扫描组成 LO 事件，前端走无 IMU 的传播分支和雷达估计入口。

### Requirement: 估计提交与地图插入

前端 SHALL 在提交估计时核对状态有限性、旋转有效性和惯性传播连续性，并按地图插入条件更新体素。

#### Scenario: 计算期间传播已被撤销
- **WHEN** 观测更新完成时，事件所属的传播版本已过期
- **THEN** 节点放弃这次提交并恢复传播状态，本次观测结果不进入后续里程计发布。

#### Scenario: 退化保护阻止插入
- **WHEN** 当前更新设置了 `map_update_blocked_`
- **THEN** 前端跳过本帧常规体素插入。在可插入的联合建图帧上，前端还检查配置的插入间隔和最低速度。

### Requirement: 里程计的坐标系与时间

建图前端 SHALL 以 `camera_init` 为世界坐标系，在 `/aft_mapped_to_init` 发布 `nav_msgs/Odometry`，并为有效里程计发送同一测量时间的 `camera_init → aft_mapped` 变换。

#### Scenario: 发布一次有效的建图估计
- **WHEN** 当前估计已提交、传播仍有效且位姿和协方差通过发布检查
- **THEN** 里程计的子坐标系为 `aft_mapped`，位姿协方差使用 ROS 的平移在前、旋转在后顺序。发布的路径样本也使用测量时间和当前世界坐标系。

#### Scenario: 发布高频惯性预测
- **WHEN** 启用了 IMU 里程计预测，有已提交的估计和新的连续 IMU 样本，且预测在发布前仍有效
- **THEN** 节点在 `/LIVO2/imu_propagate` 发布预测里程计，使用本次预测所用的最新 IMU 消息时间。

### Requirement: 配准点云与常规建图文件

前端 SHALL 在 `/cloud_registered` 发布使用测量时间和世界坐标系的 `sensor_msgs/PointCloud2`。启用整段 PCD 保存时，节点在结束时按序列名落盘。

#### Scenario: 保存整段建图点云
- **WHEN** `pcd_save_en` 已开启、保存间隔为负且已累积点云
- **THEN** 节点在 `Log/PCD/` 下写入 `<seq_name>_all_raw_points.pcd`。启用图像时还写入 `<seq_name>_all_downsampled_points.pcd`。点云保存后按重力检查结果决定是否写入对应的元数据。

### Requirement: 联合前端评估输出

前端 SHALL 在开启评估或回环时，在评估目录创建 `raw_trajectory.tum` 和 `livo_quality.csv`。

#### Scenario: 完成一帧联合前端记录
- **WHEN** 已打开评估文件，且联合前端执行到帧记录步骤
- **THEN** 轨迹行依次写入秒时间戳、位置 x/y/z 和四元数 x/y/z/w。质量行记录该帧的匹配数、残差、退化标记和视觉质量等字段。

#### Scenario: 复用已有原始轨迹的目录
- **WHEN** 初始化评估输出时目录中已存在 `raw_trajectory.tum`
- **THEN** 节点以错误退出并提示选择新的输出目录。

#### Scenario: 记录位姿发布以供核对
- **WHEN** 开启评估并设置非空的 `evaluation/pose_validity_session`
- **THEN** 节点创建 `pose_validity.jsonl`，记录会话、状态变化和位姿发布记录。发布记录含话题、消息时间和序列化摘要，正常收尾的结束记录含发布计数与丢弃的记录数。
