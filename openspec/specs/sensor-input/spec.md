# 传感器输入与时间同步

## Purpose

为建图和固定地图定位接收 ROS 1 传感器消息，以传感器时间组织点云、惯性测量和图像。

实现与场景依据见 [LIVMapper.cpp](../../../src/yh_livo/src/mapper/LIVMapper.cpp)、[preprocess.cpp](../../../src/yh_livo/src/frontend/preprocess.cpp)、[相机加载器](../../../src/yh_livo/include/camera_loader.h)、[NCD 配置](../../../src/yh_livo/config/ncd.yaml) 和 [回放同步测试](../../../src/yh_livo/tests/replay_runtime_test.cpp)。

## Requirements

### Requirement: 在线订阅与进程内回放

`fastlivo_mapping` SHALL 按启用的传感器和配置话题选择消息类型。`common/direct_bag_path` 为空时建立传感器订阅，有路径时从 ROS 1 bag 读取并调用对应的传感器回调。

#### Scenario: 读取 NCD 的三路输入
- **WHEN** 使用 NCD 配置直接读取包含三路消息的 bag
- **THEN** 节点从 `/os_cloud_node/points` 读取 `PointCloud2`，从 `/alphasense_driver_ros/imu` 读取 `Imu`，从 `/alphasense_driver_ros/cam0/compressed` 读取并解码 `CompressedImage`。

#### Scenario: 按配置分派消息
- **WHEN** 配置 AVIA 雷达和未压缩的主相机
- **THEN** 雷达入口使用 `livox_ros_driver2/CustomMsg`，相机入口使用 `sensor_msgs/Image`。直接回放时，所选话题中的消息无法实例化为预期类型会使本次回放以错误退出。

### Requirement: 启动时读取标定

节点 SHALL 要求 `extrin_calib/extrinsic_R` 和 `extrin_calib/extrinsic_T` 含有 9 个和 3 个有限值，用于将雷达点变换到 IMU 坐标系。启用图像时，节点还须加载对应的雷达到相机外参和相机内参。

#### Scenario: 选择主相机模型
- **WHEN** 配置主相机为 `Pinhole` 或 `EquidistantCamera` 并提供有效的尺寸、焦距和主点
- **THEN** 节点加载对应投影模型。模型名不受支持或必需内参缺失时，节点在开始处理消息前报错。

### Requirement: 点云与图像按测量时间配对

同步器 SHALL 在 LIO 模式按扫描结束时间收集 IMU，在常规 LIVO 图像事件中按主相机校正时间加 `exposure_time_init` 切分点云并固定配对图像。内部点时间偏移以毫秒表示。

#### Scenario: 扫描跨过图像时刻
- **WHEN** LiDAR 和 IMU 已覆盖待处理的图像时刻及配置的启动前瞻窗口
- **THEN** 同步器把扫描中早于图像时刻的点交给本次事件，保留该时刻及以后的点供后续事件使用。紧随其后的 VIO 事件使用同一时间和已固定的图像，即使队列已收到新图像或回放已到末尾。

#### Scenario: 在线建图时发生相机间断
- **WHEN** 在线 LIVO 建图已收到过主相机图像，随后图像间隔超过 `common/max_livo_gap_s` 且有扫描和 IMU 可处理
- **THEN** 同步器按扫描产生 LIO 事件，转入该模式时保留已切出的扫描尾段，待图像重新可配对时恢复图像事件。

### Requirement: 输入积压与惯性连续性

节点 SHALL 区分在线积压、直接回放的队列限流和 IMU 时间中断。

#### Scenario: 在线建图队列已满
- **WHEN** 新的有效雷达扫描或 IMU 样本到达，且对应在线建图输入队列已达到上限
- **THEN** 节点报告该队列积压并抛出运行错误。直接回放在读取对应类型的下一条记录前等待其队列腾出空间。

#### Scenario: IMU 重复或回退
- **WHEN** 有效 IMU 样本的校正时间等于上一已接收样本
- **THEN** 节点忽略该重复样本。若校正时间倒退，则撤销当前惯性传播，并在固定地图定位中触发时钟重置。
