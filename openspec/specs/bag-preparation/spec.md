# 离线传感器 bag 转换

## Purpose

将 VLP-16 原始包或带 MEI 标定的相机数据转换为 ROS 1 回放可读取的点云、IMU 和图像话题。

实现依据见 [VLP-16 解码器](../../../src/yh_livo/tools/bag/decode_velodyne_bag.cpp) 和 [MEI 校正工具](../../../src/yh_livo/tools/bag/rectify_mei_bag.cpp)。

## Requirements

### Requirement: VLP-16 数据包解码

`decode_velodyne_bag INPUT.bag OUTPUT.bag VLP16db.yaml [--images]` SHALL 将 `/velodyne_packets` 的 VLP-16 扫描解码为 `/velodyne_points`，保留扫描消息头，输出 x/y/z、intensity、ring 和 time 字段。

#### Scenario: 选择保留相机或仅解码雷达和 IMU
- **WHEN** 成功转换包含单调递增扫描和 IMU 时间的输入
- **THEN** 默认将 `/imu/data` 写到 `/handsfree/imu`。传入 `--images` 时保留 `/imu/data` 并复制遇到的 `/camera_1/image_raw`。输出记录使用消息头时间，另写 `OUTPUT.bag.json` 统计文件。

#### Scenario: 原始包来自其他雷达型号
- **WHEN** 扫描中的数据包型号字节不是 VLP-16 对应的 `0x22`
- **THEN** 转换失败并以非零状态退出。

### Requirement: MEI 图像校正与话题归一化

`rectify_mei_bag INPUT.bag OUTPUT.bag preparation.yaml` SHALL 要求标定已确认，按配置的 MEI 模型和虚拟相机内参校正图像，并按配置频率的时间槽选取图像。

#### Scenario: 转换完整的雷达、IMU、相机输入
- **WHEN** 三路消息类型正确，各流时间严格递增，图像尺寸匹配输入标定
- **THEN** 新 bag 包含 `/camera_1/image_rect` 的 BGR8 图像和 `/imu/data` 的缩放后加速度。Livox 自定义点云写到 `/livox/lidar`，其 timebase 取消息头纳秒。标准点云写到 `/velodyne_points`。工具在输出目录写入 `valid_mask.png`。

### Requirement: 输出 bag 的命名与失败处理

两个转换器 SHALL 检查目标 bag 和同名 `.partial` 路径，在临时 bag 中转换数据，完成所需输入校验并关闭 bag 后才重命名为目标文件。

#### Scenario: 目标文件或临时文件已存在
- **WHEN** 启动转换时任一路径已存在
- **THEN** 工具直接报错退出，保留已有文件。
