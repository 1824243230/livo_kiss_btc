# 开发指南

[构建和运行](../README.md) · [脚本入口](../scripts/README.md) · [验证记录](../validation/README.md)

## 从 ROS 节点找到实现

主包位于 [src/yh_livo](../src/yh_livo/)。[main.cpp](../src/yh_livo/src/main.cpp) 创建 `LIVMapper` 并调用 `run()`。排查传感器同步和执行顺序时从调度层开始，排查具体算法时直接进入对应目录。

| 主包内路径 | 负责的内容 | 常用入口 |
| --- | --- | --- |
| [src/mapper/](../src/yh_livo/src/mapper/) | ROS 输入、直接读包、状态调度和结果发布 | [LIVMapper.cpp](../src/yh_livo/src/mapper/LIVMapper.cpp)、LIVMapperLoop.cpp、LIVMapperLocalization.cpp |
| [src/frontend/](../src/yh_livo/src/frontend/) | 点云预处理、IMU 传播、体素地图、视觉跟踪和融合 | [saif.cpp](../src/yh_livo/src/frontend/saif.cpp)、[sa_vio.cpp](../src/yh_livo/src/frontend/sa_vio.cpp)、[voxel_map.cpp](../src/yh_livo/src/frontend/voxel_map.cpp) |
| [src/localization/](../src/yh_livo/src/localization/) | 固定地图、地点检索、候选配准、假设管理和复核 | [map_evidence.cpp](../src/yh_livo/src/localization/map_evidence.cpp)、[kiss_relocalizer.cpp](../src/yh_livo/src/localization/kiss_relocalizer.cpp) |
| [src/loop/](../src/yh_livo/src/loop/) | 回环配准、约束权重、惯性修正和地图导出 | [loop_closure.cpp](../src/yh_livo/src/loop/loop_closure.cpp) |
| [src/offline/](../src/yh_livo/src/offline/) | 离线记录、关联、因子构建和地图导出 | [offline_mapping.cpp](../src/yh_livo/src/offline/offline_mapping.cpp) |
| [src/common/](../src/yh_livo/src/common/) | 多个库共用的工具实现 | [utils.cpp](../src/yh_livo/src/common/utils.cpp) |
| [tools/](../src/yh_livo/tools/) | 独立可执行工具 | [bag 转换](../src/yh_livo/tools/bag/)、[NCD 分析](../src/yh_livo/tools/ncd/)、[离线建图和索引](../src/yh_livo/tools/offline/) |

同名文件有两种用途。例如 `src/offline/offline_mapping.cpp` 实现建图库，[tools/offline/offline_mapping.cpp](../src/yh_livo/tools/offline/offline_mapping.cpp) 解析命令行并调用该库。

## 新增实现、工具或测试

1. 将实现和私有头文件放到对应模块。需要导出给其他包的头文件放在 [include/](../src/yh_livo/include/)，ROS 消息放在 [msg/](../src/yh_livo/msg/)。
2. 在 [Libraries.cmake](../src/yh_livo/cmake/Libraries.cmake) 为库登记源文件和链接依赖。独立程序的入口放在 `tools/<用途>/`，在 [Executables.cmake](../src/yh_livo/cmake/Executables.cmake) 定义目标。导出、安装和依赖发现由 [CMakeLists.txt](../src/yh_livo/CMakeLists.txt) 管理。新增 ROS 依赖时同步核对 [package.xml](../src/yh_livo/package.xml)。
3. 在 [tests/](../src/yh_livo/tests/) 添加回归用例，并在 [Tests.cmake](../src/yh_livo/cmake/Tests.cmake) 注册。若测试引用模块私有头文件，只对该测试设置 `target_include_directories(... PRIVATE ...)`。需要 ROS master 的测试使用 [run_ros_test.py](../src/yh_livo/tests/run_ros_test.py) 启动独立实例。
4. 从工作区根目录构建，先运行相关用例，再跑全部回归。测试脚本加载本工作区的 `devel/setup.bash`，并把参数传给 CTest。

```bash
./build.sh
./test.sh -N
./test.sh -L frontend
./test.sh -R '^(ncd_|loop_)'
./test.sh
```

若之前关闭过测试，可执行 `./build.sh -DCATKIN_ENABLE_TESTING=ON`。编辑器可直接使用 `build/compile_commands.json` 获取编译参数。

## 排查参数覆盖

主包名为 `yh_livo`。切换工作区后重新加载 `devel/setup.bash`，用 `rospack find yh_livo` 核对路径。定位消息类型为 `yh_livo/LocalizationStatus` 和 `yh_livo/LocalizationProgress`。各序列的入口、雷达和相机选项见[配置索引](../src/yh_livo/config/README.md)。

- Hilti 建图从 [hilti_exp18.launch](../src/yh_livo/launch/hilti_exp18.launch) 选择配置。[mapping_livo_loop.launch](../src/yh_livo/launch/mapping_livo_loop.launch) 依次载入回环默认值、传感器和相机参数，再按条件叠加回环、LIO、前端及细化配置。还需检查后续的显式参数。默认 LIO 见 [hilti_exp18_lio.yaml](../src/yh_livo/config/hilti_exp18_lio.yaml)，联合恢复见 [hilti_exp18_robust_livo.yaml](../src/yh_livo/config/hilti_exp18_robust_livo.yaml)。
- [ncd.launch](../src/yh_livo/launch/ncd.launch) 默认选择 cam3。建图和定位需要匹配物理相机与标定。传入 `map_path` 后走 [localization.launch](../src/yh_livo/launch/localization.launch)。

在根目录运行下列命令可以检查最终生效参数，无需读取数据包。

```bash
source devel/setup.bash
roslaunch --dump-params yh_livo hilti_exp18.launch robust_livo:=true
roslaunch --dump-params yh_livo ncd.launch camera:=cam0
```

## 数据和版本

- 原始数据放在 `data/`，`dataset` 为相对链接。Hawkins 原始内外参在 [long_corridor.yaml](../src/yh_livo/config/long_corridor.yaml) 的 `calibration_reference` 中，离线评分另需参考轨迹。本地依赖位于 `.deps/`。构建脚本支持带 `.catkin` 标记的 `.deps/velodyne/` 作为 Noetic 解码器依赖前缀。
- 新实验可显式指定 `outputs/<批次>/`。节点还会写入 `src/yh_livo/Log/` 下的共享调试文件。需要这些文件时串行运行，并在下次启动前单独保存。
- [validation/](../validation/README.md) 保存可复核的实验批次。NCD 和 Hawkins 的部分脚本把源码相对路径与文件摘要一起登记。目录迁移会改变版本标识，新回放使用新目录。历史清单、补丁和 [变更归档](../openspec/changes/archive/) 保留原路径，复核历史版本时请配合当时的源码使用。
