# Scenario→Test 覆盖账本

🟡 表示映射用例已执行，但仍缺部分强断言、关联任务或正式回放，🟢 表示本地断言与对应任务已有证据。最终覆盖审计尚未通过。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 原时钟下的激光独立来源 | 仅用原主输入 | `src/yh_livo/tests/corridor_runtime_test.h` | `MainStreamsOnly` | 1.1 / 1.2 / 4.2 | 🟡 |
| 原时钟下的激光独立来源 | 原始来源与整纳秒边界 | `src/yh_livo/tests/corridor_runtime_test.h` | `EchoTimeAndIdentity` | 1.3 / 2.1 / 4.2 | 🟡 |
| 原时钟下的激光独立来源 | 字段失效与传播中断 | `src/yh_livo/tests/corridor_runtime_test.h` | `EchoResetAndMissing` | 1.3 / 3.3 / 3.4 | 🟡 |
| 独立判向与激光退化抑制 | 固定关联与退化维数 | `src/yh_livo/tests/corridor_geometry_test.h` | `SceneAxesIndependent` | 2.1 / 4.3 | 🟡 |
| 独立判向与激光退化抑制 | 分片不变与方向恢复 | `src/yh_livo/tests/corridor_geometry_test.h` | `StableAxesAndRelease` | 2.1 / 2.2 | 🟢 |
| 独立判向与激光退化抑制 | 仅抑制激光弱向 | `src/yh_livo/tests/corridor_geometry_test.h` | `ProjectedLaserOnly` | 2.2 / 2.3 / 4.3 | 🟡 |
| 独立判向与激光退化抑制 | 噪声补偿与迭代 | `src/yh_livo/tests/corridor_geometry_test.h` | `ProjectedNoiseAndResidual` | 2.2 / 2.3 | 🟢 |
| 跨关键帧激光结构与相对强度 | 有限结构与双向位移 | `src/yh_livo/tests/corridor_laser_test.cpp` | `MetricStructure` | 3.1 / 3.3 / 4.3 | 🟡 |
| 跨关键帧激光结构与相对强度 | 重复与遮挡拒绝 | `src/yh_livo/tests/corridor_laser_test.cpp` | `AmbiguousStructure` | 3.1 / 3.3 | 🟡 |
| 跨关键帧激光结构与相对强度 | 相对强度可重复 | `src/yh_livo/tests/corridor_laser_test.cpp` | `RepeatableIntensity` | 3.2 / 3.3 / 4.3 | 🟡 |
| 跨关键帧激光结构与相对强度 | 无效强度零贡献 | `src/yh_livo/tests/corridor_laser_test.cpp` | `IntensityNullControls` | 1.3 / 3.2 / 4.1 | 🟡 |
| 跨关键帧激光结构与相对强度 | 同源互斥与统计 | `src/yh_livo/tests/recovery_window_test.h` | `IndependentLaserSources` | 3.1 / 3.2 / 3.3 / 4.1 | 🟡 |
| 有界惯性窗口和一致提交 | 克隆相关与预算 | `src/yh_livo/tests/recovery_window_test.h` | `LaserWindowPosterior` | 3.3 / 3.4 | 🟡 |
| 有界惯性窗口和一致提交 | 引导与无效提交 | `src/yh_livo/tests/corridor_runtime_test.h` | `BootstrapAndRejection` | 2.3 / 3.4 | 🟡 |
| 有界惯性窗口和一致提交 | 主状态与地图一致 | `src/yh_livo/tests/corridor_runtime_test.h` | `CommitAndAdmission` | 2.3 / 3.4 / 4.2 / 4.3 | 🟡 |
| 弱光视觉退让与独立激光更新 | 局部弱光和完全失效 | `src/yh_livo/tests/corridor_visual_test.h` | `DarkTextureFallback` | 2.3 / 3.4 / 4.2 | 🟡 |
| 弱光视觉退让与独立激光更新 | 在线零视觉与激光独立性 | `src/yh_livo/tests/corridor_runtime_test.h` | `OnlineZeroVisual` | 1.2 / 2.3 / 3.4 / 4.2 / 4.3 | 🟡 |
| 弱光视觉退让与独立激光更新 | 模式隔离与回退 | `src/yh_livo/tests/corridor_runtime_test.h` | `LaserModeIsolation` | 1.2 / 2.1 / 4.2 | 🟡 |
| 弱光走廊首发对照 | 冻结与因果隔离 | `scripts/test_evaluate_hawkins.py` | `test_corridor_frozen_prefix` | 1.1 / 4.1 / 4.2 | 🟡 |
| 弱光走廊首发对照 | 单变量和留出证据 | `scripts/test_evaluate_hawkins.py` | `test_corridor_attribution` | 3.2 / 4.1 / 4.3 | 🟡 |
| 弱光走廊首发对照 | 首发完整性与双轮判定 | `scripts/test_evaluate_hawkins.py` | `test_corridor_first_publish` | 1.1 / 4.1 / 4.3 | 🟡 |

## 关键断言与失败反例

- `MainStreamsOnly`　核对 ROS 连接、进入求解前的实际数据来源与状态序列。投递额外流，主调度不得等待或消费。
- `EchoTimeAndIdentity`　以实际时间量级穿过预处理、排序、去畸变与降采样，核对整组点身份、边界、体素成员及留出点泄漏。
- `EchoResetAndMissing`　分别移除字段、注入非有限值、缺点帧和撤销版本。核对传递矩阵连乘、常规解、重启后首个可用参考及越界拒绝。
- `SceneAxesIndependent`　使用解析秩 3、5、6 和非对角先验，比较消旋后的谱及投影，错误使用白化谱时失败。
- `StableAxesAndRelease`　核对单位还原、分片成员、病态分解和迭代次数。端面移除、重复试算或断流不得提前解锁。
- `ProjectedLaserOnly`　分别检查激光投影与融合前后的矩阵、右端、实际增量，整个位姿投影或双重衰减必须失败。
- `ProjectedNoiseAndResidual`　分别删交叉项、忘记残差重基和重复加噪，与独立堆叠解及公共扰动模型对照。
- `MetricStructure`　对解析面交线使用两端雅可比差分和有符号位移对照，去除有限边界后不得锁定。
- `AmbiguousStructure`　构造等高多峰及遮挡边界混合唯一结构，验证次峰拒绝和保留项。全部失败时对比完整后验。
- `RepeatableIntensity`　比较相同几何下的唯一图案与错位图案，核对强度残差、有限差分、位移符号与方差。
- `IntensityNullControls`　固定点坐标替换强度，使用无对应和刻意失配的夹具，检查每种拒绝原因及结构单独启用的等价解。
- `IndependentLaserSources`　混入跨引用、更换编号和同体素副本，比较累计后验、消费集合及按来源重算的贡献。
- `LaserWindowPosterior`　对照当前态、历史、速度与偏置联合解，禁用一条相关项应失败。超时删除、续接和回滚均核对状态。
- `BootstrapAndRejection`　订阅首帧到正式准入，断言预测标记与协方差、常规回退次数和临时地图。禁止把失效算成引导。
- `CommitAndAdmission`　放入可识别标记点，核对 ROS 协方差顺序、状态版本、位置与姿态、入图时序和永久地图内容。
- `DarkTextureFallback`　检查分块质量、权重、直接贡献、直方图相似但纹理不同的图像和无效参考隔离，禁用按亮度一刀切。
- `OnlineZeroVisual`　在 ROS 订阅模式替换像素，检查实际信息矩阵及向量、输入时钟、状态、选择身份和激光激励，核对视觉监控标志、保护计数和参考推进，捕获只置参数未生效的故障。
- `LaserModeIsolation`　比较诊断前后及重启首发前缀，核对非法字段、分配、订阅和旧模式单独启用的回归。
- `test_corridor_frozen_prefix`　核对实际运行依赖、估计输入与前缀，强制替换参数、时间或摘要，并断言旧证据未变。
- `test_corridor_attribution`　使用已知方向、反号、正交、留出失配和无关联组合，核验错误分组及局部恶化能阻断归因。
- `test_corridor_first_publish`　交叉复算两种对齐、边界和分母。篡改一条实收位姿或 TF、放大尾部时延应拒绝。

## 执行证据

[C++ 逐项运行记录](../../../outputs/corridor_lio/rc2_lio_01/ctest_cases_final.log)中有 18 个映射用例通过，[评分记录](../../../outputs/corridor_lio/rc2_lio_01/check_scoring.log)中有 3 个对应方法通过。其余测试共同组成 37 项 CTest 和 21 项 Python 测试。上述完整反例仍按原契约检查，不以函数同名代替验收。

实包证据和分母见[报告](../../../outputs/corridor_lio/rc2_lio_01/README.md)。正式仅 P0 两轮。特别保留主图断流、实际发布、额外订阅、版本和地图、完整来源身份、独立复算及两轮在线对照缺口。
