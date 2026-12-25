# 实施任务

本清单独立实施。旧高频视觉提案停用。保留当前未提交源码和历史结果。**先完成 1.1 的旧版两轮 P0，再改生产代码和重编译。** 旧逻辑先锁定行为，新增逻辑先注册[覆盖账本](scenario-test-map.md)中的失败用例，再实现并复跑。禁止只编译不执行测试函数。

因同一求解器、会话和实验资源串行，关键链为 1.1 → 1.2 → 1.3 → 2.1 → 2.2 → 2.3 → 3.1 → 3.2 → 3.3 → 3.4 → 4.1 → 4.2 → 4.3。关键链估时 60 小时，大型项目 project buffer 取 50% 即 30 小时，供跨模块集成和重跑。估时为工程工作量。

以下命令约定均从仓库根加载 `source devel/setup.bash` 后执行。自 1.2 起 C++ 改动先执行 `./build.sh -DCATKIN_ENABLE_TESTING=ON`。采集、验封及诊断子命令拟通过 `/usr/bin/python3 -B scripts/hawkins_corridor_lio.py <子命令> --root "$batch"` 实现。每次采集使用独占输出，评分与采集分开封存，改变采集行为需复原快照并另批重跑 P0。测试须有行为断言及非空运行记录。

## 1. 输入、基线和隔离

- [x] 1.1 封存改动前程序、原主输入与两轮 P0
  - **验证记录**　旧版 [P0 两轮实收](../../../outputs/corridor_lio/rc2_lio_01/check_p0.log)与[二次复算](../../../outputs/corridor_lio/rc2_lio_01/recheck_baseline.log)一致。2 × 2,756 条里程计和 TF，2 × 1,366 个重叠时刻。首次 P95 超限，精度不达标。
  - 文件：`scripts/hawkins_corridor_lio.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`/usr/bin/python3 -B scripts/test_evaluate_hawkins.py -v`。执行 `freeze --group P0`、`capture --group P0`、`verify --group P0`，两轮实收时钟、TF、输入与动态库身份完整。隐藏真值仍能运行，非空目录和错绑必须拒绝。
  - 覆盖 scenario：仅用原主输入 / 冻结与因果隔离 / 首发完整性与双轮判定
  - 分系统影响：输入、调度、评估
  - 依赖：无
  - 估时：5 小时

- [ ] 1.2 注册在线模式、配置互斥和主图零视觉对照
  - **阶段证据**　模式互斥和三路主输入单测通过。零视觉像素替换在离线驱动中验证。保留待验状态，尚缺线上连接、重启和显式关闭的新版证据。
  - 文件：`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/include/corridor_lio.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`、`src/yh_livo/cmake/Tests.cmake`
  - 风险：high
  - 验证：`./test.sh -R '^replay_runtime_test$'`。逐项拒绝冲突及错误参数。核对三路连接、默认与显式关闭、无图像订阅扩展、在线零视觉实际输入和重启回退。
  - 覆盖 scenario：仅用原主输入 / 在线零视觉与激光独立性 / 模式隔离与回退
  - 分系统影响：节点、配置、主同步
  - 依赖：1.1
  - 估时：3 小时

- [x] 1.3 接通独立回波、来源映射和整纳秒去畸变
  - **验证记录**　EchoTimeAndIdentity 与 EchoResetAndMissing 通过。覆盖纳秒边界、去畸变、预处理字段失效与重置。离线辅助组核查两端原始来源与全程不重复。
  - 文件：`src/yh_livo/include/preprocess.h`、`src/yh_livo/src/frontend/preprocess.cpp`、`src/yh_livo/include/IMU_Processing.h`、`src/yh_livo/src/frontend/IMU_Processing.cpp`、`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/include/corridor_lio.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test|replay_runtime_test)$'`。关闭旧恢复，从真实数据类型穿过预处理到实际 IMU 消费，比较同刻与 ±1 ns 的原点、顺序和坐标。测试无 intensity、错误 ring、留出组、无回波转移及重置。
  - 覆盖 scenario：原始来源与整纳秒边界 / 字段失效与传播中断 / 无效强度零贡献
  - 分系统影响：预处理、同步、IMU
  - 依赖：1.2
  - 估时：5 小时

## 2. 独立几何与激光投影

- [x] 2.1 实现独立分片、消旋谱与判向历史
  - **验证记录**　SceneAxesIndependent 与 StableAxesAndRelease 通过。覆盖平面数变化、37° 旋转、尺度变换、重复来源、解除与清零。影子组 195 次确认中有 186 次可对比，均在 15° 内。先验白化与旧预处理谱的逐帧并列诊断仍待补全。
  - 文件：`src/yh_livo/include/corridor_geometry.h`、`src/yh_livo/src/frontend/corridor_geometry.cpp`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/include/voxel_map.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/cmake/Libraries.cmake`、`src/yh_livo/tests/recovery_geometry_test.h`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test|replay_runtime_test)$'`。对照解析秩、先验缩放、单位变换、坐标旋转与同源副本。核对 C/H 无辅助点也能判向，重关联、断流与端面解除时刻正确。
  - 覆盖 scenario：原始来源与整纳秒边界 / 固定关联与退化维数 / 分片不变与方向恢复 / 模式隔离与回退
  - 分系统影响：点面关联、方向估计
  - 依赖：1.3
  - 估时：5 小时

- [x] 2.2 实现单位对照、激光行投影与噪声补偿
  - **验证记录**　ProjectedLaserOnly 与 ProjectedNoiseAndResidual 通过。稠密共享扰动对照显示逐行噪声近似偏乐观，离线 H 明显弱于 C，不能据单元测试推荐启用。
  - 文件：`src/yh_livo/include/saif.h`、`src/yh_livo/src/frontend/saif.cpp`、`src/yh_livo/include/voxel_map.h`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/src/frontend/corridor_geometry.cpp`、`src/yh_livo/tests/recovery_geometry_test.h`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。解析弱模式应无直接激光信息，强方向仍纠偏。核对残差重基、转平移相关、稠密对照和共享噪声敏感性，验证重复降权反例。
  - 覆盖 scenario：分片不变与方向恢复 / 仅抑制激光弱向 / 噪声补偿与迭代
  - 分系统影响：激光信息、联合求解
  - 依赖：2.1
  - 估时：5 小时

- [x] 2.3 保留直接法可靠块并实现无观测回退
  - **验证记录**　DarkTextureFallback、BootstrapAndRejection 与 CommitAndAdmission 通过。离线全黑 30 帧视觉贡献为零。真实断流、遮挡恢复和地图一致性仍由 3.4、4.2 验收。
  - 文件：`src/yh_livo/include/sa_vio.h`、`src/yh_livo/src/frontend/sa_vio.cpp`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test|replay_runtime_test)$'`。分别核对暗纹理、局部遮挡、黑图、白墙、模糊、周期错配、零视觉与恢复。检查预测、引导、无效回退、版本和永久地图。
  - 覆盖 scenario：仅抑制激光弱向 / 噪声补偿与迭代 / 引导与无效提交 / 主状态与地图一致 / 局部弱光和完全失效 / 在线零视觉与激光独立性
  - 分系统影响：直接法、解算、提交
  - 依赖：2.2
  - 估时：4 小时

## 3. 跨关键帧激光与提交

- [x] 3.1 加入跨关键帧有限结构关联和不确定度
  - **验证记录**　MetricStructure 与 AmbiguousStructure 通过。左右旋转误差约定均检查两端共 12 项有限差分与拒绝反例。K 在离线全程发散，保留全部尾段。
  - 文件：`src/yh_livo/include/corridor_laser.h`、`src/yh_livo/src/frontend/corridor_structure.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/cmake/Libraries.cmake`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/recovery_window_test.h`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。两端解析雅可比与有限差分比较。验证正反运动、静止、纯转、重复门框、截断、遮挡、相关点集与无纵向灵敏度。
  - 覆盖 scenario：有限结构与双向位移 / 重复与遮挡拒绝 / 同源互斥与统计
  - 分系统影响：激光结构、窗口
  - 依赖：2.3
  - 估时：5 小时

- [x] 3.2 实现按线束核查的强度剖面与失效门
  - **验证记录**　RepeatableIntensity 与 IntensityNullControls 通过。字段检查 2,777 扫共 79,648,766 点。同线置乱后独立探针的强度匹配 1,670 → 0。不能据此宣称位移改善。
  - 文件：`src/yh_livo/include/corridor_laser.h`、`src/yh_livo/src/frontend/corridor_intensity.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/cmake/Libraries.cmake`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/recovery_window_test.h`、`scripts/hawkins_corridor_lio.py`、`scripts/test_evaluate_hawkins.py`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'` 和 `/usr/bin/python3 -B scripts/test_evaluate_hawkins.py -v`。执行 `audit-fields` 核对原始字段、线束、强度分布。用独立夹具检验对比、双峰、方向、强度增益偏置消元、错绑与置乱。无证据时与结构单独启用等价。
  - 覆盖 scenario：相对强度可重复 / 无效强度零贡献 / 同源互斥与统计 / 单变量和留出证据
  - 分系统影响：强度、来源、评估
  - 依赖：3.1
  - 估时：6 小时

- [x] 3.3 在有界惯性窗口联合更新独立激光组
  - **验证记录**　LaserWindowPosterior 与 IndependentLaserSources 通过。覆盖位置和速度交叉项、过期、试算隔离和 12 + 12 预算。F 的 246 个入选组来源共 133,700 行，离线两轮均验证无跨组复用。
  - 文件：`src/yh_livo/include/corridor_lio.h`、`src/yh_livo/include/corridor_laser.h`、`src/yh_livo/src/frontend/recovery_window.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/tests/recovery_window_test.h`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test|replay_runtime_test)$'`。核对 F 连乘、当前与历史交叉项、后验、共享来源和增益归属。无视觉时仍须激励，过期、超预算、创新失败及试算回滚与预期相符。
  - 覆盖 scenario：字段失效与传播中断 / 有限结构与双向位移 / 重复与遮挡拒绝 / 相对强度可重复 / 同源互斥与统计 / 克隆相关与预算
  - 分系统影响：窗口、传播、激光
  - 依赖：3.2
  - 估时：5 小时

- [ ] 3.4 统一提交、点云变换、准入和来源诊断
  - **阶段证据**　已接入提交、地图准入及来源记录。单测和离线标志核对通过。新版 ROS 逐事件 TF、协方差、实际地图和断流续接尚未联合验收。
  - 文件：`src/yh_livo/include/corridor_lio.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperLoop.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/tests/recovery_window_test.h`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test|replay_runtime_test)$'`。从引导到首个成功更新，持续缺秩超过 2 s 后恢复端面。核对克隆清理、版本、TF、发布协方差、标记点与永久地图、无视觉时独立收敛及重启。
  - 覆盖 scenario：字段失效与传播中断 / 克隆相关与预算 / 引导与无效提交 / 主状态与地图一致 / 局部弱光和完全失效 / 在线零视觉与激光独立性
  - 分系统影响：提交、地图、发布
  - 依赖：3.3
  - 估时：4 小时

## 4. 集成与实包验收

- [ ] 4.1 实现独立复算、留出点诊断与分组判定
  - **阶段证据**　评分与反例测试 21/21。已完成两轮 P0 和独立离线评分。尚缺完整正式 20 轮的留出复核，逐项拒绝原因和实际三类来源全量互斥仍需核实。
  - 文件：`scripts/hawkins_corridor_lio.py`、`scripts/test_evaluate_hawkins.py`、`src/yh_livo/tests/recovery_window_test.h`、`src/yh_livo/tests/estimation_result_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'` 和 `/usr/bin/python3 -B scripts/test_evaluate_hawkins.py -v`。复算按组贡献和三类点身份。检查全体留出点错绑、方向反号、无有效强度、零触发、缺组、时延等号与回程恶化。核对 20 轮清单，历史复算入口不变。
  - 覆盖 scenario：无效强度零贡献 / 同源互斥与统计 / 冻结与因果隔离 / 单变量和留出证据 / 首发完整性与双轮判定
  - 分系统影响：评分、因果、观测证据
  - 依赖：3.4
  - 估时：4 小时

- [ ] 4.2 构建并执行回归及真实前缀故障注入
  - **阶段证据**　构建成功，CTest 37/37 通过。新版已冻结。离线部分故障注入完成，不能代替 ROS 前缀。
  - Ruling: 削减验证 新版 ROS 前缀尚未执行 — 回环连接被沙箱拒绝，用户明确允许后自动审批和重试仍超时 — 可能漏检消息投递、额外订阅、掉帧或主图断流风险。待 ROS 回环可用后按原协议补跑全部前缀，保留原验收要求。
  - 文件：`scripts/hawkins_corridor_lio.py`、`scripts/test_evaluate_hawkins.py`、`src/yh_livo/tests/replay_runtime_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./build.sh -DCATKIN_ENABLE_TESTING=ON && ./test.sh`。再执行 `freeze --group B` 与 `prefix`。三路后缀至少保留 50 个完成事件，核对额外话题无消费、Z0/Z 换像素等价、F 弱光与主图断流独立对照，按设计拒绝错绑。
  - 覆盖 scenario：仅用原主输入 / 原始来源与整纳秒边界 / 主状态与地图一致 / 局部弱光和完全失效 / 在线零视觉与激光独立性 / 模式隔离与回退 / 冻结与因果隔离
  - 分系统影响：全链路回归、隔离
  - 依赖：4.1
  - 估时：4 小时

- [ ] 4.3 执行固定矩阵并封存正负结果
  - **阶段证据**　正式仅完成 P0 两轮。离线九组各两轮的结果独立保存，两次评分相同。预登记 F 结果不达标，尚无新版实时分数。
  - Ruling: 削减验证 正式矩阵仍缺 18 轮 — 新版 ROS 前缀受阻 — 离线驱动与 ROS 路径存在数值分歧，不能判断新版首发精度和时延。前缀通过后按冻结顺序补齐并执行两次全组验封。
  - 文件：`scripts/hawkins_corridor_lio.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`/usr/bin/python3 -B scripts/test_evaluate_hawkins.py -v`。执行 `matrix` 和两次 `verify --group all`。复用两轮 P0，检查 10 组各两轮实收、弱轴分母、各分支收益、两轮零视觉改善、时延和精度。删一条消息应拒绝。未达标保留原始负结果。
  - 覆盖 scenario：固定关联与退化维数 / 仅抑制激光弱向 / 有限结构与双向位移 / 相对强度可重复 / 主状态与地图一致 / 在线零视觉与激光独立性 / 单变量和留出证据 / 首发完整性与双轮判定
  - 分系统影响：实包验收、独立复算
  - 依赖：4.2
  - 估时：5 小时


## 2026-12-25 阶段证据

勾选表示该项实现及本地模块验证已有记录。未关闭的集成验收与设计差距按任务和覆盖账本保留。实际映射器入口为 `src/yh_livo/src/mapper/LIVMapperCorridor.cpp`，测试从两个既有运行器调用。所有路径均相对仓库根。

- [完整本机报告](../../../outputs/corridor_lio/rc2_lio_01/README.md)与[重现步骤](../../../docs/experiments/hawkins.md)
- [构建日志](../../../outputs/corridor_lio/rc2_lio_01/build.log)、[CTest 逐项执行记录](../../../outputs/corridor_lio/rc2_lio_01/ctest_cases_final.log)和[独立评分测试](../../../outputs/corridor_lio/rc2_lio_01/check_scoring.log)
- [离线复算](../../../outputs/corridor_lio/rc2_lio_01/diagnostic/full_recheck.log)、[控制组](../../../outputs/corridor_lio/rc2_lio_01/extended_controls/results.log)和[补充单位投影诊断](../../../outputs/corridor_lio/rc2_identity_probe_01/README.md)

6.1 覆盖审计和 6.2 跨系统验收未通过。6.3 终审与 6.4 最终审计未执行。保留变更，不归档。
