# 实施任务

本次对照结果见[单场景验证报告](../../../../validation/hawkins_v2/observability_report.md)和[实施核验与复审](verification.md)。下方勾选表示已实现并核验相应行为或完成指定实验。实测未达到全局性能目标。

先完成 P0 并封存结果，再启用 P1。每项先使[覆盖账本](proposal.md#scenariotest-覆盖账本)中的反例失败，再实现、回归并记录证据。红色表示测试待实现。C++ 用例须在对应可执行文件的入口注册，Python 用例纳入 unittest 发现。全部命令从工作区根目录执行，ROS 1 与第三方库使用[现有环境](../../../../validation/hawkins_v2/README.md#如何复跑)。各步骤记录改动版本、依赖、配置、测试退出码与输出。

**关键链**　1.1 → 1.2 → 1.3 → 1.4 → 2.1 → 2.2 → 2.3 → 2.4 → 3.1 → 3.2 → 3.3 → 3.4 → 4.1。同一工作区顺序推进，P0 共 37 工时，P1 共 20 工时。关键链估时 57 工时，链末 project buffer 为 57 × 35% = 19.95 工时，预留约 20 工时应对数值异常、编译和复跑。估时用于安排任务，未承诺交期。无并行支链。

**验证约定**　涉及 C++ 时先执行 `./build.sh`，再在 `build/sa_livo` 下运行所列 CTest。匹配用例数须大于零且包含账本所有对应函数，跳过不算通过。批次命令是待实现入口。使用未占用的目录，将 P0 和 P1 证据隔离，P1 只读访问已封存 P0。

```bash
sha256sum -c openspec/changes/archive/2026-12-13-improve-observability-and-offline-mapping/hawkins-inputs.sha256
P0="$PWD/validation/hawkins_p0_$(date +%s%N)"
P1="$PWD/validation/hawkins_p1_$(date +%s%N)"
RUN=validation/hawkins_v2/run_comparison.py
/usr/bin/python3 "$RUN" p0 --out "$P0"
/usr/bin/python3 "$RUN" audit --run "$P0"
# P0 封存且 P1 实现完成后再执行下列命令
/usr/bin/python3 "$RUN" p1 --base "$P0" --out "$P1"
/usr/bin/python3 "$RUN" audit --run "$P1"
(cd build/sa_livo && ctest --output-on-failure)
```

批次须分别给出实验完整性与算法判定。程序或证据错误返回 2，完整但性能未达目标返回 1，目标全部达成返回 0。audit 检查证据完整性及复算一致性，独立报告性能原判，不把 audit 成功当成性能达标。失败批次保留原因、未执行项和后续独立重试。不得以缩小分母或替换主试次完成性能验收。

## 1. P0 输入冻结与实时前端

- [x] 1.1 冻结去程、片段和参数清单，编写比较入口和输入白名单，验证换包、越界和旧目录拒绝。
  - 实施证据：validation/observability_evidence 下 red_1.1.log 2 个失败，tests_1.1.log 10/10 通过，inputs.log 20/20。preflight 和 only 两次均 16,796,433 点。outbound.opens 中无真值、全程和回程文件打开。调用方见 callers.log，旧入口保留。
  - 检查点：Checkpoint 1.1 — APPROVED
    reviewed-by: subagent
    去程末点早于分界 20,668 ns，晚于末条 IMU 2,997,394 ns，D4 排除无支撑尾点。
  - 文件：`validation/hawkins_v2/run_comparison.py`、`validation/hawkins_v2/plans.json`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`/usr/bin/python3 validation/hawkins_v2/test_score_runs.py`。隐藏回程和真值的正例仍可准备去程。篡改切片、标定或时钟均须拒绝，四个起点及传感器计数精确一致。
  - 覆盖 scenario：禁止回程与真值泄漏 / 实测范围与起点冻结
  - 分系统影响：建图与验证
  - 依赖：无
  - 估时：3 工时

- [x] 1.2 实现位姿边缘协方差归一化、方向限权、相关支持去重和失败撤销，验证秩与单位不变量。
  - 实施证据：validation/observability_evidence/front12-red.log、front12-build.log 和 estimation12.log，CTest 1/1。mutation12.sh 在独立副本移除 b 的协方差变换，原始通过，破坏版厘米/米增量断言失败。smoke1x 旧轨迹与 1,275 帧历史轨迹 SHA-256 一致。
  - 检查点：Checkpoint 1.2 — Verdict: APPROVED（实现与单测）
    reviewed-by: subagent
    对照 before.tar 核验 voxel_map.cpp:769/1107 直接取传播协方差 6×6 边缘块，saif.cpp 对几何支持按源去重、三角求解回传 H 和 b，LIVMapper.cpp:646 拦截过期版本。estimation_result_test.cpp:207–209 注册三项，包含秩 3/5/6、互补、噪声、复制和厘米换算。front12-red.log 缺 PlaneSupport6，estimation12.log 1/1 通过。证据边界：单位变换的故意破坏试验日志尚未见到，旧路径测试只核对位置/协方差，时间戳、质量、发布判定要在 1.3 或 A 同期复核。
  - 文件：`src/sa_livo/include/saif.h`、`src/sa_livo/src/saif.cpp`、`src/sa_livo/include/voxel_map.h`、`src/sa_livo/src/voxel_map.cpp`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(estimation_result_test)$'`。按 D2 验证 3/5/6 秩、带噪弱方向、互补更新和协方差有限性。破坏信息向量同步变换必须使单位对照失败。
  - 覆盖 scenario：弱方向与互补约束 / 噪声重复与量纲变换 / 传播失效与旧路径
  - 分系统影响：实时前端
  - 依赖：1.1
  - 估时：5 工时

- [x] 1.3 增加局部视觉质量和偏置、重力、创新诊断，验证视觉完全失效和记录开关等价。
  - 实施证据：validation/observability_evidence/front13-red.log、front13-green.log（旧二进制对 0.012 做文本比较失败）、front14-green.log、front14-texture-{red,green}.log、front_final.log 4/4。反梯度错配由 36 个错误通过降至 0，遮挡后仍有有效块。
  - 检查点：Checkpoint 1.3 — Verdict: APPROVED
    reviewed-by: subagent
    BiasAndGravityTrace、LocalVisualEvidence 通过，已复核浮点解析修正。
  - 文件：`src/sa_livo/include/sa_vio.h`、`src/sa_livo/src/sa_vio.cpp`、`src/sa_livo/src/IMU_Processing.cpp`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/src/LIVMapperLoop.cpp`、`src/sa_livo/tests/estimation_result_test.cpp`、`src/sa_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(estimation_result_test|replay_runtime_test)$'`。加入局部遮挡后可靠轨迹仍有贡献。全失效对齐同切帧零视觉对照，动态加速不重标偏置。
  - 覆盖 scenario：局部遮挡和完全失效 / 偏置与动态加速度
  - 分系统影响：惯性、视觉与联合更新
  - 依赖：1.2
  - 估时：4 工时

- [x] 1.4 让实时地图、子图和事件记录共用帧准入信息，验证引导建图、空子图与暂停恢复。
  - 实施证据：validation/observability_evidence/front14-red.log、front_final.log。sensor_only/B 在末段连续暂缓 91 帧。front14-lever-{red,green}.log 后按方向分别估计噪声，配合图块相关性复核，patch_shape/B 的 1,275 帧中仅引导 3 帧暂缓，丢帧 0。
  - 检查点：Checkpoint 1.4 — Verdict: APPROVED
    reviewed-by: subagent
    QualityAdmissionAndContinuity、RespectFrameAdmission 通过。引导暂存、限制、全失效、恢复以及 6 帧中 4 withheld、0 skipped、空子图无候选均有断言。
  - 文件：`src/sa_livo/include/LIVMapper.h`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/src/LIVMapperLoop.cpp`、`src/sa_livo/include/loop_closure.h`、`src/sa_livo/src/loop_closure.cpp`、`validation/hawkins_v2/README.md`、`src/sa_livo/tests/replay_runtime_test.cpp`、`src/sa_livo/tests/loop_pipeline_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(replay_runtime_test|loop_pipeline_test)$'`。对照受限帧的原始点身份，输出时间链完整、队列丢帧计数独立、暂缓点在在线地图和回环中出现零次。
  - 覆盖 scenario：部分退化期间暂缓入图 / 暂缓帧不生成回环证据
  - 分系统影响：实时输出与回环
  - 依赖：1.3
  - 估时：4 工时

## 2. P0 去程离线联合建图与第一阶段验收

- [x] 2.1 增加独立离线目标、原始观测索引、惯性预积分和约束来源核对，验证去程隔离及去重。
  - 实施证据：validation/observability_evidence/offline21_red.log、offline_freeze_checks.log、front_final.log。offline_only.opens、sensor_only.opens 中无真值或回程文件。分离构建 offline_recording.cpp。错标定和重复冲突已修复。
  - 检查点：Checkpoint 2.1 — Verdict: APPROVED
    reviewed-by: subagent
    UniqueObservationSupport、RejectBrokenIntervals 通过。offline_freeze_checks.log 拒绝错标定、点越界、bag 哈希错误；offline21_binding.log 错标签退出 1、正确标签退出 0。
  - 文件：`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tools/offline_mapping.cpp`、`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/src/offline_mapping.cpp`、`src/sa_livo/src/LIVMapperLoop.cpp`、`src/sa_livo/tests/loop_pipeline_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(loop_pipeline_test)$'`。编译并在无真值、无回程目录读取冻结去程。断口不跨越，重复点和同源压缩边不改变有效计数及解。 增加末圈仅部分点晚于末条惯性样本的对照，仅排除无支撑点，跨去回程分界时拒绝整份输入。
  - 覆盖 scenario：重复观测与同源约束 / 时间或标定不连续
  - 分系统影响：离线建图与输入
  - 依赖：1.4
  - 估时：5 工时

- [x] 2.2 构建关键帧状态、跨帧结构与视觉地标联合求解，验证零回环恢复和欠约束失败处理。
  - 实施证据：validation/observability_evidence/offline22_red.log、front_final.log、offline_freeze_checks.log。旧夹具 46 次未收敛时拒绝导出。修复部分重复支持后实跑的 P0 C/solve.log 记录 325 关键帧和两轮 21、13 次收敛。
  - 检查点：Checkpoint 2.2 — Verdict: APPROVED
    reviewed-by: subagent
    NoLoopJointRecovery、PreserveTurnsAndNullspace 通过，去重后跨帧数检查已落实，offline_freeze_checks.log 临时夹具 323 关键帧，22 和 17 次收敛。实测性能仍须 B 正式输入。
  - 文件：`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/src/offline_mapping.cpp`、`src/sa_livo/src/offline_factors.cpp`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/loop_pipeline_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(loop_pipeline_test)$'`。对照含已知偏置和真实转弯的解析轨迹，验证可观方向改善、未知方向标记及未收敛拒绝。删除跨帧支持后不得维持相同虚假置信度。
  - 覆盖 scenario：零回环恢复可观运动 / 弱方向与真实转弯
  - 分系统影响：离线联合求解
  - 依赖：2.1
  - 估时：7 工时

- [x] 2.3 逐点重建轨迹和点云，生成冻结版本并重新加载核验，验证写入中断可回退。
  - 实施证据：validation/observability_evidence/offline23_red.log、front_final.log 和 offline_only.opens。独立重加载检查与原子更名在 offline_export.cpp，旧读取器保持兼容。C/mapping/offline_summary.yaml 绑定原始输入与 10 项产物。
  - 检查点：Checkpoint 2.3 — Verdict: APPROVED
    reviewed-by: subagent
    front14-green.log 的 RedeskewAtPointTime、PublishCompleteMapOnly、LatestMapFullyWritten、WriterErrorPreservesMap 均通过。provisional2-map 复验完整，1275/1275 位姿、0 回环、16,796,433 点 = 15,962,326 保留 + 813,332 无时域支撑 + 20,775 无效。此为夹具，分开报告后续 B 实测。
  - 文件：`src/sa_livo/src/offline_mapping.cpp`、`src/sa_livo/tools/offline_mapping.cpp`、`src/sa_livo/src/loop_map_export.cpp`、`src/sa_livo/src/localization_map.cpp`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/loop_map_export_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(loop_map_export_test)$'`。按 D4 检查变化校正下逐点坐标、元数据重力、轨迹和版本一致。模拟空云和提交前中断后旧版本摘要完全相同。
  - 覆盖 scenario：子图内运动变化 / 中断不替换旧地图
  - 分系统影响：地图导出和固定地图读取
  - 依赖：2.2
  - 估时：4 工时

- [x] 2.4 运行并封存 A、Bθ、B、C 建图与旧定位器四段对照，验证结论可由原始证据复判。
  - 实施证据：validation/hawkins_p0_20261212_1446/results.json、seal.json，validation/observability_evidence/{red_2.4.log,green_2.4.log,p0_audit.log}。主批退出 1，复算退出 0。无挑选替换。
  - 检查点：Checkpoint 2.4 — Verdict: APPROVED，reviewed-by: subagent。正式批次 hawkins_p0_20261212_1446 的 p0_audit.log 已收尾，audit PASS p0 performance False，审计退出 0、主批次 1。四图各 1,275 同时刻，B/C 原轨迹 SHA-256 同为 8ccf7c241c3c…；A/Bθ/B 实时 P95 19.54/20.95/21.49 ms，各丢 0 帧。每图单次去程对齐，16 个冷启动全局均 FAIL，239 s 末 5 s 有效 38.08%，最长空窗 3.096 s，末态 DEGRADED。C 的 RMSE 1.704 m 高于 A 的 1.669 m 和 B 的 1.514 m，未达标结论正确，证据足以进入 P1。README 仍需补批次复跑说明，可随 4.1 一起更新。
  - 文件：`validation/hawkins_v2/run_comparison.py`、`validation/hawkins_v2/localize.py`、`validation/hawkins_v2/score_runs.py`、`validation/hawkins_v2/verify.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`/usr/bin/python3 validation/hawkins_v2/test_score_runs.py`。运行下述 p0 批次和 audit。四份地图完整时应有 16 个冷启动主试次，另有同机 1× 建图记录。核验 B/C 初值摘要一致、每图一次对齐、越界及缺证反例和末段统计。
  - 覆盖 scenario：单变量建图消融 / 全局判据与末段分列
  - 分系统影响：P0 整体验证
  - 依赖：2.3
  - 估时：5 工时

## 3. P1 回环与固定地图鲁棒重定位

- [x] 3.1 合并多源回环、记录独立出处并接入共享支持限权，验证误边、缺证与重复计权反例。
  - 实施证据：validation/observability_evidence/draft31_red.log、p1_loop_build.log 和 loop31-green.log。独立夹具 verified 双向 36 / 37 块，4 扫描，同端点合并；限权使迹由 17,912 至 9,000。
  - 检查点：Checkpoint 3.1 — Verdict: APPROVED，reviewed-by: subagent。`loop_pipeline_test` 通过，两个指定反例均通过。已确认 `LIVMapper` 的跨帧扫描编号传递代码合入，与审查草案逐字节一致。该次测试使用夹具，真实扫描编号仍需在 P1 全程回放中核验。
  - 文件：`src/sa_livo/src/loop_closure.cpp`、`src/sa_livo/src/loop_geometry.cpp`、`src/sa_livo/src/loop_weight.cpp`、`src/sa_livo/include/loop_closure.h`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/loop_pipeline_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(loop_pipeline_test)$'`。验证多来源单边、互斥支持失败拒绝、近邻独占不算 BTC 命中、关联组限权及停用后端点一致。
  - 覆盖 scenario：候选合并与错误拒绝 / 相关回环限权
  - 分系统影响：回环检索和图优化
  - 依赖：2.4
  - 估时：3 工时

- [x] 3.2 建立版本绑定的只读索引与通用三维搜索，分离运动查询和重力辅助，验证旧地图及无竖墙输入。
  - 实施证据：`validation/observability_evidence/final_ctest.log` 18/18。`CheckImmutableMapAssets`、`FallbackToSpatialSearch`、`MovingQueryContinuity` 通过。`index_preflight.log` 用冻结 C 生成并重载 66 地图块与 1,154 个 ORB 地标。
  - 检查点：Checkpoint 3.2 — Verdict: APPROVED，reviewed-by: subagent。`asset_probe.log` 证实规则立柱有两解，改用 `asset_unique.log` 的唯一解验证正例，同时保留重复房间与索引错绑、损坏的负例。
  - 文件：`src/sa_livo/include/localization.h`、`src/sa_livo/src/localization_map.cpp`、`src/sa_livo/src/gravity_search.cpp`、`src/sa_livo/src/kiss_relocalizer.cpp`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/tools/offline_mapping.cpp`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/relocalization_pipeline_test.cpp`、`src/sa_livo/tests/gravity_search_test.cpp`、`src/sa_livo/tests/relocalization_lifecycle_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(relocalization_pipeline_test|gravity_search_test|relocalization_lifecycle_test)$'`。断言错绑拒载、三维唯一结构恢复、单平面拒绝和惯性中断撤销。验证局部窗口不因重力分支开关隐式改变。
  - 覆盖 scenario：旧地图与错绑索引 / 无竖墙时仍能搜索 / 运动查询连续性
  - 分系统影响：地图读取和定位搜索
  - 依赖：3.1
  - 估时：5 工时

- [x] 3.3 实现多假设传播、等条件几何与视觉消歧、独立复核和恢复协方差变换，验证不完整搜索停发。
  - 实施证据：`validation/observability_evidence/final_ctest.log` 中 `AmbiguityAndUnknownEvidence`、`RetainVerifiedQueryImages`、`IndependentVerificationAfterSelection` 通过。红例见 `draft33_red*.log`。
  - 检查点：Checkpoint 3.3 — Verdict: APPROVED，reviewed-by: subagent。候选注入检验时序，另以真实几何匹配和视觉投票验证歧义与缺证。回放效果单列。
  - 文件：`src/sa_livo/include/localization.h`、`src/sa_livo/include/localization_state.h`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/kiss_relocalizer.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/src/hypothesis_manager.cpp`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/localization_runtime_test.cpp`、`src/sa_livo/tests/relocalization_pipeline_test.cpp`、`src/sa_livo/tests/relocalization_lifecycle_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(localization_runtime_test|relocalization_pipeline_test|relocalization_lifecycle_test)$'`。对照重复地点、缺图、超时和新视角，必须在两帧未用的独立扫描通过后才能恢复。验证外参杆臂、运动速度与方向不确定度。 验证入队后图像生命周期与旧会话失效。
  - 覆盖 scenario：重复地点与缺证 / 查询图像的时钟与会话隔离 / 消歧后使用新扫描
  - 分系统影响：重定位与状态恢复
  - 依赖：3.2
  - 估时：5 工时

- [x] 3.4 按独立完整雷达周期统计支持，分离严重失效判断，验证切片等价与恢复时序。
  - 实施证据：`validation/observability_evidence/complete_ctest.log` 18/18，包含 `FullScanSupportAndExpiry`、`ImmediateRevocationAndRecovery`、`FullScanAcrossCameraCuts`。同一圈在整圈、等分及非等分下经实际同步和惯性去畸变，扫描 ID、96 个独立网格、匹配数与 RMS 一致。缺圈不推进恢复，严重异常撤销发布。
  - 检查点：Checkpoint 3.4 — Verdict: APPROVED，reviewed-by: subagent。原夹具假设全部平面点均通过，改用整圈对照和独立残差范围。另复核 1.4 受限帧无污染、3.2 真实 IMU 断口与跨圈重复点分离、不等周期速度外推、等价搜索复用，见 `overlap_red.log`、`equiv_red.log` 与 `equiv_green.log`。
  - 文件：`src/sa_livo/include/localization.h`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/include/LIVMapper.h`、`src/sa_livo/tests/tracking_quality_test.cpp`、`src/sa_livo/tests/localization_runtime_test.cpp`
  - 风险：high
  - 验证：`ctest --output-on-failure -R '^(tracking_quality_test|localization_runtime_test)$'`。检查短扇区、缺圈、重复扇区、错误求解、回退与恢复。失效后所有受约束的输出停发，旧证据不得延长有效期。
  - 覆盖 scenario：短扇区与整圈缺失 / 严重失败立即生效
  - 分系统影响：固定地图跟踪和发布
  - 依赖：3.3
  - 估时：3 工时

## 4. P1 完整实验与独立复核

- [x] 4.1 补齐 D 和 L 对照、全量回归与独立复算，验证只报告本次采集的有限结论。
  - 收尾补充：复跑前核验 `scripts/ncd_replay.py` 三路连接与 `src/sa_livo/launch/localization.launch` 的默认复位。使用 `src/sa_livo/include/offline_clock.h` 对齐点所属区间、原始相机事件与图像轨迹时钟。已更新 `LIVMapper.cpp`、`LIVMapperLoop.cpp`、离线关联、导出、索引生成与回归测试。额外验证见 `post_review_ctest.log`、`rejected_gap.log`、`review_handoffs.log`。完整数值附表由 `validation/hawkins_v2/summarize_comparison.py` 从封存数据生成。
  - 实施证据：`validation/observability_evidence/complete_ctest.log` 18/18、`final_checks.log` 17+4 个 Python 测试、20 项摘要全部通过。`validation/hawkins_p1_20261212_1506` 的首条 IMU 接收差异被审计拒绝，修复 ROS 传输等待与扫描连续性后整批另存 `validation/hawkins_p1_20261212_repeat`。P0、P1 性能均退出 1，各自独立审计均退出 0。完整报告与 28 项冷启动明细见 `validation/hawkins_v2/observability_report.md`、`observability_tables.md`。
  - 检查点：Checkpoint 4.1 — Verdict: APPROVED，reviewed-by: subagent。证据链和复算通过。12 次同图试次及 5 组全程副本隔离，109 条支持与最终边逐条对应。扩展召回 109/137，误边与未定边为零，全局 0/4。运动起点未建立有效跟踪，性能未达标。
  - 文件：`validation/hawkins_v2/run_comparison.py`、`validation/hawkins_v2/score_runs.py`、`validation/hawkins_v2/score_loop.py`、`validation/hawkins_v2/verify.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`/usr/bin/python3 validation/hawkins_v2/test_score_runs.py`。运行 p1、audit 与全量 CTest。核对同图摘要、逐查询机会、全部试次、缺证和越界。人为换图、删一条关键证据或将全程图冒充先验必须触发拒绝。
  - 覆盖 scenario：同图定位与全程回环隔离 / 封存后独立复算
  - 分系统影响：定位、回环与复核
  - 依赖：3.4
  - 估时：4 工时
