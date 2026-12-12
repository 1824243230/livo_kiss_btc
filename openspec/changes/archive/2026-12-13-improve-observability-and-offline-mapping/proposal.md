# 退化环境前端可观测性与去程离线联合建图

变更名 `improve-observability-and-offline-mapping` · [设计](design.md) · [实施顺序](tasks.md) · [Hawkins 输入摘要](hawkins-inputs.sha256)

## Why

[Hawkins 既有实测](../../../../validation/hawkins_v2/README.md#重定位结果)的去程轨迹平移 ATE RMSE 为 1.669 m，P95 为 3.779 m，[144 个子图没有回环](../../../../validation/hawkins_v2/outbound/mapping/backend_summary.json)，四次冷启动均发布过位姿，全局验收 0/4，239 s 片段末段降级。[去程记录](../../../../validation/hawkins_v2/outbound/mapping/livo_quality.csv)中 1,274 个有匹配的帧有 1,273 帧六个方向门控均为 1。去程全部 1,275 帧中 904 帧视觉权重为零。需分开验证方向判断、地图一致性和定位消歧的贡献。

## What Changes

1. **P0 实时前端。** 保留实时里程计，按方向评估几何与视觉信息，跟踪偏置和不确定度。让在线体素、子图与导出共享同一帧的质量结论。
2. **P0 去程离线联合建图。** 使用去程原始观测重新优化轨迹和跨帧地标，在零回环条件下也可执行。逐点重建、校验和冻结地图。用原定位器先完成新旧地图对照。
3. **P1 回环与鲁棒重定位。** 在 P0 证据封存后增加多源回环复核、三维 KISS-Matcher 粗配准、small_gicp 精配准、多假设时序消歧和完整扫描跟踪质量判断。另做同图对照，禁止回程修图。
4. **仅作 Hawkins Long Corridor 局部验证。** 固定已有切片。真值仅供独立评分，合成夹具只检验算法性质。每项失败、缺证和性能退化均进入报告。

## Capabilities

### New Capabilities

- `offline-mapping` 负责去程观测追溯、无回环联合求解与校正轨迹重建。
- `hawkins-evaluation` 负责单数据集的输入边界、消融和可复算的逐组判定。

### Modified Capabilities

- `mapping-odometry` 增加可选的方向性观测融合、视觉局部质量和帧级准入。
- `prior-map` 增加同版本地图冻结、可选索引核验和故障回退。
- `loop-closure` 增加可信子图、多源候选和共享支持复核。
- `fixed-map-localization` 增加运动查询、多假设复核、恢复不确定度和按完整扫描判断支持度。

## Impact

复用 ROS 1、catkin、Ceres、Eigen、PCL、OpenCV、BTC、KISS-Matcher 和 small_gicp。保持现有话题、服务、TF、默认参数语义、旧 PCD + YAML 和旧报告可用。增加独立离线可执行程序与实验入口，CPU、内存、存储及查询延迟均需实测。新增选项默认关闭。

## 系统工程影响评估

| 项目 | 判断 |
|---|---|
| 影响哪些分系统 | SA-LIVO 前端、离线建图、回环、固定地图、定位和验证。上述四项既有能力各自追加独立场景。新增两个能力分别拥有联合求解和 Hawkins 验收。原有 sensor-input、bag-preparation 继续负责输入，ncd-acceptance 只负责原协议，均不改。 |
| 整体性能预期变化 | 同机 1× 去程回放不积压、不新增丢帧。最终去程平移 RMSE 和 P95 目标同时低于同期基线，历史参照 1.669 m 和 3.779 m。四段全局通过数目标从 0/4 提至 4/4，错误有效位姿为零。分别报告达成与否。 |
| 这是局部优化还是全局协调 | 全局协调。先隔离前端、离线求解的精度贡献，再用同一冻结地图评估定位。实时输出不等待离线计算。 |
| 如果是局部优化，对全局失调的风险 | 门控过严可能靠少发位姿改善误差。整段记录覆盖、错误有效位姿、最长中断与 239 s 末态。重复匹配可能造成虚假高置信度，须核对观测来源和独立后续证据。 |
| 完整形状与裁剪记录 | 包含实时与离线主路径、无回环、传感器失效、歧义、超时、版本错配、可配置回退、单元及回放测试。按用户要求暂缓跨数据集验证，只有一个实测场景，结论不外推。不加外部定位源，不以回程或真值约束去程。 |
| 预期行为模型 | 只交付去程数据即可得到连续里程计和一份核验通过的固定地图，失败时原地图保持不变。对四次无初值启动，各自在 30 s 内开始连续正确跟踪 5 s，每个有效位姿 ≤0.5 m、≤5°。证据不足时保留未通过或缺证结论，定位失败不污染地图。 |
| 与既有架构/风格的遵循关系 | 使用已有单次联合更新、只读地图、独立复核、分目录回放和独立评分。以独立离线工具复用已有求解依赖，不启用与 BTC 互斥的着色平滑模式。 |

**权衡与假设。** 用户已选择实时里程计加去程结束后优化。用额外的离线耗时换取跨帧复核。歧义或持续失观时优先拒绝错误全局位姿，拒绝也计入可用性损失。沿用历史参考刚体与 IMU 重合的评分假设，必须披露该限制。探索中的更高精度指标仅作研究目标，保留原全局判据。开关、资源预算和诊断阈值随实验清单冻结。

change-scope: scope-large

## caller impact 分析

| 类别与风险 | 变更点、现有调用方和兼容处理 |
|---|---|
| ① 公共符号、② 接口 | 保留现有公开函数签名、消息字段及服务语义。新内部记录与算法以独立入口或私有辅助函数接入，旧调用仍走原路径。 |
| ③ 高危，前端装配 | `src/sa_livo/src/LIVMapper.cpp:815,1062,1252`、`src/sa_livo/src/voxel_map.cpp:1084`、`src/sa_livo/src/LIVMapperLoop.cpp:77` 需适配模式选择与准入传递。默认分支及固定地图禁止写入的检查保持。 |
| ③ 高危，离线程序与子图 | `src/sa_livo/CMakeLists.txt:78–82,121` 追加独立目标，新增 `src/sa_livo/tools/offline_mapping.cpp` 无旧调用方。`src/sa_livo/src/loop_closure.cpp:218,454` 适配质量与来源，旧导出器保持兼容。 |
| ③ 高危，定位装配 | `src/sa_livo/src/localization_map.cpp:165`、`kiss_relocalizer.cpp:232`、`localization_manager.cpp:337,386`、`LIVMapperLocalization.cpp:338`（同目录）需接入索引、候选复核和新鲜扫描检查，默认模式兼容。 |
| ③ 高危，查询与恢复 | `src/sa_livo/src/LIVMapperLocalization.cpp:226,273–284` 清除图像前按查询保留可选只读快照，经 `src/sa_livo/include/localization.h:129–135` 的内部数据通道交付。`src/sa_livo/src/localization_manager.cpp:201` 解耦重力开关和局部窗口。恢复调用方 `LIVMapperLocalization.cpp:298` 与 `src/sa_livo/include/localization_state.h:6` 同步处理方向协方差。旧模式仍允许不附图像。 |
| ③ 高危，输入与采集 | 新增 `validation/hawkins_v2/run_comparison.py` 按阶段投影清单。底层 `validation/hawkins_v2/localize.py:12–18,30–37` 与 `scripts/ncd_replay.py:78,91` 使用同源显式路径与启动参数，保留无清单时的旧默认。 |
| ③ 高危，地图传参 | `src/sa_livo/launch/localization.launch:2–3,31–32` → `src/sa_livo/src/LIVMapperLocalization.cpp:12,51` → `src/sa_livo/src/localization_map.cpp:218,247` 沿用原接口。新入口显式注入同一版本 PCD 与 YAML，核对生效参数和加载前后摘要，错绑不回退。 |
| ③ 高危，评分与复核 | `validation/hawkins_v2/` 下 `score_runs.py:140–150`、`verify.py:49–56,213,223–231` 需适配清单映射的地图、轨迹、片段与计划。仅在 L 组复核全程图。`score_loop.py:17,235–241` 的参考路径在评分进程显式给出，独立审计同源校验。旧入口继续按原目录复核。 |
| ④ 数据流 | 质量记录、优化轨迹、地图附属索引、评分证据写入新运行目录。旧文件原样保留。附属索引与地图、标定、参数摘要绑定，旧地图可仅用几何路径。 |

高危标记用于实施时逐项检查装配与兼容性。本次只规划已确认的可选功能，所有外部默认契约保持，未授权数据迁移或替换现有地图。

## Scenario→Test 覆盖账本

每行对应同名规格中的输入和预期结果。🔴 表示计划在既有测试文件中新增的具名测试，实施后须执行行为断言并核对反例，再登记为通过。共 29 个场景。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 切片冻结与输入隔离 | 禁止回程与真值泄漏 | `validation/hawkins_v2/test_score_runs.py` | `test_freeze_and_isolate_outbound` | 1.1 | 🟢 |
| 切片冻结与输入隔离 | 实测范围与起点冻结 | `validation/hawkins_v2/test_score_runs.py` | `test_one_recording_four_trials` | 1.1 | 🟢 |
| 方向性观测质量与更新 | 弱方向与互补约束 | `src/sa_livo/tests/estimation_result_test.cpp` | `DirectionalSupport` | 1.2 | 🟢 |
| 方向性观测质量与更新 | 噪声重复与量纲变换 | `src/sa_livo/tests/estimation_result_test.cpp` | `NormalizedSupportInvariant` | 1.2 | 🟢 |
| 方向性观测质量与更新 | 传播失效与旧路径 | `src/sa_livo/tests/estimation_result_test.cpp` | `RejectInvalidPriorAndReplayLegacy` | 1.2 | 🟢 |
| 视觉局部质量与偏置诊断 | 局部遮挡和完全失效 | `src/sa_livo/tests/estimation_result_test.cpp` | `LocalVisualEvidence` | 1.3 | 🟢 |
| 视觉局部质量与偏置诊断 | 偏置与动态加速度 | `src/sa_livo/tests/replay_runtime_test.cpp` | `BiasAndGravityTrace` | 1.3 | 🟢 |
| 分离里程计输出与永久地图准入 | 部分退化期间暂缓入图 | `src/sa_livo/tests/replay_runtime_test.cpp` | `QualityAdmissionAndContinuity` | 1.4 | 🟢 |
| 子图采用前端准入结论 | 暂缓帧不生成回环证据 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `RespectFrameAdmission` | 1.4 | 🟢 |
| 去程观测与初值隔离 | 重复观测与同源约束 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `UniqueObservationSupport` | 2.1 | 🟢 |
| 去程观测与初值隔离 | 时间或标定不连续 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `RejectBrokenIntervals` | 2.1 | 🟢 |
| 零回环条件下的联合求解 | 零回环恢复可观运动 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `NoLoopJointRecovery` | 2.2 | 🟢 |
| 零回环条件下的联合求解 | 弱方向与真实转弯 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `PreserveTurnsAndNullspace` | 2.2 | 🟢 |
| 最终轨迹与点云一致 | 子图内运动变化 | `src/sa_livo/tests/loop_map_export_test.cpp` | `RedeskewAtPointTime` | 2.3 | 🟢 |
| 离线地图整体验收与冻结 | 中断不替换旧地图 | `src/sa_livo/tests/loop_map_export_test.cpp` | `PublishCompleteMapOnly` | 2.3 | 🟢 |
| 分离建图与定位贡献 | 单变量建图消融 | `validation/hawkins_v2/test_score_runs.py` | `test_paired_map_comparison` | 2.4 | 🟢 |
| 分离建图与定位贡献 | 全局判据与末段分列 | `validation/hawkins_v2/test_score_runs.py` | `test_global_verdict_and_tail` | 2.4 | 🟢 |
| 多源候选与共享支持 | 候选合并与错误拒绝 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `MergeProposalsRetainProvenance` | 3.1 | 🟢 |
| 多源候选与共享支持 | 相关回环限权 | `src/sa_livo/tests/loop_pipeline_test.cpp` | `BoundSharedLoopInformation` | 3.1 | 🟢 |
| 固定地图可选附属数据 | 旧地图与错绑索引 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `CheckImmutableMapAssets` | 3.2 | 🟢 |
| 可选三维搜索与运动查询 | 无竖墙时仍能搜索 | `src/sa_livo/tests/gravity_search_test.cpp` | `FallbackToSpatialSearch` | 3.2 | 🟢 |
| 可选三维搜索与运动查询 | 运动查询连续性 | `src/sa_livo/tests/relocalization_lifecycle_test.cpp` | `MovingQueryContinuity` | 3.2 | 🟢 |
| 多假设时序消歧与独立复核 | 重复地点与缺证 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `AmbiguityAndUnknownEvidence` | 3.3 | 🟢 |
| 多假设时序消歧与独立复核 | 查询图像的时钟与会话隔离 | `src/sa_livo/tests/localization_runtime_test.cpp` | `RetainVerifiedQueryImages` | 3.3 | 🟢 |
| 多假设时序消歧与独立复核 | 消歧后使用新扫描 | `src/sa_livo/tests/relocalization_lifecycle_test.cpp` | `IndependentVerificationAfterSelection` | 3.3 | 🟢 |
| 完整扫描与跟踪有效性 | 短扇区与整圈缺失 | `src/sa_livo/tests/tracking_quality_test.cpp` | `FullScanSupportAndExpiry` | 3.4 | 🟢 |
| 完整扫描与跟踪有效性 | 严重失败立即生效 | `src/sa_livo/tests/localization_runtime_test.cpp` | `ImmediateRevocationAndRecovery` | 3.4 | 🟢 |
| 单场景结果复核 | 同图定位与全程回环隔离 | `validation/hawkins_v2/test_score_runs.py` | `test_full_loop_isolation` | 4.1 | 🟢 |
| 单场景结果复核 | 封存后独立复算 | `validation/hawkins_v2/test_score_runs.py` | `test_limited_evidence_replay` | 4.1 | 🟢 |

## 方案独立审查

### 范围与证据

按 `scope-large` 复核 `proposal.md`、`design.md`、`tasks.md` 和 6 份规格增量，对照现有源码、规格、Hawkins 运行记录及输入包。

- **高内聚与低耦合。** D1–D6 区分前端估计、离线求解、地图冻结、回环、只读定位和评分。数据单向传递，未发现循环依赖。实时输出无需等待离线求解。
- **A 需求与范围。** P0 先验证方向性融合和零回环联合建图，封存后再开展 P1。仅使用 Hawkins 一次采集，去程建图隔离回程和真值，全程回环实验独立。历史切片来源已披露。
- **B 预期行为。** D7 可逐组比较实时延迟、丢帧、轨迹误差与有效覆盖。四段冷启动保留 30 s 内开始连续正确跟踪 5 s、间隔不超过 0.5 s、任一有效位姿超过 0.5 m 或 5° 即失败的判据。历史全局成绩为 0/4。
- **C 取舍与可逆性。** 新模式默认关闭，冻结版本独立发布，失败保留旧地图。研究目标与严格验收分列，未发现须迁移旧数据或放弃兼容性的决策。
- **D 调用方与全局接入。** `proposal.md:54–62` 覆盖公共签名、接口、高危装配和数据流。核对了前端准入、重定位图像、地图加载、评分与复核的同源传参及错绑拒绝路径。
- **三向闭合。** 逐项核对 16 项需求、29 个场景、13 项任务和 29 个具名测试，10 个目标测试文件均存在，无遗漏或重复映射。测试均待实现。
- **实跑校验。** `OPENSPEC_TELEMETRY=0 ~/.local/bin/openspec validate improve-observability-and-offline-mapping --type change --json` 返回 `valid=true`、`issues=[]`。`sha256sum -c` 核验 20 项输入摘要全部一致。

### Issues

1. **[warning，已修正]** `validation/hawkins_v2/verify.py:213,224` 独立解析旧轨迹和计划。建议采集、评分与复核使用同一运行清单，已纳入 `proposal.md:59–61` 和 D6。
2. **[warning，已修正]** 实读去程包发现末圈最晚点比末条 IMU 晚约 2.96 ms。建议区分切片边缘无支撑和内部断口，已纳入 D4、`specs/offline-mapping/spec.md:18–21` 和任务 2.1。
3. **[warning，已修正]** `src/sa_livo/src/LIVMapperLocalization.cpp:273–284` 在提交查询前清除图像。建议先保留有界只读快照并隔离会话，已纳入 D5、任务 3.3 和 `RetainVerifiedQueryImages`。
4. **[warning，已修正]** `src/sa_livo/src/localization_manager.cpp:80–88` 使用两组恢复条件。建议区分降级后的 0.5 s 与重定位后的至少 10 帧且持续至少 1.0 s，D5 已与实测参数一致。

### Verdict
APPROVED
reviewed-by: subagent
未发现未解决的 critical。审查通过仅表示方案具备实施条件，算法精度、实时性和四段定位成绩仍待实现后验证。

## 实际系统工程影响 vs 预期

**2026-12-13 归档结论**　完成了前端与离线建图实现、同图定位对照及独立复算。Hawkins 单次采集未达到整体建图改善、回环召回与全局重定位目标。新增路径保持默认关闭。下表只使用[本变更实验报告](../../../../validation/hawkins_v2/observability_report.md)和[审查后独立复跑](../../../../validation/hawkins_v2/observability_postreview.md)，不合并后续变更的实验。

| 对照项 | 实测与判断 |
|---|---|
| 实际影响的分系统 | 实时建图、离线求解、先验地图、回环、固定地图定位和 Hawkins 评估六项能力均有交付。对原有四份规格只追加要求，保留里程计时间与坐标系、地图与标定配对、定位只读、独立复核和回环证据去重等约束。传感器输入、数据准备及原 NCD 验收协议保持原状。 |
| 实际整体性能变化 | 1 倍速去程三组各发布 1,275 帧，无新增丢帧或持续积压。原前端到改进前端的平移 RMSE 从 1.669 降到 1.514 m，P95 从 3.779 降到 3.454 m。离线优化后为 1.704 和 3.586 m，未同时优于原前端。扩展回环命中 109/137，零错误边，召回 79.6%，距 80% 差一次命中。新定位模式两批各为 0/4。 |
| 全局协调情况 | 去程完成后用其原始观测进行联合求解，离线阶段用时 27.33 秒，实时里程计无需等待。固定地图与索引按版本复核，定位不回写地图，全程回环副本独立评分。跨系统核验及封存复算通过，详见[实施核验](verification.md)。 |
| 局部优化的实际全局影响 | 前端增加质量判断后，在线延迟 P95 从 19.54 增至 21.49 ms。由改进前端到离线结果，5 秒相对平移 RMSE 从 0.309 降至 0.270 m，首尾相对平移误差却从 9.683 增至 16.549 m。局部残差下降不能证明长程航向和位置得到修正。 |
| 预期行为模型验证 | 去程独立建图、无回环求解、版本冻结和失败回退得到验证。四段均在 30 秒内开始连续 5 秒正确跟踪的预测未成立。审查后复跑的静止段 323 帧全部超限，155 s 和 239 s 无有效发布。205 s 首次发布在 33.096 秒，误差 50.626 m、177.399°，63 帧全部超限。无法据此认定 239 s 末段跟踪问题已消除。 |

**副作用与模型修正**　205 s 的局部配准 RMSE 为 0.109 m，重叠率为 98.2%，仍发生反向误定位。后续预测需分别检验长期偏置与弱方向、正确候选召回、正反向竞争、查询期间局部运动以及最终全局误差。局部拟合与跟踪状态不足以证明全局位姿正确。

**场景、任务与测试**　[覆盖记录](../../../../validation/observability_evidence/post_ledger.log)核对了 16 项要求、29 个场景、13 项任务和 29 个具名测试，三向闭合，无孤立项或不适用项。测试覆盖预期输出和状态变化，反例可以推翻断言，检查落在运行行为和实际产物上。相机时间边界和失败后撤销发布均先复现缺陷，再由[独立复审](reviews/20261212-154147-closing.md)核对修复。测试通过不改变实测失败判定。

**原始需求与取舍**　按原要求交付实时里程计、去程结束后离线优化和固定地图验证。保持每帧 0.5 m、5° 的全局判据，拒绝发布计入可用性损失。历史切片边界保持冻结，求解只读去程传感器和标定，真值仅供评分。参考刚体与 IMU 重合的假设没有独立校准。尚不能据此推荐切换先验或宣称跨环境通用。
