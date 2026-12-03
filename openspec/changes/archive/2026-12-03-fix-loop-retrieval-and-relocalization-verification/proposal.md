# NCD 回环检索、地图精度与固定地图重定位复核

## Why

第一轮完成 8 项修复。Easy 并联组最终 30 条边均正确，却只命中 24/90 个查询，导出地图留出 P95 为 14.14 cm、1.19°。无回环时高度 P95 已达 12.552 cm。Medium 在两张地图上 30 s 均为 0/4 完成，240 s 均为 4/4 完成，65 s 仍有两个相隔 35.63 m 的地点存活。尚待判别的是候选在哪一步丢失、边测量使地图形变多少、重复计算能省多少，以及图像是否足以区分相似地点。第二轮在本 change 中新增 10 项任务，用独立对照判断每项改动是否值得采用。[第一轮验收](../../../../src/sa_livo/Log/ncd_loop_repair/final-score/report.json) · [实施与收尾记录](tasks.md)

**第一轮立项依据**

Easy 查询 156 的真实历史目标 70 已通过点云配准和里程计创新检查，却在候选排序时被丢弃。同一批边仅更换坐标原点，相邻确认结果也会改变。固定地图定位中，连续两帧向同一方向修正 0.30 m 或 0.45 m，仍能通过默认 0.20 m 门槛对应的复核路径。这些案例已纳入第一轮回归。[原始候选记录](../../../../src/sa_livo/Log/ncd_stage2/cam0-01/btc-final-worker/original/candidates.csv) · [回环后端](../../../../src/sa_livo/src/loop_closure.cpp) · [生产复核](../../../../src/sa_livo/src/localization_manager.cpp)

## What Changes

**第二轮拟交付**

- 在 Easy 上，对 BTC 的多角点初值和独立的近邻点云测量做四组配对实验。把召回损失定位到具体阶段，并核对增加的边对实际导出地图的影响。
- 对同一批端点，独立验证正逆向测量，分别估计方向权重、限制共享观测边的累计权重。无回环高度单列，用高精度锚点、去畸变、重力与外参的独立对照检验归因。
- 在 Medium 上核对残余点集复用与覆盖，实验有证明的区域排除。为完整几何搜索后仍存活的地点增加可选离线 cam0 复核，分别报告纯几何结论和视觉辅助结论。
- 固定第一轮的两张地图、两档预算和四个起点，另配对复验本轮预登记的导出图，复算耗时与认证资格。外部独立静止或困难样本缺失时保留原始分母和缺证原因。

**第一轮已交付**

- 使 BTC 的有效描述子对与同条件穷举一致。让满足三角形数的假设参与排序，首选被几何或里程计检查拒绝时继续验证备选。
- 在同一物理锚点比较相邻回环校正，使图边确认对世界系原点和朝向不敏感。
- 在生产静止重定位中逐帧核对预测与精配准，统一搜索覆盖状态的判定。在离线运动实验中验证远距离消歧与重复使用固定地图配准索引的效果。
- 用同一批冻结 NCD 输入比较旧版和修复版，分别评定召回、导出地图精度、地点消歧及耗时。

## Capabilities

### Modified Capabilities

本轮继续扩展下列三项既有能力。回环能力规定初值、独立点云测量和权重。固定地图定位能力规定离线复用与保守排除。NCD 验收能力规定时间口径、高度、配对消融、离线视觉及预算认证。以下为第一轮增量。

- `loop-closure` 增补历史匹配的完整性、候选递补和相邻确认的坐标不变性。
- `fixed-map-localization` 增补候选相对预测的逐帧复核和独立于诊断开关的搜索完成判定。
- `ncd-acceptance` 增补第一轮修复的配对回归、搜索预算和配准索引等价性验证。采用新增需求标题，可与前一 change 的实验规范分别合并。

## Impact

第二轮的预期行为、调用方和风险见下方第二轮评估。第一轮改动集中在 BTC、回环后端、KISS 适配层和定位状态机，以及它们的回放工具与测试。运行时只使用传感器、里程计和先验地图，真值保留在独立评分器。前一 change 提供冻结输入和历史对照，本提案不以归档该 change 为前置条件。[前一阶段的实际结果](../../improve-ncd-map-accuracy-and-motion-relocalization/tasks.md)

## 系统工程影响评估

### 第一轮

| 项目 | 预期与判据 |
|---|---|
| 影响哪些分系统 | 上述三项均归入既有能力。BTC 提议，后端验证并入图，定位状态机决定恢复，NCD 工具独立计分。 |
| 整体性能预期变化 | 在冻结的旧候选上，第 156 个查询应让合格的目标 70 获得验证机会。对同一冻结图做刚体换系，确认边端点应完全相同。生产入口遇到符合既有歧义判据的地点或搜索覆盖未完成时，可提交的唯一位姿数为零；离线运动复核后仍有多个地点存活时也须报告歧义。 |
| 全局协调与风险 | 产生更多候选会增加耗时，真重访也可能拉偏地图。报告按 90 个查询计召回，按唯一边计精确率，同时核对实际导出的地图和搜索工作量。 |
| 预期行为模型 | Easy 用完整 90 行和固定标定检验召回 ≥50%、零误边等原协议，以及留出 P95 ≤0.10 m 且 ≤1°。Medium 单列旧 155 s 挑战、65 s 双地点、已知单地点正例和四个 30 s 起点。性能目标以实测判定。 |
| 与既有架构的遵循关系 | 沿用静止启动、两帧验证、恢复期跟踪和位姿有效性发布规则。运动查询留在离线工具。首次检索、相邻确认与优化入图分别记录；前端高度偏差和标定校准属独立问题。 |

## caller impact 分析

### 第一轮

| 变更点 | 已知调用方与预期适配 |
|---|---|
| 公共符号与装配点（高危） | BTC 新增多候选入口。单候选签名、失败哨兵和时间排除语义继续支持独立示例。生产后端与冻结回放显式切换，多提议来源共享单边选择器。[BTC 接口](../../../../src/btc_descriptor/include/btc.h#L335) · [独立示例](../../../../src/btc_descriptor/example/place_recognition.cpp#L199) · [生产调用](../../../../src/sa_livo/src/loop_closure.cpp#L179) · [回放调用](../../../../src/sa_livo/tools/ncd_btc_replay.cpp#L90) |
| 装配点和返回值语义（高危） | KISS 的普通和诊断入口消费同一覆盖判定，生产的成功标记只用于完整且通过消歧的匹配。离线调用方可取回未完成搜索的诊断候选。状态机、回放和缓存生命周期分别验证。[KISS 入口](../../../../src/sa_livo/src/kiss_relocalizer.cpp#L156) · [生产匹配调用](../../../../src/sa_livo/src/localization_manager.cpp#L196) · [恢复提交](../../../../src/sa_livo/src/LIVMapperLocalization.cpp#L248) · [运动实验](../../../../src/sa_livo/tools/ncd_motion_match.cpp#L204) |
| 数据流 | 图回放须能接收逐来源有序的全部测量，与在线后端共用选择和确认逻辑。新记录带版本，旧记录继续可复算。ROS 消息、话题、配置格式及先验地图文件沿用现有契约。[回放组装](../../../../scripts/ncd_loop_study.py#L95) · [图回放](../../../../src/sa_livo/tools/ncd_loop_graph.cpp#L79) |

## 第二轮系统工程影响评估与调用方

| 变更点 | 调用方、取舍与验收 |
|---|---|
| 公共入口、装配点（高危） | BTC 单结果调用、在线回环、冻结点云回放与图回放沿用旧入口和记录。在线和冻结回放均按来源传入实验开关，传递预算、点云测量及支持来源。独立近邻先检查源和历史目标的点云完整性，溢出部分图和缺证旧输入排除检索。核对在线与回放的拒绝、停止与入图端点。关闭实验开关要复现第一轮并联组。 |
| 数据文件和评分语义（高危） | 子图导出、图组装、Easy 评分器和 Medium 地图加载器按版本识别锚点时钟与地图资产。旧文件按封存口径读取。未知来源单列。真值、圈号和机会标签仅进入独立评分。 |
| 性能与地图精度 | 检索在全部 90 个查询上争取至少 45 个命中、零错边。独立报告地图平移和转角 P95 是否同时达到 0.10 m、1°。增加精配准可能耗时，限权可能减少有效约束，因此记录实际计算和整图形变。 |
| 离线搜索、返回值（高危） | KISS 地图目标准备和运动回放消费可追溯的工作记录。第一轮两图及本轮 D 主组图分别以 30 s 内完成 4/4 为工程目标，以 240 s 充分覆盖作等价性对照。未覆盖时保持 incomplete；65 s 与 85 s 检验竞争地点是否被误删。 |
| 视觉与下游状态 | 地图构建工具产生与特定地图绑定的可选资产，离线运动工具输出逐地点证据。几何歧义、视觉消歧和绝对成功分别计分。生产继续使用原标定、静止启动与既有提交规则。 |

## Scenario→Test 覆盖账本

下表记录专项验证进度。🟢 表示具名测试已实际通过，🔴 表示待验证。测试路径以工作区根目录为基准。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 有效描述子对的检索 | 跨格边界与穷举一致 | src/sa_livo/tests/loop_pipeline_test.cpp | `btc_bucket_matches_oracle` | 1.1 | 🟢 |
| 回环候选递补 | 低支持首选与合格备选 | src/sa_livo/tests/loop_pipeline_test.cpp | `eligible_btc_hypothesis_reaches_backend` | 1.2 | 🟢 |
| 回环候选递补 | 首选精配准失败后递补 | src/sa_livo/tests/loop_pipeline_test.cpp | `fallback_after_geometric_rejection` | 1.2 | 🟢 |
| 相邻确认的坐标不变性 | 整体刚体换系与不一致边 | src/sa_livo/tests/loop_pipeline_test.cpp | `adjacency_is_frame_invariant` | 1.3 | 🟢 |
| 逐帧验证原始候选 | 两帧向同一方向超限 | src/sa_livo/tests/relocalization_lifecycle_test.cpp | `reject_common_large_correction` | 2.1 | 🟢 |
| 逐帧验证原始候选 | 小修正与有效跟踪 | src/sa_livo/tests/relocalization_lifecycle_test.cpp | `accept_bounded_anchor_corrections` | 2.1 | 🟢 |
| 搜索覆盖参与定位决定 | 残余未覆盖或预算到期 | src/sa_livo/tests/ncd_search_trace_test.cpp | `incomplete_search_with_and_without_trace` | 2.2 | 🟢 |
| 搜索覆盖参与定位决定 | 完整搜索的唯一地点与歧义 | src/sa_livo/tests/relocalization_pipeline_test.cpp | `complete_unique_and_ambiguous_places` | 2.2 | 🟢 |
| 配准索引复用的等价性 | 同图多种子与换图 | src/sa_livo/tests/ncd_cache_test.cpp | `refinement_context_equivalence_and_invalidation` | 2.3 | 🟢 |
| Easy 修复前后配对回归 | 冻结查询与实际导出地图 | src/sa_livo/tests/test_ncd_accuracy.py | `test_paired_loop_repair_report` | 3.1 | 🟢 |
| Medium 修复前后配对回归 | 旧错解与长基线双地点 | src/sa_livo/tests/test_ncd_hypotheses.py | `test_frozen_alias_and_positive_controls` | 3.2 | 🟢 |
| Medium 修复前后配对回归 | 四起点搜索预算和认证资格 | src/sa_livo/tests/test_ncd_hypotheses.py | `test_budget_and_certification_are_independent` | 3.2 | 🟢 |
| 锚点时标精度与历史评分兼容 | 精确锚点与旧口径配对评分 | src/sa_livo/tests/test_ncd_accuracy.py | `test_submap_stamp_dual_scoring` | 4.1 | 🟢 |
| BTC 共识角点位姿与有限候选送检 | 共识角点重估与退化回退 | src/sa_livo/tests/loop_pipeline_test.cpp | `consensus_refit_uses_distinct_corners` | 4.2 | 🟢 |
| 里程计邻域的独立点云测量 | 独立近邻产生点云边测量 | src/sa_livo/tests/loop_pipeline_test.cpp<br>src/sa_livo/tests/test_ncd_accuracy.py | `nearest_registration_requires_cloud_evidence`<br>`partial_cloud_is_excluded_by_both_sources`<br>`test_replay_enforces_cloud_integrity_for_all_sources` | 4.3 | 🟢 |
| 基于独立观测的回环信息分配 | 方向不确定性与相关边的累计权重 | src/sa_livo/tests/loop_pipeline_test.cpp | `directional_weight_bounds_correlated_edges` | 4.4 | 🟢 |
| 无回环垂向误差的单变量归因 | 无回环高度的归因与独立对照 | src/sa_livo/tests/test_ncd_accuracy.py | `test_height_controls_keep_missing_evidence` | 4.5 | 🟢 |
| 检索因素与回环边权的独立消融 | 四组检索与固定端点地图消融 | src/sa_livo/tests/test_ncd_accuracy.py | `test_loop_factorial_and_fixed_edge_ablation` | 4.6 | 🟢 |
| 残余点集的等价复用与完整覆盖 | 同内容残余工作复用与覆盖登记 | src/sa_livo/tests/ncd_search_trace_test.cpp | `residual_cache_preserves_all_logical_jobs` | 5.1 | 🟢 |
| 离线搜索的可证明区域排除 | 保守排除证明与预算回退 | src/sa_livo/tests/ncd_search_trace_test.cpp | `bounded_pruning_requires_full_pose_domain` | 5.2 | 🟢 |
| 离线多地点的 cam0 视觉复核 | 多地点视觉证据与缺证退回歧义 | src/sa_livo/tests/test_ncd_hypotheses.py | `test_visual_competition_requires_distinguishing_evidence` | 5.3 | 🟢 |
| 搜索预算、独立留出与定位认证 | 四起点预算与独立留出的认证边界 | src/sa_livo/tests/test_ncd_hypotheses.py | `test_budget_holdout_and_static_certification` | 5.4 | 🟢 |

## 第一轮方案评审

范围为 scope-large，涉及回环、定位与独立评分。评审后补全了冻结回放的候选传递与停止条件，区分了生产质量歧义和运动复核多地点存活，增加同目标与跨目标的三角形支持数对照，并补齐单候选及生产匹配调用方。

### 第一轮评审结论

APPROVED  
reviewed-by: subagent

四项问题均已关闭。在线与冻结回放共用按来源和排名递补的规则，在首个通过几何与创新检查的候选处停止。生产与离线运动的歧义判据已分别明确。同目标及跨目标的 5/9 支持数对照均已列入任务，兼容调用方已补齐。

OpenSpec 严格校验通过，12 个规范场景均对应具名测试。实施结果、真实数据指标及整仓测试限制见 [实施记录](tasks.md)。

## 方案评审

第二轮按 scope-large 对三项能力及其调用方进行独立方案复审。首次审阅指出一项阻塞及两项警告。修订后，源、目标子图分别核对完整性，封存的零丢帧回执可用于旧输入；四组实验固定主额度 2，额度 1 单列；在线和回放按来源验证单开一个因子时另一来源的原始测量一致。

### Verdict

APPROVED  
reviewed-by: subagent

复审结论为 critical 0 项、warning 0 项。Medium 在第一轮两张地图配对复验后，另评预登记的 D 主组 0.25 导出图。三份规范的 22 个场景均已关联具名测试。第一轮 12 个场景及第二轮 10 个场景均已登记运行证据。两轮共完成 18 项任务。第二轮 Easy 和 Medium 的两次独立评分各自逐字节一致，回环精确性、地图精度、30 s 搜索与认证资格的分项判定见[实施记录](tasks.md)。

## 实际系统工程影响 vs 预期

| 复盘项 | 实际结果 |
|---|---|
| 实际影响的分系统 | BTC 检索、回环配准与位姿图、KISS 固定地图搜索和静止复核、锚点导出及 NCD 离线验收均有交付。真值隔离由搜索回执和独立评分复核。主规范中的静止资格、恢复及发布规则继续适用，长期运动复核和视觉消歧适用于离线研究协议。 |
| 实际整体性能变化 | Easy 原并联命中 24/90、零错边。改进 BTC 命中 27/90、零错边。独立近邻与两项并联均命中 89/90，各有 22 条错边。四图留出分别为 14.14 cm、1.19°，14.21 cm、1.21°，12.03 cm、1.18°，12.44 cm、1.19°。Medium 在 30 s 完成 0/60，在 240 s 完成 60/60。 |
| 整体协调与局部改进 | 回环改动贯穿点云资格、候选检索、几何测量、相邻确认与图优化。在线与冻结处理使用同一逐图资格并通过残缺子图对照。残余特征复用减少重复提取，60 对充分预算对照的覆盖、候选和决定等价。 |
| 局部优化的全局影响 | 近邻增加的 22 条错边中，21 条违反地点标签。固定边及测量后三种权重的地图留出平移 P95 为 12.53、15.19、14.85 cm。无回环高度 P95 已有 12.55 cm，物理归因待独立观测。复用的耗时收益因图和缓存状态而异，保守排除在实测地图上可证明跳过的尺度为零。 |
| 预期行为模型验证 | 穷举、候选递补、刚体换系、逐帧超限拒绝、搜索完整性和歧义分类均经验证。性能模型需纳入地点一致性、地图留出精度和未覆盖工作。Easy 四组均未达到回环及地图目标。Medium D 图在 65、155 s 各有两个几何存活地点，cam0 未能消歧。原 1,556 个窗口中合格静止起点为零，独立困难留出缺失，三图留出同时超出 10 cm 和 1°，静止成功率与运动绝对定位成功率均为 `null`。 |

- **原始需求与权衡。** 完成了检索与复核缺陷修复、回环边与无回环高度的分项测量，以及运动重定位的受控研究。宽松候选对召回有收益，也引入地点错配。验收继续要求召回至少 45/90 且零错边，未覆盖或歧义的定位结果保留原分类。该权衡已由现有门槛和实验开关处理。
- **额外发现。** 收尾发现残缺 PCD 可被冻结 BTC 分支接受。修复后四种来源共 12 次残缺或缺证对照均排除候选，4 次有证旧资产均通过，正式 181 子图六种回放的 33 份输出逐字节一致。全仓 CTest 为 13/15，两个既有失败缺少 `validation_replay_worker` 和 `validate_loop_localization`。[完整性对照](../../../../src/sa_livo/Log/ncd_round2/integrity-controls/checks.json) · [全仓日志](../../../../src/sa_livo/Log/ncd_round2/ctest-integrity-final.log)
- **场景覆盖。** 22 个场景与 18 项任务三向闭合，无孤儿和 `N/A` 条目。断言检查真实返回值、状态与图边，覆盖规定的正反行为。撤掉格子跨界候选、完整性或认证门槛的检查会改变穷举、残缺端点或超时与缺证对照的观察结果。逐查询结果、导出地图和预算矩阵复验了跨环节契约。专项 56/56，Easy 与 Medium 各自的两次评分逐字节一致。[独立复审](reviews/20261203-155258-closing.md) · [Easy 评分](../../../../src/sa_livo/Log/ncd_round2/easy-integrity-first/result.json) · [Medium 评分](../../../../src/sa_livo/Log/ncd_round2/motion-first/score.json)
