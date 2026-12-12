# 退化环境下的离线建图与固定地图重定位

变更 `improve-degenerate-mapping-and-global-relocalization` · [设计与实验矩阵](design.md) · [实施任务](tasks.md) · [输入摘要](baseline.sha256)

## Why

[Hawkins 实测](../../../../validation/hawkins_v2/observability_report.md)中，改进后的在线前端 B 去程平移 RMSE 为 1.514 m，离线联合优化 C 升至 1.704 m。冻结 C 后，[新定位器 D](../../../../validation/hawkins_v2/observability_postreview.md) 在 205 s 首次发布即偏离 50.626 m、177.399°，239 s 未建立有效跟踪，旧定位器也在末段降级，全局验收均为 0/4。

## What Changes

- **P0 建图。** 复用 B 的实时输出和原始观测。统一惯性标度、初始化与噪声，分离偏置和关联误差，按航向、平移、速度和偏置的联合可观测性限制校正。只引入有独立支撑的跨窗口结构关系。
- **P0 定位。** 保留 KISS-Matcher 粗配准和 small_gicp 精配准。在多个位置保留朝向竞争解，单候选也须使用独立远场几何、时序及可用的跨视角视觉证据。异步比较候选，持续处理本地运动，超时或歧义时停发。
- **P1 跟踪。** 单独验证旧定位器开启完整扫描判断的效果，修复切片、时序和恢复边界，再与新消歧组合。保留原有质量门槛和严重失败即撤销的行为。
- **实测。** 新建隔离批次，在原冻结 C 上先分离定位贡献，再对预先指定的新地图做配对。保留所有失败和缺证，记录首次发布前能获得的证据。

## Capabilities

### New Capabilities

以下两项由上一轮已实施变更首次定义，尚未进入主规格。本次在原路径追加互异的需求，归档时先合入上一轮，再合入本轮。若上一轮先行归档，按既有能力合并，保留同一路径。

- `offline-mapping` 补充一致的惯性输入、弱方向更新边界、跨窗口约束和导出核验。
- `hawkins-evaluation` 补充版本隔离、分因素实测、严格时限与证据复算。

### Modified Capabilities

- `prior-map` 增加可选的去程可见性与多视角地标证据，保留旧地图和 v1 索引。
- `fixed-map-localization` 在可选模式中增加位置与朝向覆盖、独立证据、异步复核、恢复和持续跟踪约束。

## Impact

沿用 ROS 1 Noetic、catkin、Ceres、OpenCV 和现有消息。新增模式显式启用，保留旧命令、默认参数、地图、话题和已封存试次。成本集中在离线求解、可见性数据、远场快照与复核线程。记录内存、耗时和积压。所有结果写入新目录。

## 系统工程影响评估

- **影响哪些分系统**　清点 7 份主规格及上一轮 6 份增量。沿用前述四个职责边界。在线建图只提供 B 记录，传感器采集方式、旧回环和 NCD 评分契约不变。新增观测分流仅服务固定地图定位。各需求与反例见下方账本。
- **整体性能预期变化**　同一去程的 1,275 个时刻均保留。相对 B 要求平移 RMSE、平移 P95 同时下降，旋转 P95、30 s 相对平移和旋转 RMSE、首尾相对平移与旋转误差不恶化。低于 1.0 m 为阶段目标，≤0.20 m 为研究目标。四个回程片段力争 4/4，零错误发布、零输入溢出，239 s 片段最后 5 s 持续正确跟踪。
- **这是局部优化还是全局协调**　联合协调去程轨迹、固定地图、定位与复算。地图确定后只读使用，定位结果不回写，参考轨迹只交独立评分端。
- **如果是局部优化，对全局失调的风险**　短时误差下降可能伴随航向漂移。拒绝全部查询会掩盖误定位。扩大候选会占用实时预算。分别核验长程误差、首次正确定位时间、错误发布及队列延迟。
- **完整形状与裁剪记录**　覆盖从观测、求解、冻结到无初值定位、错误撤销、配置、回退、测试和复跑。用户限定本次只验证 Hawkins，推迟跨场景验证。不引入额外定位源、回程修图或真值调参。原回环实验与本轮三项问题独立，无新增回环算法或评分放宽。
- **预期行为模型**　按 1× 输入每个 40 s 片段，首个处理时刻起 30 s 内开始连续至少 5 s 的正确跟踪，间隔 ≤0.5 s。全段任何有效位姿超过 0.5 m 或 5° 即失败。缺证单列，不计通过。未解歧义应无全局输出，仍须记为未成功。尾窗独立核验到固定片段终点。
- **与既有架构/风格的遵循关系**　沿用现有前端、离线工具、只读地图加载器、异步查询和状态机。仅状态机拥有提交权，独立评分在封存之后运行。不增加反向依赖。
- **需求权衡与假设**　视觉覆盖不足按未知处理，几何可独立提供有辨识力的支持。证据不足优先拒绝错误发布，同时承担可用性损失。以 B 为研究基线，原冻结 C 为同图对照，新图固定采用完整方案，禁止评分后择优。沿用参考刚体与 IMU 重合假设，尚无独立外参验证。一次采集的重叠片段不能支持泛化结论。

change-scope: scope-large

## caller impact 分析

路径以 `src/sa_livo/` 为基准，验证脚本以仓库根目录为基准。行号对应提案时的代码。实施前按符号补查直接调用、聚合初始化及运行时配置。

| 类别与风险 | 变更与已知调用点 | 兼容安排 |
|---|---|---|
| ①③ 高危 | `tools/offline_mapping.cpp:9–25`、`src/offline_association.cpp:189–207` 新增带配置的求解入口，`tools/build_map_index.cpp:69–92` 可选导出证据。`CMakeLists.txt:121–129` 链接离线模块 | 旧重载、清单、`--verify` 与三参数索引调用保留。`validation/hawkins_v2/run_comparison.py:236,539` 无须改参。新接口仅新版编排使用 |
| ①③ 高危 | `include/localization.h:36,218,286` 配置、包及管理器，`src/localization_map.cpp:61,172,235` 校验和加载，`src/LIVMapperLocalization.cpp:15,66,83,309–346` 构包与提交，`src/LIVMapper.cpp:2352` 入队，`src/preprocess.cpp:508` 点序分流 | 保持 `ingest` 的成功语义，新增字段默认空，旧回调、`tools/ncd_motion_match.cpp:167,323` 与 `tests/relocalization_lifecycle_test.cpp:53` 通过原构造和诊断入口兼容。头文件布局变更需整体重编。新线程沿用 `CMakeLists.txt:74–76` 的线程依赖 |
| ③ 高危 | `launch/localization.launch:17–34`、`src/LIVMapperLocalization.cpp:15–41`、`src/localization_manager.cpp:212,460,550` 及新实验入口 `validation/hawkins_v2/run_degenerate.py` | 先复位再加载。新入口由同一冻结配置生成覆盖项并校验实际生效值，旧 `validation/hawkins_v2/localize.py:18–22` 和旧绑定保持兼容 |
| ④ 数据流 | `src/hypothesis_manager.cpp:260` 与 `src/kiss_relocalizer.cpp:641` 输出候选和证据，`src/offline_export.cpp:58,189` 导出与验证，`validation/hawkins_v2/score_runs.py:184` 旧尾窗统计 | 新记录独立分版，旧字段含义、旧 10 项资产核验与旧评分保持不变。新版补充固定尾窗、失效原因、候选和延迟 |
| ② 接口方法 | 无抽象协议或 ROS 消息、服务签名变更 | 保持时间、帧、有效性及无效停发契约 |

本次仅提出可选扩展。默认替换地图、破坏兼容或改变外部接口均超出本次授权范围。

**实验对照约定**　八组离线求解共用原先未参与拟合的留出回波。固定关联的四组使用相同常值偏置初始化，完整求解组保留 B 逐帧初值。判定统计量在运行前固定，详见[对照设计](design.md)。

## Scenario→Test 覆盖账本

🟢 表示具名行为测试通过，🔴 表示尚待验证。性能结论单列。断言见各场景的 THEN 与[任务验证](tasks.md)。同一场景的分项和端到端核对分别列行。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 前后端惯性量的一致性 | 非单位标度与非零偏置 | `src/sa_livo/tests/offline_contract.h` | `ReplayImuConvention` | 2.1 | 🟢 |
| 前后端惯性量的一致性 | 缺少初始化依据或时间断口 | `src/sa_livo/tests/offline_contract.h` | `RejectInvalidImuOrigin` | 2.1 | 🟢 |
| 受控的偏置和观测对照 | 偏置与两类观测分开消融 | `src/sa_livo/tests/offline_contract.h` | `FrozenAssociations` | 2.2 | 🟢 |
| 联合弱方向校正边界 | 单独平移可观但航向偏置耦合 | `src/sa_livo/tests/offline_contract.h` | `CoupledNullMode` | 2.3 | 🟢 |
| 联合弱方向校正边界 | 转弯带来新支撑 | `src/sa_livo/tests/offline_contract.h` | `ReleaseSupportedMotion` | 2.3 | 🟢 |
| 跨窗口结构与导出一致性 | 相同结构和外观相似的重复墙面 | `src/sa_livo/tests/offline_contract.h` | `CrossWindowSupport` | 2.4 | 🟢 |
| 跨窗口结构与导出一致性 | 校正失败和冻结地图复载 | `src/sa_livo/tests/loop_map_export_test.cpp` | `GuardedExport` | 2.5 | 🟢 |
| 新旧批次隔离与预登记 | 真值隔离与旧批次兼容 | `validation/hawkins_v2/test_score_runs.py` | `test_degenerate_input_boundary` | 1.1 | 🟢 |
| 新旧批次隔离与预登记 | 预先固定实验变量 | `validation/hawkins_v2/test_score_runs.py` | `test_degenerate_plan` | 1.2 | 🟢 |
| 分离离线校正和固定地图定位 | 分段改善与整体恶化 | `validation/hawkins_v2/test_score_runs.py` | `test_guarded_mapping_comparison` | 2.6 | 🟢 |
| 分离离线校正和固定地图定位 | 同图试次与跨图试次 | `validation/hawkins_v2/test_score_runs.py` | `test_locator_matrix` | 4.2 | 🟢 |
| 全局定位与固定尾窗复算 | 错误发布与末尾积压 | `validation/hawkins_v2/test_score_runs.py` | `test_strict_global_and_tail` | 4.3 | 🟢 |
| 全局定位与固定尾窗复算 | 独立复算与证据篡改 | `validation/hawkins_v2/test_score_runs.py` | `test_frozen_recomputation` | 4.3 | 🟢 |
| 去程可见性和多视角地标的可追溯加载 | 附属证据错配或缺失 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `BoundEvidenceAsset` | 3.1 | 🟢 |
| 去程可见性和多视角地标的可追溯加载 | 射线遮挡与重复视角 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `VisibilityProvenance` | 3.1 | 🟢 |
| 查询与复核观测分离 | 近远场来源与采样时间 | `src/sa_livo/tests/localization_runtime_test.cpp` | `SplitBeforeFiltering` | 3.2 | 🟢 |
| 位置与朝向竞争的搜索覆盖 | 同地反向与异地重复结构 | `src/sa_livo/tests/ncd_search_trace_test.cpp` | `OppositeHeadingCoverage` | 3.3 | 🟢 |
| 位置与朝向竞争的搜索覆盖 | 高重叠单簇仍待验证 | `src/sa_livo/tests/relocalization_lifecycle_test.cpp` | `OneClusterStillPending` | 3.3 | 🟢 |
| 多视角几何和视觉证据 | 近场相似而远处结构不同 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `RangeAndViewConsistency` | 3.4 | 🟢 |
| 多视角几何和视觉证据 | 视觉缺证和可靠矛盾 | `src/sa_livo/tests/relocalization_pipeline_test.cpp` | `IndependentVisualVotes` | 3.5 | 🟢 |
| 异步复核与提交边界 | 慢复核和计算积压 | `src/sa_livo/tests/localization_runtime_test.cpp` | `SlowVerificationDoesNotBlock` | 3.6 | 🟢 |
| 异步复核与提交边界 | 取消重启与晚到结果 | `src/sa_livo/tests/relocalization_lifecycle_test.cpp` | `CancelStaleVerifier` | 3.6 | 🟢 |
| 异步复核与提交边界 | 消歧后重新计两帧 | `src/sa_livo/tests/relocalization_lifecycle_test.cpp` | `TwoFreshScansAfterDecision` | 3.7 | 🟢 |
| 整圈质量判断与搜索方式解耦 | 短扇区误降级与恢复临界 | `src/sa_livo/tests/tracking_quality_test.cpp` | `SectorAndRecoveryBoundary` | 4.1 | 🟢 |
| 整圈质量判断与搜索方式解耦 | 旧搜索独立开启完整扫描 | `src/sa_livo/tests/localization_runtime_test.cpp` | `FullScanWithOriginalSearch` | 4.1 | 🟢 |
| 全局定位与固定尾窗复算 | 独立复算与证据篡改 | `validation/hawkins_v2/test_score_runs.py` | `test_degenerate_end_to_end` | 5.1 | 🟢 |

## 方案独立审查

2026-12-12 · scope-large。首轮审查覆盖职责划分、依赖方向、需求对齐、可测性、可逆性和调用方。首审无阻塞，要求统一留出点、固定关联组的偏置初值和长程误差统计量。三项均已写入规格、设计和任务 2.2、2.5、2.6。以下为复审结论。

### Issues

上轮三项 warning 均已关闭。独立复算去程 1,307 圈，确认其中 1,210 圈共 43,494 条留出回波，身份摘要与 `design.md:61` 一致。八组共用留出集，跨扫描检查排除自匹配。四个固定关联组的两类偏置初值展开一致。30 s 相对平移与旋转分别按 RMSE 验收，已安排与 P95 变化方向相反的测试。未发现新增问题。

### Verdict
APPROVED
reviewed-by: subagent

方案可进入实施。算法性能仍待配对实测。

## 实际系统工程影响 vs 预期

**2026-12-13 归档结论**　工程实施和跨系统验证完成，建图与重定位性能验收失败。以下复盘采用[正式批次 220738 的报告](../../../../validation/hawkins_v2/degenerate_report.md)及[逐项结果](../../../../validation/hawkins_v2/degenerate_tables.md)。保留预登记的新图和定位模式、原评分规则和全部失败记录。

| 对照项 | 实测与判断 |
|---|---|
| 实际影响的分系统 | 离线建图、先验地图、固定地图定位与 Hawkins 评估四份规格追加 13 项要求。上一轮已先行归档，现有去程数据边界、地图只读、定位复核和独立评分契约继续有效。保留旧求解与索引入口、旧地图、消息和默认配置。在线前端、回环与原 NCD 验收方案不变。 |
| 实际整体性能变化 | 八组地图均保留 1,275 个时刻并完成复载。预定新图 C5 相对在线基线 B 的平移 RMSE 从 1.514 降到 1.482 m，平移 P95 从 3.454 降到 3.235 m。旋转 P95 从 2.940° 增至 3.143°，30 秒相对旋转 RMSE 从 1.776° 增至 1.901°，首尾相对平移从 9.683 增至 12.663 m。八组均未通过综合改善判据。 |
| 全局协调情况 | 去程求解与冻结地图定位分开。八组共用 43,494 条留出回波，训练交集为零。旧图上分离整圈判断、搜索与异步复核的作用，新图上按预登记组合验证。36 次冷启动均有完整记录，收件差异为零。仅状态机可以提交全局位姿，定位无法改写地图。 |
| 局部优化的实际全局影响 | 旧图 239 s 仅开启整圈判断后，末窗 50 条进度中跟踪状态从 18 条增至 50 条，但全局正确覆盖率仍为零。同图开启异步复核使 205 s 和 239 s 最大积压分别从 3.078、3.044 秒降到 0.151、0.131 秒，队列溢出均从 1 降至 0。消除积压没有解决反向与重复位置歧义。 |
| 预期行为模型验证 | 正式组合 C5 × L6 的四段输入均无溢出。静止段 279 帧全部超限，155 s、205 s、239 s 三段均无发布。全局验收 0/4，239 s 最后 5 秒正确覆盖率 0%。未实现 30 秒内开始至少 5 秒连续正确跟踪，也未实现零错误发布。 |

**预期外影响与模型修正**　新图 10 次搜索中，9 次没有生成满足全局门槛的候选，1 次取消。759 条逐假设视觉判断全部为未知。旧图和新图都未取得可靠的跨视角视觉支持。应先检验正确位置和朝向的候选召回、独立视觉几何及长程偏置，再分别检查搜索时的局部运动、候选传播和发布误差。队列畅通、局部贴合或跟踪状态均不足以推断全局正确。

**场景、任务与测试**　[覆盖账本核验](../../../../validation/degenerate_evidence/final/ledger.log)确认 25 个场景、26 条具名测试映射和 19 项任务三向闭合，无孤立项或不适用项。测试核对输入对应的实际输出、状态与文件，变异反例可推翻断言。[收尾复审](reviews/20261212-225336-closing.md)确认视觉冲突跨窗口保持、首次日志创建与两份输入清单迁移的缺陷已修复。[交付记录](verification.md)保留变更验证、系统交接和独立复算结果。性能评分退出 1，复算退出 0。

**原始需求与权衡**　按要求仅以去程 LiDAR、IMU、相机及在线记录建图，去程结束后再优化，真值只供评分。固定地图上保留 KISS-Matcher 粗配准和 small_gicp 精配准。维持 0.5 m、5° 门槛，拒发计入可用性损失。运动段避免了上一轮的反向错误发布，仍未取得可用的全局定位。继续保留原默认配置。只有一次 Hawkins 采集，片段重叠，参考刚体与 IMU 重合假设未独立校准，不能外推到其他环境。

**后续复测单列**　[后续的局部运动与检索实验](../../../../validation/hawkins_drift/README.md)中，205 s 检索从其直接对照的 11.279 秒降至 7.986 秒。同批去程平移 RMSE 为 1.565 m，静止段有 207 帧超限，三个运动段无发布，全局仍为 0/4。该批次的代码、地图和对照组与本次正式验收不同，不合并计分。
