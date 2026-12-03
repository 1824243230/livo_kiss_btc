# 改善 NCD Easy 地图精度与 Medium 离线运动重定位

## Why

Easy 在无回环时已有 12.61 cm 的高度误差 P95，两条真实重访边又分别放大了水平和高度误差。Medium 的静止冷启动没有合格样本，运动实验中第 155 秒的候选虽通过两次局部复核，却与附近两圈 Easy 锚点各相差约 25 m、90°。两种现象需要各自的对照实验和修正手段。[基线任务及实测](../2026-12-02-evaluate-ncd-loop-and-relocalization/tasks.md)

首轮实施将官方 cam0 时移的高度改善量定为 0.65 mm。实际导出的 0.25 边权地图留出误差为 15.06 cm、1.22°，回环精确率 2/2、召回率 2/90。Medium 候选地图上四个 30 s 查询均未完成。后续只读探索在 Easy 找到更多可验证地点，在 Medium 也找到了可以通过三帧复核的异地错解。第二阶段将这些现象变成能从封存输入复现的实验，分别判断检索、最终入图、地图精度和定位结果。[首轮评分](../../../../src/sa_livo/Log/ncd_accuracy/cam0-01/scored/report.json)

## What Changes

**首轮已交付**

- 新增可选择的物理 cam0 研究配置，使用 Collection 1 的官方相机时间偏移。分别验证时间偏移、重力初始化和视觉更新对 Easy 高度的影响，输出一个可以用原始传感器重放的候选配置。
- 在同一 Easy 位姿图上分别替换边测量和缩放边权，比较无边、单边和双边结果。给出可由传感器独立运行的边权修正候选，并单列使用真值替边的诊断结果。
- 为 Medium 的四个运动查询记录搜索预算花在哪里，增加空间分离候选的竞争和较远子图复核。独立检查旧的 155 秒位姿、真实正对照与重复结构负对照。
- 静止冷启动沿用正式验收协议。有补充采集时按独立批次评分，只有原 Medium 时如实输出零起点。研究报告区分工具交付、各项性能目标和证据不足。

**第二阶段已实施**

- Easy 在同一组子图上逐级重放 BTC，比较二值描述子相似度 0.70 与 0.60，保持最终几何分 0.50。独立试验用同一趟原始里程计提议历史近邻，再用点云估计边并走原有入图流程。按全部 90 个查询报告最终召回，实际导出各候选地图并单列留出精度。
- Easy 在无回环轨迹上计算沿程高度增量，定位误差突出的路段，量测点面对垂向、俯仰的约束。按实测证据选择法向选点试验或雷达时间、去畸变与外参核验。没有独立静止观测时，保留对初始化原因的未知结论。
- Medium 在离线无提示搜索中用重力对齐的点云描述子给地图地点排序，保留空间分离的竞争解，在相同观测上做长基线复核。检验 KISS 特征树缓存的对应等价性和真实耗时，将 30 s 搜索、等候观测和复核的成本分别记录。

## Capabilities

### Modified Capabilities

- `ncd-acceptance` 承接主规范的“Quad-Easy 回环与轨迹判定”和“运动实验与地图误差诊断”。本轮扩充候选到最终入图的逐级评分、局部高度诊断、空间竞争、长基线复核及限时索引等价实验。

## Impact

影响研究回放、建图和图优化的离线导出、离线 KISS/GICP 匹配与评分。使用现有 ROS 1、位姿图、先验地图和测试设施。原 `cam0-01`、生产静止启动、既有报告的字段及判据继续作为对照。交付边界沿用已选的离线运动实验。

## 系统工程影响评估

| 项目 | 约定 |
|---|---|
| 影响哪些分系统 | 现有七项能力中，行为契约增加在 NCD 验收。输入、建图、回环、地图、固定地图定位五项为数据或算法提供方，bag 准备沿用既有输入。研究变体通过显式入口启用。 |
| 整体性能预期 | Easy 用第一圈拟合、第二圈检验，目标为留出位置 P95 ≤0.10 m、旋转 P95 ≤1°，同时列出 XY 和绝对 Z。Medium 四个查询逐一给出结果，目标是排除旧的 155 秒错位候选、在独立已知正确查询上保留定位能力。 |
| 预期行为模型 | 给两处几何相似的候选和不足以区分它们的观测，输出歧义或证据不足。给唯一匹配的正对照，输出与独立参考相差 ≤0.5 m、≤5° 的位姿。原 Medium 1,556 个窗口的正式静止起点数为 0，成功率为 null。 |
| 全局协调与取舍 | 相机时移改变进入融合的图像时刻及相应地图的标定身份。降低回环权重可能减弱正确约束，收紧消歧也可能拒绝正确位置。分别以无回环、原边权和已知正对照量化代价。原 30 s 搜索预算与慢速诊断分开比较。 |
| 架构与可逆性 | 沿用研究 CLI、专用启动入口、原位姿图和定位库。每个实验批次独立封存，显式选择配置即可复跑旧行为。正式性能结论只使用已冻结的、仅依赖传感器的候选。 |
| 第二阶段的验收 | Easy 在 90 个已标注机会中至少 45 个查询有正确最终边，错误边为零、所有最终边可评；另验导出地图 ≤0.10 m、≤1°。Medium 在四个固定起点逐一报告 30 s 内搜索覆盖与最终决定；两处存活应报歧义，独立已知正确的正例需在参考合格时达到 ≤0.5 m、≤5°。 |
| 如何解释探索结果 | 相似度 0.60 在冻结子图中得到 30 个正确第一名，23 个通过三角形和几何检查；里程计近邻命中 90 个地点。Medium 四个第一名的诊断偏差为 0.031–0.069 m、0.84–1.32°，但 65、110、155 s 各有一个异地候选也通过三帧。上述数字用于选择实验与构造反例；入图率、唯一解和认证率由各自的完整流程给出。 |

## caller impact 分析

| 变更点 | 已知调用方与处理 |
|---|---|
| 高危，研究 CLI、launch 与匹配工作进程装配 | `scripts/research_ncd.py:62` 调用 `src/sa_livo/launch/ncd_research.launch:7`，`scripts/research_ncd.py:270` 调用 `ncd_motion_match`。新模式显式传入一份实验清单，旧命令及默认路径继续做原实验。 |
| 高危，搜索诊断与图边实验入口 | 为研究调用方增加显式入口。现有 `src/sa_livo/tools/ncd_motion_match.cpp`、生产 `KissRelocalizer::match` 及 `src/sa_livo/src/loop_closure.cpp:286` 的既有调用需要兼容性测试。 |
| 数据输出 | 按实验版本增加逐边、逐候选报告，记录失败和缺失。原静止评分与运动研究摘要分别按原协议读取。 |
| 第二阶段装配点（③，高危） | `loop_closure.cpp:167` 的研究分支负责候选合并，继续走同文件的里程计一致性与相邻确认；`scripts/motion_ncd_study.py:49` 向 `ncd_motion_match.cpp:88` 传入带版本的研究计划。生产路径及旧三帧计划通过原入口回归。交付新地图时扩展 `scripts/motion_ncd_study.py:110` 的传感器地图身份核验，校验点云、元数据、子图、锚点和描述子库的哈希、标定与来源。查询索引仅在本次查询内复用。 |
| 第二阶段评分数据（④） | `scripts/ncd_easy.py:36` 继续按查询机会及最终边计分；`scripts/score_accuracy_ncd.py` 在独立评分时读入位置标签与参考。新策略的诊断使用独立批次和新增字段，保留旧报告复算入口。 |

## 场景与拟验证测试

测试文件均位于 `src/sa_livo/tests/`。绿色记录已运行的契约测试，红色标出待完成的测试。现场数据的性能结论单列在 tasks.md。

| Requirement | Scenario | 测试文件 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 研究批次与输入身份 | 相机时移只作用一次 | test_ncd_accuracy.py | test_cam0_shift_applied_once | 1.1 | 🟢 |
| 研究批次与输入身份 | 变体地图与查询混用 | test_ncd_accuracy.py | test_variant_identity_and_retry | 1.1 | 🟢 |
| Easy 高度误差对照 | 同时刻比较时移和初始化 | test_ncd_accuracy.py | test_paired_height_and_gravity | 2.1 | 🟢 |
| Easy 高度误差对照 | 同一分帧下消融视觉更新 | test_ncd_accuracy.py | test_visual_ablation_same_events | 2.1 | 🟢 |
| Easy 高度误差对照 | 缺少静止重力观测 | test_ncd_accuracy.py | test_missing_gravity_control | 2.1 | 🟢 |
| Easy 回环测量与边权对照 | 分别改变测量和权重 | test_ncd_accuracy.py | test_edge_measurement_vs_weight | 2.2 | 🟢 |
| Easy 回环测量与边权对照 | 诊断图不能导出候选地图 | test_ncd_accuracy.py | test_truth_edge_map_excluded | 2.2 | 🟢 |
| Medium 搜索预算与运动消歧 | 预算耗尽时保留搜索进度 | test_ncd_hypotheses.py | test_timeout_keeps_partial_trace | 3.1 | 🟢 |
| Medium 搜索预算与运动消歧 | 后续尺度或同块残余存在第二地点 | test_ncd_hypotheses.py | test_hidden_hypothesis_requires_complete_search | 3.1 | 🟢 |
| Medium 搜索预算与运动消歧 | 相似地点竞争与远处复核 | test_ncd_hypotheses.py | test_competing_places_and_late_scan | 3.2 | 🟢 |
| Medium 搜索预算与运动消歧 | 已知正确查询可被接受 | test_ncd_hypotheses.py | test_unique_positive_and_alias_control | 3.2 | 🟢 |
| 分开评定静止与运动结果 | 零静止起点与补采批次 | test_ncd_accuracy.py | test_static_cohorts_stay_separate | 4.1 | 🟢 |
| 分开评定静止与运动结果 | 两圈局部锚点与认证门槛 | test_ncd_accuracy.py | test_anchor_diagnostic_and_accuracy_gate | 4.1 | 🟢 |
| 分开评定静止与运动结果 | 从封存证据复判改进 | test_ncd_accuracy.py | test_frozen_comparison_verdicts | 4.2 | 🟢 |
| Easy 回环候选与最终入图区分评分 | BTC 检索逐级归因 | test_ncd_accuracy.py | test_btc_stage_counts_and_fixed_denominator | 5.1 | 🟢 |
| Easy 回环候选与最终入图区分评分 | 里程计近邻候选独立入图 | test_ncd_accuracy.py | test_odometry_proposal_requires_verified_graph_edge | 5.2 | 🟢 |
| Easy 局部高度诊断 | 局部高度增量与垂向约束 | test_ncd_accuracy.py | test_relative_height_and_vertical_support | 5.3 | 🟢 |
| Medium 无提示地点检索与长基线消歧 | 无提示检索保留异地竞争 | test_ncd_hypotheses.py | test_blind_retrieval_preserves_distant_runner_up | 6.1 | 🟢 |
| Medium 无提示地点检索与长基线消歧 | 长基线复核仍有双解 | test_ncd_hypotheses.py | test_long_baseline_competition_and_missing_scan | 6.2 | 🟢 |
| Medium 特征索引与预算核验 | 特征索引复用与限时等价 | test_ncd_hypotheses.py | test_cache_equivalence_and_budget_accounting | 6.3 | 🟢 |
| 分开评定静止与运动结果 | 从封存证据复判改进 | test_ncd_accuracy.py | test_second_stage_sealed_verdicts | 7.1 | 🟢 |

## 首轮方案复审

三项初审发现均已解决。`design.md:24` 与任务 2.1 要求视觉消融共用 LIVO 曝光切帧、雷达点、IMU 样本和联合求解器，分帧不一致即撤销归因。`design.md:36` 与任务 3.1 要求遍历每块的全部计划尺度及同块剩余搜索，到达预算或递归上限时保留未完成状态。`design.md:38` 与任务 3.2 将合成对照与独立实测正例分别评分，缺真实观测或参考时如实记录证据不足。原静止验收和传感器匹配、真值评分之间的边界清楚。

`openspec validate improve-ncd-map-accuracy-and-motion-relocalization --strict` 退出码为 0。独立核对 14 个场景，各自映射到具名测试及对应任务。性能目标由实施后的实测判定。

首轮方案通过独立复审。首轮实施结果见[收尾评审](reviews/20261202-225256-closing.md)。

## 第二阶段方案复审

已统一 Easy 四组对照，明确从收到 Medium 查询起将描述子和查询索引构建计入 30 s，并补齐了新地图、锚点和描述子库的身份校验。独立复审核对了 20 个场景、21 条具名测试映射和 14 项任务。方案复审时首轮 7 项已完成；第二阶段的实施结果见 tasks.md。OpenSpec 严格校验通过。

### Verdict

APPROVED  
reviewed-by: subagent  
评审范围为第二阶段跨建图、回环、离线重定位及评分的方案（scope-large）。新策略的召回率、地图精度与定位表现由任务 7.1 的冻结复跑给出。

第二阶段已在两份 NCD bag 上完成。最终入图召回最高 21/90，独立留出地图最优 11.64 cm、1.157°。旧 155 s 错解通过新增长基线观测被拒；正式 30 s 搜索四起点均未完成。240 s 加时、额外真实查询以及缓存等价实验另行记录。两次独立评分得到相同报告。[实施证据](tasks.md#第二阶段系统级核验)

## 实际系统工程影响 vs 预期

| 复盘项 | 实际结果 |
|---|---|
| 实际影响的分系统 | 新增契约集中在 NCD 验收。相机时移由专用配置和实际回调核验，建图与回环提供冻结轨迹、子图和真实图边，固定地图搜索提供分块进度及候选复核，独立评分在匹配封存后读取真值。 |
| 实际整体性能变化 | Easy 四组最终命中为 2/90、19/90、13/90、21/90，错边均为零。仅近邻组有最小地图留出误差 11.64 cm、1.157°，四组均未达到 45/90 与地图 10 cm、1° 的验收目标。Medium 各 30 s 对照均为 0/4 完整。 |
| 整体协调与局部改进 | 研究回放在固定输入上连接候选检索、在线入图、实际地图导出与独立评分。并联组在线与冻结后端都得到 25 条边。缓存只是改变特征索引的准备与复用，充分预算条件下对应、候选和决定一致。 |
| 局部优化的全局影响 | 官方时移只改善无回环高度 P95 约 0.65 mm，且修正后仍有 12.55 cm 的高度残差。点面观测不足以确认为重力初始化、时移或外参造成。放宽 BTC 相似度增加入图命中。固定图单边对照同时显示，真实重访边 73→156、75→163 分别能放大水平和高度 P95。预热提高 30 s 内的覆盖量，完整查询数仍为零。 |
| 预期行为模型验证 | 旧 155 s 错解在第四帧需修正 0.3595 m，超过 0.20 m 门槛。加时后 65 s 仍有两处地点存活。独立合成正例得到唯一解，重复地点保留歧义。实测正对照因地图超限为证据不足。原静止组 0/1,556，静止成功率与运动绝对定位认证率均为 `null`。后续模型应以完整覆盖、地点可区分性和地图留出资格共同预测可认证结果。 |

- **原始需求与权衡。** 已交付独立的高度诊断、图边消融、离线运动重定位和可复算验收。性能目标按实测判定。30 s 内未完成的查询保留在原分母，加时复跑单列。既有静止启动、传感器输入和真值隔离要求继续适用。本阶段基础复核和四帧长基线实验均保留各自的冻结协议，后续变更中的摄像头复核与残余索引实验使用独立条款。[首轮评分](../../../../src/sa_livo/Log/ncd_accuracy/cam0-01/scored/report.json) · [第二阶段评分](../../../../src/sa_livo/Log/ncd_stage2/cam0-01/scored/report.json)
- **额外发现。** 预热组的 20 s 起点在 240 s 对照中用时 241.76 s，另批重跑在 137.54 s 完成，两次结果分别保留。四个固定高度路段均无法形成完整的 10 m 窗口，全段增量与路段诊断按各自覆盖解释。全仓 CTest 为 12/14，两个既有失败分别缺少 `validation_replay_worker` 和 `validate_loop_localization`。[加时诊断](../../../../src/sa_livo/Log/ncd_stage2/cam0-01/extended-warm-20/results.yaml) · [全仓日志](../../../../src/sa_livo/Log/ncd_stage2/cam0-01/verification/ctest-final.log)
- **场景覆盖。** 20 个场景、21 条映射、14 项任务三向闭合，无孤儿和 `N/A` 条目。重复评分场景由首轮与第二阶段分别验证。测试检查同步器的实际时间戳、几何与覆盖状态、边证据和原分母。重复施加时移、把未完整搜索的候选判为唯一、把不合格地图用于认证都会使对应的行为断言失败。专项 53/53，首轮和第二阶段的两套独立评分分别逐字节一致。[独立收尾评审](reviews/20261203-101114-closing.md) · [专项回归](../../../../src/sa_livo/Log/ncd_stage2/cam0-01/verification/ncd-final.log)
