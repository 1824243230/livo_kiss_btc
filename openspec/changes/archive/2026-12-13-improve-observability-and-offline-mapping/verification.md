# 实施与验收记录

变更 `improve-observability-and-offline-mapping` · 2026-12-12 · [实验报告](../../../../validation/hawkins_v2/observability_report.md) · [数值附表](../../../../validation/hawkins_v2/observability_tables.md) · [修复后复跑](../../../../validation/hawkins_v2/observability_postreview.md)

**工程实现与实测成绩分开判定。** 交付内容包括可关闭的新算法、实验与拒绝路径，以及冻结记录的独立复算。P0、P1 实测均未达到性能目标，未切换默认运行方案，也未将回程或真值用于去程求解。只评估 Hawkins 一次采集。

## 6.1 变更验证

- [x] 构建。工作区根目录运行 `./build.sh --make-args -j3 -l6`，[退出 0](../../../../validation/observability_evidence/post_review_build.log)。
- [x] 全量测试。进入 `build/sa_livo` 后运行 `ctest -j2 -V --output-on-failure`，[18/18 通过](../../../../validation/observability_evidence/post_review_ctest.log)。用 `/usr/bin/python3` 运行 `validation/hawkins_v2/` 下的 `test_score_runs.py -v` 和 `test_online_probe.py -v`，分别 17/17 和 4/4。20 项 `sha256sum -c`、`openspec validate improve-observability-and-offline-mapping --strict`、Python 编译与工作树 `git diff --check -- src/sa_livo` 通过。[结果日志](../../../../validation/observability_evidence/post_checks.log)
- [x] [场景账本](proposal.md#scenariotest-覆盖账本)与[任务](tasks.md)双向一致。[机械核对](../../../../validation/observability_evidence/post_ledger.log)覆盖 6 个能力、16 项需求、29 个行为用例、13 项任务。所有用例均命中实际运行记录。逐项检查预期行为、可证伪反例与断言落点，补强既有体素污染、整圈真实切分、扫描重叠、非等周期、查询多边、缺证与版本绑定。保留[旧的切分规则失败记录](../../../../validation/observability_evidence/owner_red.log)和[提交后仍可输出的失败记录](../../../../validation/observability_evidence/commit_case_red.log)。
- [x] 验证面。方向退化、零回环与原子冻结由数值夹具、拒绝用例及真实去程回放命中。真实 ROS 传感器到里程计、地图索引到冷启动输出、全程副本到回环图的往返由日志、事件流、证据包与逐查询复算命中。静态误差图重算 6 条曲线并渲染查看。无新增交互界面。其他数据集及独立刚体外参未验证。

## 6.2 跨系统核验

| 交界 | 可复核结果 |
|---|---|
| 传感器到在线前端 | 冻结去程右端不含，A、Bθ、B 各完整发布 1,275 帧。1× 外部观察器检查消息、延时、积压和丢帧。 |
| 前端到子图与求解 | [修改后独立交接检查](../../../../validation/observability_evidence/review_handoffs.log)确认 A、B 原始轨迹摘要不变。A、B 子图分别实收 1,275、1,272 帧。B 观测与输入摘要不变。1 个边界点换帧，两侧均准入。 |
| 离线求解到冻结 | 两轮收敛，逐点覆盖与逐帧时刻复核。剔除一个内部相机事件并同步移除对应位姿、更新文件摘要后，仍由原始相机流[识别缺口并拒绝发布](../../../../validation/observability_evidence/rejected_gap.log)。地图重算存在浮点差异，实际定位始终读取已冻结的 C。 |
| 地图到定位 | [跨系统证据](../../../../validation/observability_evidence/post_boundaries.log)核验 16 条 P0 主试次与每批 12 条同图配对。各批不混合计分。修复后重新生成的索引与配对批次逐字节一致。 |
| 回环到图优化 | 全程副本的五组原始轨迹一致，回程对去程机会逐查询去重。扩展边核对独立支持端点。回环轨迹与先验完全分离。 |
| 评分到审计 | [P0](../../../../validation/observability_evidence/p0_audit.log)、[P1](../../../../validation/observability_evidence/p1_audit.log)、[审查后 P1](../../../../validation/observability_evidence/post_p1_audit.log) 均通过封存校验和复算，成绩保留 FAIL。最初静止段少收 1 条 IMU 的批次已单独保留，[审计拒绝](../../../../validation/observability_evidence/p1_initial_audit.log)。 |

## 6.3 独立收尾审查

- [x] scope-large、high。[首次报告](reviews/20261212-153056-closing.md)指出 2 个阻塞项和 2 个警告。已修复相机切分与内部拒绝、无效更新的立即撤销及启动参数隔离、非零相机校正配对、旧模式子图计数。对照[复审报告](reviews/20261212-154147-closing.md)的 `### Verdict` 和 `reviewed-by: subagent`。复审结论为 APPROVED，原两项阻塞和两项警告均已关闭。性能仍未获放行。205 s 首次发布的全局误差为 50.626 m、177.399°，新模式保持默认关闭。

## 6.4 系统审计

- [x] tier-medium 按关键链逐项审计。13 份 [current-change 记录](../../../.td-state/audits)与 tasks.md 检查点对应，复审结论优先于此前的单项判断。

## 6.5 完成核对

- [x] 6.1 构建与测试命令见上文。[CTest](../../../../validation/observability_evidence/post_review_ctest.log) 18/18，[Python](../../../../validation/observability_evidence/post_checks.log) 21/21。
- [x] 6.1 数值、异常、ROS 端到端与图表均已验证。[单场景报告](../../../../validation/hawkins_v2/observability_report.md)列出覆盖范围与局限。
- [x] 6.2 [系统交接](../../../../validation/observability_evidence/post_boundaries.log)通过。P0 与 P1 的性能判定均为 False。
- [x] 6.3 [收尾复审](reviews/20261212-154147-closing.md)确认剩余阻塞 0，警告 0。
- [x] 6.3 对照复审原文，`### Verdict` 为 APPROVED，隔离标记为 `reviewed-by: subagent`。
- [x] 6.4 [任务记录](tasks.md)与逐项审计对应，涵盖[最后一次检查点](../../../.td-state/audits/20261212-152658-current-change.md)。
- [x] [场景与测试对应关系](../../../../validation/observability_evidence/post_ledger.log) 29/29 通过。[OpenSpec 状态](../../../../validation/observability_evidence/apply_final.json)记录 13/13。

正式试次与补充复跑分别报告。性能验收保留失败结论。
