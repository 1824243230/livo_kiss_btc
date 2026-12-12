# 最终验证 · 2026-12-12

本次实施对应 `improve-degenerate-mapping-and-global-relocalization`。[19 项工程任务](tasks.md)均已执行。**Hawkins 的建图和固定地图重定位仍未达到性能要求。** 评分程序退出 1，独立复算退出 0。原图和默认模式保持不变。

[实测报告](../../../../validation/hawkins_v2/degenerate_report.md) · [逐项结果](../../../../validation/hawkins_v2/degenerate_tables.md) · [冷启动时序图](../../../../validation/hawkins_v2/degenerate_trials.png) · [正式批次](../../../../validation/hawkins_degenerate_20261212_220738/scoring/results.json)

## 6.1 变更验证

- [x] 重新执行全量构建、测试和输入摘要校验。表中命令在工作区根目录执行，环境见[任务中的复跑步骤](tasks.md)。`r` 为本变更目录，`v` 为 `validation/hawkins_v2`，`e` 为 `validation/degenerate_evidence`，`run` 为批次 `validation/hawkins_degenerate_20261212_220738` 的绝对路径。

| 命令 | 实际结果与日志 |
| --- | --- |
| `sha256sum -c "$r/baseline.sha256"` | [29 项通过](../../../../validation/degenerate_evidence/final/61-lock.log) |
| `./build.sh --make-args -j3 -l6` | [退出 0，构建到 100%](../../../../validation/degenerate_evidence/final/61-build.log) |
| `(cd build/sa_livo && ctest -j2 -V --output-on-failure)` | [100% tests passed, 0 tests failed out of 18](../../../../validation/degenerate_evidence/final/61-ctest.log)，44.63 s。并行测试中 ROS XML-RPC 有短暂连接告警，所有具名用例均有结果。 |
| `/usr/bin/python3 -B "$v/test_score_runs.py" -v` | [Ran 35 tests，OK](../../../../validation/degenerate_evidence/final/61-python.log)，含 test_degenerate_end_to_end |
| `/usr/bin/python3 -B "$v/test_online_probe.py" -v` | [Ran 4 tests，OK](../../../../validation/degenerate_evidence/final/61-probe.log) |
| `/usr/bin/python3 -B "$e/verify_multiline.py"` | [PASS](../../../../validation/degenerate_evidence/final/61-multiline.log)，验证求解失败退出 1、多行错误精确保留、失败地图不可用 |
| `openspec validate improve-degenerate-mapping-and-global-relocalization --strict` | [有效](../../../../validation/degenerate_evidence/final/openspec.log)。[实施状态](../../../../validation/degenerate_evidence/final/instructions.json)为 all_done，19/19 |

- [x] 逐项检查输出和失败条件。

| 交付物与失败条件 | 验证手段和结果 | 命中 |
| --- | --- | --- |
| 配置、运行程序、调用方不匹配 | [43 个源文件和测试、配置、说明文件](../../../../validation/degenerate_evidence/final/source-scope.log)，含 `scripts/ncd_replay.py` 与 `offline_observability.h`。执行构建、Python 语法、launch XML、默认路径和旧命令检查 | 是 |
| 求解误差、时间戳不一致、冻结地图无法复载 | ROS 1× 去程、离线求解、留出点和地图复载。8 组输出均可评分，精度目标未达到 | 是 |
| 错误接受、无发布、输入溢出、239 s 尾窗失效 | 冷启动到公开位姿的 36 次真实回放，逐次核对事件、时间和评分，无发布按失败计入 | 是 |
| 评分、封存和说明不一致 | 篡改反例、只读独立复算、逐表核对和摘要对照 | 是 |
| 状态图漏行、截断或图例不清 | 读取生成的 2085 × 930 PNG 检视图例、9 行 × 4 列、末 5 s 竖线和正式组合，核对 4,363 帧中 6 帧合格、4,357 帧超限 | 是 |

## 6.2 跨分系统验证

- [x] 单独运行 `/usr/bin/python3 -B "$e/check_boundaries.py" "$run"`、`/usr/bin/python3 -B "$v/run_degenerate.py" audit --run "$run"` 及 `/usr/bin/python3 -B "$e/verify_delivery.py" "$run"`，三项均退出 0。[边界结果](../../../../validation/degenerate_evidence/final/boundaries.log)、[独立复算](../../../../validation/degenerate_evidence/final/system-audit.log)、[交付一致性](../../../../validation/degenerate_evidence/final/delivery.log)。

| 分系统 | 边界与实际表现 |
| --- | --- |
| offline-mapping | B 实时输出 1,275 帧，零掉帧，轨迹字节一致。C5 平移 RMSE 由 B 的 1.514 m 降到 1.482 m，首尾相对平移误差由 9.683 m 升到 12.663 m。 |
| prior-map | 8/8 组求解结果与留出数据可复载，每组留出 43,494 个回波。核对旧图 C 和新图 C5 身份，旧索引可用。 |
| fixed-map-localization | [36 次传感器收件](../../../../validation/degenerate_evidence/hawkins_degenerate_20261212_220738/receipts.log)均与记录一致。C5 × L6 四段输入零溢出，静止段 279 帧均超限，三个运动起点均无发布，239 s 末 5 s 正确覆盖率为 0%。全矩阵其他模式仍发生 3 次应用队列驱逐。 |
| hawkins-evaluation | [各阶段退出码](../../../../validation/degenerate_evidence/hawkins_degenerate_20261212_220738/status.log)依次为 0、0、0、1、0。独立复算输出 `audit PASS, recorded score exit 1`。36/36 次均有证据，正式方案 0/4。 |

只评 Hawkins Long Corridor。建图仅使用去程 LiDAR、IMU、相机，回程在冻结图上定位，参考轨迹仅用于评分和复算。沿用真值参考刚体与 IMU 重合的假设，未独立标定。未验证其他数据集的泛化性。早前批次中的 C3n 未收敛、相机计数不一致及其处理见[批次记录](../../../../validation/hawkins_v2/degenerate_report.md#批次差异与可复现性)。本次测试写出的 5 个旧路径日志已[单独留存并还原原文件](../../../../validation/degenerate_evidence/hawkins_degenerate_20261212_220738/restore.log)。

## 6.3 独立收尾复审

- [x] [scope-large、high 复审报告](reviews/20261212-225336-closing.md)确认[上一轮](reviews/20261212-173811-closing.md)的 1 项 critical、2 项 warning 均已关闭，未发现新增阻塞项。视觉冲突保持到本次查询结束，首次启动先创建日志目录，对两把锁使用稳定清单键并继续检查内容。
- [x] 已逐字保存独立复审原文并从文件读回 `### Verdict` 下的 `APPROVED` 和 `reviewed-by: subagent`。报告内的 `Ruling:` 给出变更前后的实证。修复反例与回归见[收尾检查点](tasks.md#收尾修正的检查点)。

## 6.4 关键链审计和 6.5 完成检查

- [x] 实施时[项目分级](../../../.td-state/profile-tier.yaml)为 tier-medium，采用逐项检查点。任务文件列出 19 份独立系统审计，[第 5.1 项](../../../.td-state/audits/20261212-224845-current-change.md)记录最新批次，首轮审计单独保留。[交付检查](../../../../validation/degenerate_evidence/final/delivery.log)输出 `checkpoint records PASS 19`。
- [x] [场景与测试账本](proposal.md#scenariotest-覆盖账本)全部 26 行为绿色。[机械核验](../../../../validation/degenerate_evidence/final/ledger.log)使用 `/usr/bin/python3 -B "$e/verify_ledger.py"`，4 项能力、13 项要求、25 个场景、26 个测试映射与 19 项任务双向闭合。每个映射都核对了测试注册和实际执行结果。
- [x] 逐项比对行为和反例。建图断言覆盖[惯性标度](../../../../validation/degenerate_evidence/offline/2.1.mutation.log)、[关联冻结](../../../../validation/degenerate_evidence/offline/2.2.mutation.log)、[不可观方向](../../../../validation/degenerate_evidence/offline/2.3.mutation.log)、[跨窗支撑](../../../../validation/degenerate_evidence/offline/2.4.mutation.log)、[导出约束](../../../../validation/degenerate_evidence/offline/2.5.mutation.log)。[定位反例](../../../../validation/degenerate_evidence/loc/mutation.log)检查朝向覆盖、独立观测、过期结果取消和新扫描计数。评分测试覆盖时间与误差边界、缺证及篡改，核对实际输出和拒绝原因。上述反例和正常路径均有可区分的结果。

以上勾选记录实施、复核和报告的完成度。严格的 0.5 m、5° 标准保持不变，当前结果不支持将实验模式切换为默认配置。
