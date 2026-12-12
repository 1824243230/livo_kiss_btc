# Hawkins 实施与复核记录

入口为[实验报告](../hawkins_v2/observability_report.md)、[复跑说明](../hawkins_v2/README.md#退化环境比较实验)与[实施任务](../../openspec/changes/archive/2026-12-13-improve-observability-and-offline-mapping/tasks.md)。本目录保留过程中的失败、独立验证、构建和复算记录。旧的 red 或失败日志用于表明当时能复现故障。

| 记录 | 解释 |
|---|---|
| `before.tar`、`ncd_replay.before`、`plan_before/` | 应用前的本地源码和方案快照 |
| `staging.tar.gz` | 阶段性源码与隔离测试草稿，封装后不参与当前测试发现 |
| `final_checks.log`、`complete_ctest.log` | 首次全面通过的 21 个 Python 用例、18 项 CTest 与冻结摘要 |
| `post_review_build.log`、`post_review_ctest.log`、`post_checks.log` | 修复独立审查问题后重新构建及全套测试 |
| `p0_audit.log` | 16 个主试次的复算，性能未通过 |
| `p1_initial_audit.log` | 首批配对审计因 IMU 收包差异失败，排除该批 |
| `p1_repeat.log`、`p1_audit.log` | 新目录下完整配对和回环实验及复算 |
| `review_outbound/`、`review_handoffs.log`、`rejected_gap.log` | 修正切分语义后独立执行 A、B 和离线 C，对照数据流，并测试内部缺失的拒绝行为 |
| `post_p1.log`、`post_p1_audit.log` | 修复后的同图重跑与复算，独立于前一批统计 |
| `post_ledger.log`、`post_boundaries.log` | 在当前工作区核验场景注册、逐测试结果、跨系统数据边界 |

性能批次退出 1 表示有完整测量且目标未达到。审计退出 0 只说明证据一致。不要往已封存目录中写入新文件。辅助检查脚本的运行目录为工作区根目录。所有运行使用本地路径，复算时还需本机原有数据、构建环境和同版本程序。
