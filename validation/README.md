# 实验与验证记录

[运行入口](../scripts/README.md) · [工程结构](../docs/development.md) · [论文对照目标](../docs/experiments/evaluation-targets.md)

## 多数据集位置误差

[2026-12-29 位置 RMSE 报告](rmse_0f945fb/README.md)覆盖 6 个数据包、11 组建图配置和一次固定地图冷启动定位。可查看[主表（厘米）](rmse_0f945fb/results.csv)、[全部建图结果（米）](rmse_0f945fb/summary.csv)和[误差曲线](rmse_0f945fb/rmse.png)。

## Hilti 与 Newer College

[2026-12-23 Batch-LIO 前端对照](batch_frontend_20261223/README.md)记录了运行时优化的逐帧一致性、分位耗时，以及 IMU 积分、时间分组、残差降权和稀疏补匹配的独立实验。

[2026-12-17 前端验证](dataset_20261217_1057/README.md)覆盖 Hilti exp18、Quad-Easy 和 Quad-Medium，共 14 次回放。可按需查看[交互报告](dataset_20261217_1057/report.html)、[指标 CSV](dataset_20261217_1057/analysis/summary.csv)、[组间差值](dataset_20261217_1057/analysis/changes.csv)和[运行环境](dataset_20261217_1057/provenance/)。

本地完整批次含 `runs/` 和 `experiment.zip`，二者不进入 Git。完整文件都在本机时可从仓库根目录核对摘要。

```bash
(
  cd validation/dataset_20261217_1057 &&
  sha256sum -c SHA256SUMS --quiet &&
  sha256sum -c experiment.zip.sha256
)
```

前端回放关闭了回环和固定地图定位。要验证后两项能力，请使用 [NCD 验收方案](../docs/experiments/ncd-protocol.md)及[回环与定位用例清单](loop_localization/cases.json)。

## Hawkins 长走廊

| 查阅目的 | 记录 |
| --- | --- |
| 原始实验和数据准备 | [早期走廊实验](hawkins_corridor/README.md) · [正式批次说明](hawkins_v2/README.md) |
| 离线建图与重定位 | [退化实验结果](hawkins_v2/degenerate_report.md) · [验收证据](degenerate_evidence/) |
| 前端与漂移 | [前端分析工具](hawkins_frontend/) · [漂移研究](hawkins_drift/README.md) |
| 地图约束和验证策略 | [几何诊断](hawkins_geometry/README.md) · [共识验证](hawkins_consensus/README.md) · [精配准分析](hawkins_refine/README.md) |
| 可观测性 | [评估报告](hawkins_v2/observability_report.md) · [证据与复核](observability_evidence/README.md) |

历史记录包含当时的绝对路径、源码摘要和补丁。Hawkins 报告中的 `outbound/mapping/`、`full/`、`localization/` 和测试日志链接指向原实验机的文件。复核法向量对照还需要 `hawkins_geometry/before.tar`，核对退化实验清单需要 `degenerate_evidence/final/`。复跑时请使用新的输出目录，并保留原批次的清单。
