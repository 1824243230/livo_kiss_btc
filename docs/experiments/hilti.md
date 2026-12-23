# Hilti exp18 走廊退化对照

请按照[根目录 README](../../README.md) 在仓库根目录构建工作区并加载 ROS 环境。以下命令均在仓库根目录运行。每次复跑使用新的输出目录。

在这条走廊上，优先考虑全程精度时用 `super_lio:=true`，优先考虑退化段相对运动和入图连续性时用 `robust_livo:=true`。不指定参数时默认使用纯 LIO。下面分别记录了退化增强修复、Super-LIO 前端对照和 LIVO 退化恢复三个批次。

## 修复验证

在 `Hilti-2021_exp18_corridor_lower_gallery_2` 原始数据上，修复了 LIVO 退化增强全开时的建图启动失败与轨迹发散问题。两组全开配置均在首个位姿后约 0.15 秒首次写入正式地图。该批次的 19 项工作区回归测试全部通过。

| 建图模式 | 修复前允许入图帧数 | 修复后允许入图帧数 | 位置 RMSE | 姿态 RMSE |
|---|---:|---:|---:|---:|
| LIVO 退化增强全开 | 0 / 4,154 | 3,390 / 4,154 | 7.46 cm | 1.386° |
| LIO 退化增强全开 | 0 / 4,088 | 2,672 / 4,088 | 9.00 cm | 1.755° |
| LIO 仅开启退化保护 | 2 / 4,088 | 4,088 / 4,088 | 10.08 cm | 1.812° |

表中误差来自修复后的无回环轨迹。各组在 766 个共同 IMU 真值时刻插值并做无尺度 SE(3) 对齐。末尾约 22.7 秒缺少真值，未计入评分。另按 LIVO 自身的位姿时刻对齐检查，起步 0.3 秒内有 4 次姿态误差超过 5°，峰值为 5.26°。

## 运行方法

[`hilti_exp18.launch`](../../src/yh_livo/launch/hilti_exp18.launch) 建图默认启用 [pv10+i900+be0.1+κth0.03 LIO](../../src/yh_livo/config/hilti_exp18_lio.yaml)。平面方差项乘以 10，用前 900 条 IMU 样本初始化，激光束角误差为 0.1°，平面度比值阈值为 0.03。视觉仍按原始图像时刻运行并切分点云，联合更新中的视觉权重为零。传入 `map_path` 的已有地图定位流程沿用原配置。

以下命令直接读取原始 bag。各组保留 cam0、PandarXT-32 和 IMU 的原始消息与采集时间，沿用标定时差，关闭回环。启动参数 `mapping_img_rate_hz:=0` 将 `common/img_rate_hz` 设为 0，关闭相机限频。

```bash
bag="$PWD/data/Hilti-2021_exp18_corridor_lower_gallery_2/exp18_corridor_lower_gallery_2.bag"
output="$PWD/src/yh_livo/Log/exp18_$(date +%Y%m%d_%H%M%S)"
run_exp18() {
  local name="$1"
  shift
  roslaunch yh_livo hilti_exp18.launch direct_bag_path:="$bag" output_dir:="$output/$name" \
    loop_enabled:=false record_observations:=true "$@"
}
run_exp18 enhanced enhanced:=true
# 可选对照
run_exp18 lio
run_exp18 lio_enhanced lio_only:=true enhanced:=true
run_exp18 baseline lio_only:=false
run_exp18 visual frontend_profile_file:="$PWD/src/yh_livo/config/hilti_exp18_visual.yaml"
```

检查日志中的 `[ DIRECT BAG ] finished` 和 `[ CAMERA INPUT ]`，本包应读入 4,376 张 cam0 图像、1,094 帧雷达和 43,656 条 IMU，且 `rate_filtered`、`queue_evictions` 均为零。初始化和缺少有效雷达点的图像时刻记录在 `rejected_observations.csv`。

`enhanced:=true` 单独使用时在原始 LIVO 参数上加载[退化增强配置](../../src/yh_livo/config/hilti_exp18_degeneracy.yaml)。同时指定 `lio_only:=true` 可保留上述 LIO 参数并叠加增强配置。`frontend_profile_file` 可替换增强配置，例如上面的 `visual` 仅开启[局部视觉质量评估](../../src/yh_livo/config/hilti_exp18_visual.yaml)。方向求解优先于相对先验和自适应阈值，两者不会叠加放大方向门控。

方向模式在启动阶段把之前的雷达切片暂存于独立索引，最长 0.5 秒、最多 32 个切片。时间回退或惯性传播中断后，旧索引不能再用于匹配。后续观测通过几何支持、可观测性和方差检查才写入正式地图，之前暂存的点不会补写。可通过 `observations.csv` 的 `admitted`、`reason` 与 `livo_quality.csv` 的 `map_blocked` 核对。

纯 LIO 下，视觉权重为零不会被计作视觉失效。单独启用 `enhanced:=true` 的 LIVO 在起步时仍融合有效的视觉信息，首次成功使用达到质量阈值的视觉观测后，低视觉质量才参与退化保护。完全缺少观测时，启用姿态保持的系统会保留当前时刻的 IMU 姿态预测，避免转弯时反复恢复旧朝向。

## Super-LIO 前端选项

在上面的 `run_exp18` 函数定义后执行以下命令。两组均启用退化增强，保持原始传感器频率。默认启动和单独传入 `enhanced:=true` 时保留原算法。已有地图定位沿用原有 BTC、KISS-Matcher 和 small_gicp 流程。

```bash
run_exp18 super_livo super_lio:=true
run_exp18 super_lio super_lio:=true lio_only:=true
```

本项目参考 [Super-LIO 的 OctVoxMap 和观测更新](https://github.com/Liansheng-Wang/Super-LIO/tree/c13c5de2b7c714f1a7242fb9867d41a9ead53c74/src/super_lio)，将邻域搜索适配到已有的八叉树平面地图。切片仍按原时刻参与估计，点与平面的协方差、SAIF 可观测性和正式入图检查均保留。

| 参数 | [LIVO](../../src/yh_livo/config/hilti_exp18_super_livo.yaml) | [纯 LIO](../../src/yh_livo/config/hilti_exp18_super_lio.yaml) | 作用 |
|---|---|---|---|
| `lio/ordered_neighbors_en` | 开 | 开 | 本格缺失或匹配失败时，按到体素的最小距离检查最多 7 个相邻格。通过范围和协方差检验后，每点只保留似然最大的一个平面。 |
| `lio/neighbor_radius_ratio` | 0.25 | 0.25 | 邻格最小距离上限相对于根体素边长的比例，取值在 (0, 0.5]。0.5 m 根体素对应 0.125 m 上限。 |
| `preprocess/closest_to_center_en` | 关 | 开 | 将扫描体素质心替换为距中心最近的真实回波，保留原始点字段。 |
| `lio/selective_reassoc_en` | 关 | 开 | 第一次位姿修正后只重查跨格、残差超限或发生明显移动的未匹配点，每个切片最多重查一次。 |

临时地图阶段沿用原有采样与关联方式。正式地图建立后，按 2 m 参考距离估算位姿不确定性，低于测距噪声才允许启用新策略。视觉参与时，选择性重搜还要求已建立跟踪、视觉权重至少为 0.5 且未触发退化保护。纯 LIO 不使用视觉评分。邻域搜索和选择性重搜适用于固定尺寸八叉树关联，即 `saif/baseline_lio_association_en=true`，且关闭 `lio/adaptive_support_en` 和 `lio/adaptive_voxel_en`。选择性重搜与 `lio/reassoc_each_iter_en` 互斥。

以下六组对照均使用退化增强全开的 Hilti exp18 配置，按上文的 766 个共同真值时刻评估，关闭回环。粗体标出 `super_lio:=true` 选用的配置。LIVO 优先缩短建图停顿并降低位置误差，姿态 RMSE 增加了约 0.036°。纯 LIO 下三项组合的位置误差最低。结果只覆盖本次走廊序列。

| 新增功能 | LIVO 位置 / 姿态 RMSE | LIVO 入图数 | 纯 LIO 位置 / 姿态 RMSE | 纯 LIO 入图数 |
|---|---:|---:|---:|---:|
| 全关 | 7.46 cm / 1.386° | 3,390 | 9.00 cm / 1.755° | 2,672 |
| 真实点采样 | 9.91 cm / 1.811° | 3,369 | 8.24 cm / 1.639° | 2,763 |
| 邻域搜索 | **7.15 cm / 1.422°** | **3,554** | 8.49 cm / 1.760° | 2,884 |
| 选择性重搜 | 8.12 cm / 1.396° | 3,431 | 9.35 cm / 1.951° | 2,767 |
| 邻域搜索和选择性重搜 | 7.79 cm / 1.493° | 3,530 | 11.24 cm / 1.543° | 2,724 |
| 三项全开 | 12.82 cm / 1.894° | 3,460 | **7.99 cm / 1.724°** | **2,847** |

串行复跑时，推荐配置将 LIVO 最长连续未入图时间从 4.475 秒缩短至 1.950 秒，纯 LIO 从 1.700 秒缩短至 1.150 秒。单次离线回放的前端 P99 耗时有所增加，LIVO 从 14.12 ms 增至 14.65 ms，纯 LIO 从 15.22 ms 增至 19.27 ms。这些计时不包含完整的传输和调度延迟。序列末尾约 22.7 秒缺少真值，仅检查轨迹连续性和入图状态。

可用[回放脚本](../../scripts/run_hilti_frontend.sh)复现实验。每次运行分别保存参数、日志和轨迹。[评分脚本](../../scripts/evaluate_hilti_frontend.py)校验相机时间戳、雷达及 IMU 切片摘要、轨迹覆盖和入图条件。输出中的 `REVIEW` 提醒检查这次步行数据中超过 10 m/s 的峰速或超过 5 秒的入图停顿。LIVO 单开真实点采样时最长停顿为 5.025 秒，触发该提示。

```bash
bash scripts/run_hilti_frontend.sh livo control recommended
bash scripts/run_hilti_frontend.sh lio control recommended
# 依次比较原算法、真实点、邻域搜索、选择性重搜、搜索与重搜、三项同时启用
bash scripts/run_hilti_frontend.sh livo
bash scripts/run_hilti_frontend.sh lio
```

## LIVO 退化恢复

定义好上面的 `run_exp18` 函数后执行 `run_exp18 robust robust_livo:=true`，或用下面的脚本连续运行原推荐配置和[退化恢复配置](../../src/yh_livo/config/hilti_exp18_robust_livo.yaml)。默认启动、`super_lio:=true`、纯 LIO 和已有地图定位保留原行为。显式传入 `lio_only:=true` 时，启动文件会忽略 `robust_livo:=true`。

### 跟踪和入图条件

- 连续两次联合求解成功、视觉质量达标，且每次覆盖至少 3 个图像块、激光支持数至少为 6、几何秩至少为 3、联合可观测秩为 6，才启动参考帧管理。空白图像和无可用观测的帧不会挤掉已有参考帧。
- `sa_vio/reference_age_s` 限制参考帧连续失去支持的时长。低速时，若视角变化小且同一帧仍有至少 3 个通过检验的独立匹配，延长保留时间，保留原位姿和累计使用次数。临近过期时允许相近位姿补帧，图像时间回退时清空窗口。设置为 0 可恢复原窗口策略。
- 启用 `sa_vio/adaptive_noise_en` 后，至少有 8 个图块通过投影、视角、视差和绝对残差检查时，用灰度残差的中位数绝对偏差估计噪声。将经验标准差下限设为 2 个灰度级，每个图块仍须通过纹理、相关性和创新检验。
- 同一圈激光会被多张图像切分。退化保护期间，要求 0.2 秒内两次来源互不重叠的扫描均提供满秩几何，单独用激光和联合求解得到的最弱方向权重均达到 `saif/scan_recovery_min_gate`，平均归一化创新平方不超过 1。仍检查速度、匹配数、匹配比例、后验方差和入图调度，只写入当前切片，保留保护期降权。实际入图后才消耗前次证据。设置门槛为 0 可关闭跨扫描恢复。

### 复现和评分

```bash
out="$PWD/src/yh_livo/Log/exp18_recovery_$(date +%Y%m%d_%H%M%S)"
OUTPUT_DIR="$out" bash scripts/run_hilti_frontend.sh livo recommended robust
/usr/bin/python3 -B scripts/compare_hilti_degeneracy.py "$out/recommended" "$out/robust"
# 无需数据包的评估和启动参数测试
/usr/bin/python3 -B scripts/test_compare_hilti_degeneracy.py
```

[对照脚本](../../scripts/compare_hilti_degeneracy.py)先校验传感器输入和入图记录，固定首组最长连续未入图区间，再以相同时刻评估各组。最长停顿从上一次成功入图开始计时。另统计首个估计切片后第 49 秒到第 61 秒前的低速段。区间绝对误差沿用全程 766 个真值时刻的同一次刚体对齐。相对误差从区间内第一个真值位姿起算，反映这段运动本身的漂移。切换配置时保持基线目录在第一个参数。

### 结果与限制

在 exp18 上关闭回环，按原始频率串行回放。三组均使用 30 个 IMU 样本初始化，4,376 个图像时间戳和 4,154 个估计切片的雷达与 IMU 输入校验一致。首版为前一轮保存的回放结果。基线最长停顿包含 77 个切片和 19 个真值位姿。基线另有 4 段停顿达到 0.2 秒。全部 5 段共 186 个切片，其中 4 段有足够真值，逐段重置起点后合并 26 个相对位姿误差计算 RMSE。

| 指标 | 原推荐 LIVO | 首版退化恢复 | 本次退化恢复 |
|---|---:|---:|---:|
| 4 段合并相对位置 / 姿态 RMSE | 3.019 cm / 0.441° | 2.340 cm / 0.353° | 2.410 cm / 0.266° |
| 5 段合计入图切片 | 0 / 186 | 83 / 186 | 86 / 186 |
| 基线最长停顿内相对位置 / 姿态 RMSE | 3.555 cm / 0.510° | 2.762 cm / 0.410° | 2.858 cm / 0.298° |
| 同区间全程对齐后的位置 / 姿态 RMSE | 6.631 cm / 0.745° | 4.853 cm / 0.737° | 6.559 cm / 0.870° |
| 同区间入图切片 | 0 / 77 | 45 / 77 | 50 / 77 |
| 低速段视觉质量为零的切片 | 0 / 480 | 157 / 480 | 0 / 480 |
| 低速段相对位置 / 姿态 RMSE | 0.400 cm / 0.094° | 0.387 cm / 0.105° | 0.329 cm / 0.104° |
| 全程视觉质量为零的切片 | 334 / 4,154 | 584 / 4,154 | 246 / 4,154 |
| 全程最长连续未入图时间 | 1.950 s | 1.650 s | 1.700 s |
| 全程入图切片 | 3,554 / 4,154 | 3,549 / 4,154 | 3,638 / 4,154 |
| 全部 766 个真值时刻的位置 / 姿态 RMSE | 7.148 cm / 1.422° | 8.075 cm / 1.606° | 7.380 cm / 1.538° |
| 前端单帧 P99 耗时 | 13.760 ms | 14.815 ms | 13.908 ms |

与原推荐配置相比，本次配置在 4 段停顿内的相对位置和姿态 RMSE 分别下降 20.2% 和 39.7%，全程位置和姿态 RMSE 分别增加 3.2% 和 8.2%。本次全程有 4 个切片由跨扫描确认直接放行，基线最长停顿内仅 1 个，其余均经常规入图流程。与首版相比，全程位置 RMSE 下降 8.6%，4 段合并的相对位置 RMSE 增加 3.0%。

优先考虑退化段相对运动和入图连续性时使用 `robust_livo:=true`，优先考虑全程精度时保留 `super_lio:=true`。本次最长停顿出现在末尾缺少真值的 22.694 秒内，无法判断该段定位精度。该批次只覆盖 exp18，且同一序列同时用于参数选择和评估。耗时为单次回放统计，受运行负载影响。

后续的[多序列前端实测报告](../../validation/dataset_20261217_1057/README.md)提供了 Hilti 复测和 NCD 的跨场景对照。NCD 四组增强回放均未触发退化保护，不能据此确认跨扫描恢复在其他场景的效果。
