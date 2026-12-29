# YH-LIVO 在 6 个数据包上的位置 RMSE

2026-12-29 在合入 `degrade` 的 [`0f945fb`](https://github.com/1824243230/livo_kiss_btc/commit/0f945fbcc5313825bd9e572e417d34e96623829b) 上重新编译，使用 `data` 中的 6 个 ROS 包进行 11 组建图回放。每种配置回放一次。另外，关闭回环复测了 exp18 的 robust 模式，并用 Easy 地图做了一次 Medium 冷启动定位。

## 建图轨迹

表中位置误差的单位为厘米。匹配后对每条轨迹独立做固定尺度 SE(3) 刚体对齐，位置 RMSE 为三维欧氏距离平方的平均值再开方。P95 表示 95% 的匹配点误差不超过该值。各数据包的真值密度和覆盖范围不同，分别报告结果。

| 数据集 | 位姿数 | 评分时刻数 | 前端 RMSE | 最终 RMSE | 最终 P95 | 最终轨迹 |
|---|---:|---:|---:|---:|---:|---|
| Quad Easy | 5,964 | 5,961 | 7.02 | **4.38** | 8.26 | 后端优化，73 条回环边 |
| Quad Medium | 5,722 | 5,718 | 5.85 | **4.81** | 8.90 | 后端优化，69 条回环边 |
| Hilti exp07 | 5,249 | 6 | 4.45 | **4.45** | 5.72 | 仅 6 个测量点，0 条回环边 |
| Hilti exp18 | 4,154 | 788 | 11.71 | **11.71** | 29.57 | `robust_livo:=true`，0 条回环边 |
| Hawkins RC2 | 2,756 | 1,366 | 140.15 | **17.30** | 28.55 | 走廊在线修正，关闭 BTC |
| UZH Tracking Area Run 2 | 891 | 8,900 | 22.03 | **22.03** | 29.57 | Ouster，0 条回环边 |

[主表 CSV（厘米）](results.csv) · [11 组建图结果（米）](summary.csv) · [完整指标与对齐矩阵](summary.json) · [输入清单](inventory.json)

![六组轨迹在匹配时段内的三维位置误差](rmse.png)

## Hilti exp18 的配置对比

本次主表选用面向走廊退化恢复的 `robust_livo:=true`。默认纯 LIO 的初始化较长，另外三种 LIVO 配置多覆盖了起步时的 22 个真值时刻。直接比较参数时，使用仓库脚本规定的 **766 个共同 IMU 真值时刻**，并在此范围内重新对齐。该包结尾约 22.694 秒缺少真值，未计入任何一组的评分。

| 配置 | 各自可匹配时刻数 | 可匹配范围 RMSE（cm） | 共同范围 RMSE（cm） | 共同范围姿态 RMSE（°） |
|---|---:|---:|---:|---:|
| `enhanced:=true` | 788 | 9.07 | **8.14** | 1.400 |
| 默认纯 LIO | 766 | 9.74 | 9.74 | 1.866 |
| `robust_livo:=true` | 788 | 11.71 | 10.57 | 1.429 |
| `super_lio:=true` 联合 LIVO | 788 | 11.73 | 10.70 | 1.604 |

以上对比均取前端轨迹。默认纯 LIO 和 Super 关闭回环。enhanced 与 robust 开启了回环，均未建立回环边。用仓库 [run_hilti_frontend.sh](../../scripts/run_hilti_frontend.sh) 额外关闭回环复测 robust，得到 10.5717 cm。两次 robust 回放的前端轨迹文件逐字节一致。输入保留 43,656 条 IMU、1,094 帧雷达和 4,376 张 cam0 图像。

本次共同范围内，enhanced 的位置 RMSE 最低。上一轮 `3498ed6` 的同名 enhanced 配置在相同范围测得 7.46 cm，本次为 8.14 cm。[2026-12-17 前端验证](../dataset_20261217_1057/README.md)记录了 Super 7.148 cm 和 robust 7.380 cm，本次编译和回放没有复现这两个数值。

[配置对照 CSV](exp18_comparison.csv) · [共同范围与对齐矩阵](exp18_common.json) · [评分脚本](../../scripts/evaluate_hilti_frontend.py)

## Hawkins RC2 长走廊

两次均从原始包重新解码 VLP-16 数据，使用传感器时间和校正后的 10 Hz 图像。每组读取 2,777 帧雷达、55,957 条 IMU 和 2,800 张图像。两次起始切片时均跳过早于首帧雷达的第一张图像。沿用仓库评测中参考刚体与 IMU 坐标系一致的假设。使用 [evaluate_hawkins.py](../../scripts/evaluate_hawkins.py) 在同一组 1,366 个真值时刻评分，详见[两种配置的对照 CSV](hawkins_comparison.csv)。

| 配置 | 雷达最近距离 | 局部前端 RMSE（m） | 最终 RMSE（m） |
|---|---:|---:|---:|
| [mapping_long_corridor.launch](../../src/yh_livo/launch/mapping_long_corridor.launch)，`corridor_mapping:=true` | 0.6 m | 1.40154 | **0.17297** |
| [hawkins_corridor.launch](../../src/yh_livo/launch/hawkins_corridor.launch)，BTC 回环 | 2.0 m | 1.78777 | 1.87055 |

同一次专用模式回放中，在线修正使位置 RMSE 降低 **87.66%**。该模式的 `local_trajectory.tum` 是局部前端，`raw_trajectory.tum` 已含在线修正。两种模式的雷达最近距离和建图参数也有差异，不能将两行之间的差异单独归因于代码版本。沿用上轮的 2,756 个估计时刻评分时，常规 BTC 模式为 1.78792 m 和 1.87071 m，见 [summary.csv](summary.csv) 的 `hawkins` 行。旧版和新版在此模式下得到的两条轨迹文件完全相同。

## 其余数据和固定地图定位

- **Quad Easy 和 Medium** 均使用 `ncd.launch camera:=cam0`。按 [HALO 外参](../../docs/experiments/ncd-protocol.md) 把 Base 真值转换到 IMU 坐标系，按估计时刻插值真值。两组前端和优化轨迹与上轮 `3498ed6` 的结果逐字节一致。
- **Hilti exp07** 采用 `hilti_exp07.launch camera:=cam0`。按随包标定将 IMU 位姿换算至测量杆尖端，按最近时刻匹配，最大时差为 12.12 ms。仅有的 6 个点同时参与对齐和评分，不能据此判断两点之间的轨迹误差。改用插值为 4.44 cm。沿用上轮的 exp18 增强配置（`exp07_enhanced`）回放同一包得到 5.11 cm。
- **UZH** 采用 `hilti_uzh.launch livox:=false`。真值时间仅保留两位小数，先对同一时刻的位置取均值，再把估计轨迹插值到真值时刻，故匹配数大于输出位姿数。原始真值第 2824、2860、3000 行的位姿完全相同，均与相邻记录相距约 10 米，而各组前后两个点间距不足 2 厘米。主表保留这些记录。仅在[敏感性复算](uzh/reference_sensitivity.json)中去掉这 3 行，得到 8,899 个匹配时刻和 **17.80 cm**，原始文件保持不变。
- **固定地图定位** 另用 Easy 优化地图及 BTC 索引，在 Medium 上无初值启动。只用 Easy 第一圈的 2,982 个点计算地图到真值的变换，Easy 第二圈的 2,979 个点用于验证。直接沿用此变换给 Medium 评分。首个处理的雷达时刻至首次有效输出间隔 4.398 秒，发布 5,596 个有效位姿，其中 5,593 个可评分，位置 RMSE 为 **5.77 cm**。该结果仅覆盖定位有效且有真值的时段。详见[定位指标](medium_on_easy/metrics.json)。

## 核查范围

数据标定和长走廊配置两项测试通过。各组回放均已核对输入计数、结束状态、轨迹时间戳和逐点误差。相机输入未限频，队列未挤出消息，启用后端的各组均无跳帧。Quad 的四条建图轨迹另用 [eval_ncd_ape.py](../../scripts/ncd/eval_ncd_ape.py) 复算。

[主表](results.csv)和 [exp18 配置对照表](exp18_comparison.csv)的“结果目录”列对应 [summary.json](summary.json) 中的序列名。该文件记录了匹配区间、位姿数量和对齐矩阵。原始 ROS 包、完整轨迹、地图和运行日志保留在本地。
