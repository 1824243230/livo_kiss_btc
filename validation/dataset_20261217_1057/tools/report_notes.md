# SA-LIVO 前端实测报告

[离线交互报告](report.html) · [全量指标 CSV](analysis/summary.csv) · [配置差值 CSV](analysis/changes.csv) · [原始回放目录](runs/) · [验算文件](provenance/)

本次在 2026-12-17 使用工作区内的三个原始 ROS bag 完成 14 次串行回放。每条轨迹只使用一台相机，保留采集频率及各自的传感器标定，关闭回环、固定地图定位和 PCD 导出。Quad-Hard 和 Stairs 只找到真值，没有对应的传感器包。

## 结论

- **Hilti 退化期间的相对运动误差更小，全程位置和姿态误差更大。** 相对原推荐版，增强版在 4 段有真值的停顿内，相对位置和姿态 RMSE 分别下降 20.2% 和 39.7%。全程位置由 7.148 增至 7.380 cm，姿态由 1.422° 增至 1.538°。两组的原始轨迹与观测文件均与此前同配置回放逐字节一致。
- **NCD 需要区分方向融合本身和额外的退化增强。** cam0 的 Easy 和 Medium 上，增强版相对原生的位置 RMSE 分别下降约 3.4% 和 3.5%。在相同方向融合与几何关联下，额外的增强分别只减少 0.0012 和 0.0115 cm。Easy cam3 增强版则比方向融合增加 0.0132 cm。
- Medium cam3 增强版全程位置 RMSE 为 5.644 cm，方向融合为 5.642 cm。全部四组 NCD 增强回放都已建立视觉跟踪，没有记录到保护激活或跨扫描直接恢复。这批数据可以评估正常场景的精度代价，不能单独证明恢复效果。
- **使用建议** 若全程绝对误差是 Hilti 的首要指标，保留原推荐配置。如果应用更看重退化时的相对运动和入图连续性，增强配置更合适。NCD 的四组对照用于考察迁移，单次、同一场地的细小差值无法推断其他场景的统计优势。

## 轨迹精度

下表均为 RMSE。三类误差分别描述整条轨迹的定位误差、约 1 秒内的相对运动误差和只用第一圈对齐后的第二圈误差。所有位置单位为厘米，姿态单位为度。表中保留三位小数便于复核，不代表传感器具有相应的测量精度。

{{accuracy}}

### 增强版相对各对照组的变化

差值按增强版减去对照组计算，负数表示误差降低。与方向融合基线比较可分离本次新增设置的影响。NCD 原生与方向融合的对比同时改变了几何关联、求解和视觉质量策略。

{{changes}}

### Hilti 退化区间

区间由原推荐版连续至少 0.2 秒没有入图的时刻决定。所有组使用相同区间，每段以第一个可用真值位姿为起点计算相对误差。5 段共有 186 个切片，其中 4 段有足够真值。合并这 4 段的 26 个相对位姿后，位置 RMSE 从 3.019 降至 2.410 cm，姿态 RMSE 从 0.441° 降至 0.266°。最长一段贡献 18 个样本。第 4 段只有 1 个相对位姿，位置误差由 0.451 增至 0.854 cm。

5 段入图切片从 0 增至 86，其中只有 2 个由跨扫描确认直接放行。全程有 4 次直接放行。末尾 22.694 秒没有真值，第 5 段只能统计入图、运行时间和视觉状态。Hilti 此前也用于参数选择，不宜视作独立测试集。

[分段明细](analysis/hilti/blocked_intervals.csv) · [前 100、后 666、低速段和最长停顿](analysis/hilti_degeneracy.txt) · [轨迹与误差图](analysis/hilti/comparison.png)

## 运行与观测

{{runtime}}

保护激活记录取自日志中 `SA-GUARD active=1`，直接恢复取自 `SA-RECOVERY`。原生 NCD 没有启用方向保护。零视觉质量只说明该切片的相机质量权重为零，不能单独判定系统跟踪失败。各模式的质量判据和入图条件不同。最长未入图按上次成功入图至最后一帧连续被拒绝的时间计算。

前端时间来自 `livo_quality.csv` 的 `frontend_ms`，不含整条 ROS 传输、读包和发布链路。逐组串行单次测量，期间有轻量评估和数据核验，尤其 Easy cam0 的部分回放同时进行了原始包读取。时间仅说明这次机器负载下的分布，不用于宣称确定的加速比。

## 输入完整性

{{input}}

用原始包索引与逐条传感器消息头核对相机、激光、IMU 的数量、首尾时刻和时间戳哈希。按相机事件将初始化、空激光、已输出位姿和无事件尾帧合并，重新校验全部相机时间戳。无事件尾帧表示包末已入队、未出现在成功或拒绝记录中的图像，单独核对了原包末尾时间。各组相机限频与队列淘汰均为零。

同一序列和相机内，各模式估计切片的时间戳、点数、点来源索引哈希、IMU 样本数、IMU 时间戳哈希均一致。每组的 `input_audit.json` 和 `metrics.json` 提供核对细节。输入哈希用于校验事件划分和消息顺序，不覆盖每个原始传感器数据字节。

## 配置与评分约定

- Hilti 使用 `hilti_exp18.launch` 的 `super_lio:=true` 和 `robust_livo:=true`，两者都以 LIVO 模式运行。NCD 每条路线分别使用 cam0 与 cam3，对每台相机分别验证原生、方向融合和增强设置。两台相机的时间偏移、相机外参和 IMU 噪声设置不同，跨相机比较反映整套配置的差异。
- NCD 原生保留仓库的 `ncd.yaml` 和相应相机配置。NCD 方向融合与增强均使用 [共同设置](tools/ncd_directional.yaml)，包括有序邻域搜索依赖的固定尺寸八叉树关联，再分别叠加原推荐和增强配置。没有移植 Hilti 的传感器标定或点云预处理参数。每组 `param_changes.json` 列出方向融合基线到增强版的参数变化。
- NCD 使用 `dataset/ground_truth/gt-nc-quad-{easy,medium}.csv` 纳秒时间，按 HALO 变换将 Base 真值转换到 Alphasense IMU。变换的旋转为 diag(1, −1, −1)，平移为 (0.038, −0.0084, 0.0651) m。标定取自本机相邻工作区的 HALO 描述文件，已保留 [来源版本](provenance/rig_source.txt) 和两个 xacro 文件。Hilti 采用配套 IMU 真值与项目既有的 766 个固定评分时刻，沿用 30 个 IMU 样本初始化。NCD 使用每组所有模式共同覆盖的原始真值时刻。
- 用线性位置插值和姿态球面插值将估计轨迹采到真实测量时刻。估计间隔大于 0.2 秒时拒绝评分，不外推。每条轨迹只用共同位置点拟合一次无尺度 SE(3) 变换并作用于完整位姿。姿态误差取相对旋转的角度。估计输出比真值密，原始文件夹的 `ape.txt` 是另一项交叉检查，它插值真值到估计时刻，采样权重不同。
- 1 秒相对误差使用最接近 1 秒、偏差不超过 50 ms 的真值对，跳过跨越大于 0.2 秒真值缺口的配对。样本可以重叠。NCD 两圈界点由 `ncd_easy.lap_boundary` 在真值路程的 25% 至 75% 范围内选择距起点最近的时刻。次圈单独评分时只使用首圈拟合，不用次圈重新对齐。
- 只有原始数据集中的 3 个可用 bag 参与实验。两个相机视角共用同一条路线，不能计为独立的新增场景。没有验证回环校正、生产环境实时吞吐或先验地图重定位。

## 保留的文件

- [每次运行](runs/)含 `params.yaml`、`launch.log`、`raw_trajectory.tum`、`observations.csv`、`rejected_observations.csv` 和 `livo_quality.csv`。NCD 还包含命令、开始结束时间、退出码、独立平移 APE 与辅助调试流。Hilti 的逐次核心输出均保留，包内共享的辅助文本流只归档了最后一次增强回放。
- [分析结果](analysis/)含指标、校验结果、每个真值时刻的误差、每对真值的 1 秒相对误差、排除的真值时间、统一坐标系的 TUM 轨迹、配准变换、最长停顿与分圈记录。各组图片可直接打开。[Hilti](analysis/hilti/comparison.png) · [Easy cam0](analysis/easy_cam0/comparison.png) · [Medium cam0](analysis/medium_cam0/comparison.png) · [Easy cam3](analysis/easy_cam3/comparison.png) · [Medium cam3](analysis/medium_cam3/comparison.png)
- [版本与输入](provenance/)含运行时 Git 提交、未提交的源码差异与未跟踪源码压缩包、二进制校验值、系统与标定信息、按传感器读取的原始包摘要。实验使用当时的工作区版本。压缩归档未重复打包约 28 GiB 的原始传感器包。
- 在验证目录下执行 `sha256sum -c SHA256SUMS` 复核所有归档文件。交互图可以离线打开，配套文件链接按本目录的相对路径解析。

## 重算与复现

在原项目根目录执行以下命令。如使用 ZIP 归档，请将它解压至项目的 validation 目录并保留原目录结构。重算会刷新衍生指标，原始回放不变。

```bash
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1
record="$PWD/validation/dataset_20261217_1057"
/usr/bin/python3 -B "$record/tools/score.py"
/usr/bin/python3 -B "$record/tools/windows.py"
/usr/bin/python3 -B "$record/tools/plot.py"
/usr/bin/python3 -B "$record/tools/tables.py"
/usr/bin/python3 -B "$record/tools/report.py"
/usr/bin/python3 -B "$record/tools/check.py"
```

需要重新回放时使用一个全新目录。按顺序运行，避免共享调试流互相覆盖。

```bash
out="$(mktemp -d "$PWD/validation/replay_XXXXXXXX")"
OUTPUT_DIR="$out/hilti" bash scripts/run_hilti_frontend.sh livo recommended robust
bash "$record/tools/replay_ncd.sh" "$out" cam0
bash "$record/tools/replay_ncd.sh" "$out" cam3
```
