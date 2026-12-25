# Batch-LIO 思路在 SA-LIVO 联合前端的验证

[工作区](../../README.md) · [参数文件](../../src/yh_livo/config/batch/) · [回放和评分脚本](../../scripts/benchmark_batch_frontend.py)

## 性能和精度

Hilti 和 Quad-Easy 上建议先试 [optimized.yaml](../../src/yh_livo/config/batch/optimized.yaml)。Hilti 的两次对照交换了运行顺序，平均前端耗时分别下降 18.16% 和 9.45%。两次都保留了 4,154 个位姿和 3,638 次入图。Quad-Medium 上建议优先验证单项 [compact.yaml](../../src/yh_livo/config/batch/compact.yaml)。

共完成 26 次原始数据回放，并独立复算全部评分。三条序列的纯性能组均与各自原有 robust 配置的轨迹及逐帧观测文件完全一致。[汇总 CSV](summary.csv)保留每次运行的指标和文件摘要，可与 [历史批次校验清单](../dataset_20261217_1057/SHA256SUMS)中对应的 `runs/<group>/robust/` 条目核对。

下表的耗时均按 `profile → optimized` 排列，单位为 ms。两组均开启相同的计时日志，位置误差相同。先启动列记录实际回放顺序。

| 序列 | 先启动 | 前端均值 | 前端 P50 | 前端 P99 | 关联均值 | 位置 RMSE，cm |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Hilti exp18 | profile | 3.903 → 3.194 | 2.438 → 2.017 | 16.456 → 13.444 | 0.650 → 0.400 | 7.380 |
| Hilti exp18 复测 | optimized | 3.365 → 3.047 | 2.155 → 1.997 | 13.967 → 12.576 | 0.351 → 0.335 | 7.380 |
| NCD Quad-Easy | profile | 9.331 → 6.952 | 9.157 → 6.503 | 18.866 → 13.585 | 1.224 → 1.187 | 6.774 |
| NCD Quad-Medium | optimized | 7.599 → 6.479 | 7.531 → 6.002 | 12.235 → 14.172 | 0.777 → 0.967 | 5.612 |
| NCD Quad-Medium 复测 | profile | 8.052 → 6.580 | 7.907 → 5.908 | 14.162 → 15.004 | 0.927 → 1.114 | 5.612 |

Hilti 上申请 1、2、4 个关联线程的事件分别有 1,716、1,581、857 个，缓存累计命中 3,027,148 次，含空体素查询。第一次对照中，`compact` 单独启用的前端均值为 3.375 ms，`runtime` 为 3.342 ms。同一配置两次计时也有波动，不能将各项耗时差直接相加。

Easy 保留 5,964 个位姿，5,957 次入图。Medium 保留 5,722 个位姿，5,717 次入图。Easy 和 Medium 各有 5,845 和 5,495 个事件仍申请 4 个线程。Easy 的前端均值下降 25.5%，关联均值只下降 3.0%，整体耗时变化不能单独归因于查询缓存或动态线程。

Medium 第一轮的 P99 增加了 15.8%。分别在两组内取前端最慢的 58 帧，其平均关联耗时从 1.67 ms 增到 4.28 ms，扣除关联后的平均耗时都约为 12.52 ms。两组各按自身耗时排序，入选帧可能不同。交换启动顺序后，前端均值仍然下降，P99 再次增加了 5.9%。

在 Medium 复测的最后一组只启用 `compact` 和统计。前端均值为 5.863 ms，P99 为 11.259 ms，相比同轮 `profile` 分别下降 27.2% 和 20.5%。该单项只测了一次，未排除运行顺序和系统负载的影响。对长尾延迟有要求的系统建议保留原配置，先在目标硬件上复测该单项。

### 会改变估计结果的配置

这些配置仅在 Hilti exp18 单独测试，均未加入 `optimized`。位置误差单位为 cm，姿态误差单位为度，表内误差均为 RMSE。固定区间取自同一份历史记录。

| 配置 | 全程位置 | 全程姿态 | 1 秒相对位置 | 固定区间相对位置 | 固定区间相对姿态 | 固定区间入图 / 186 | 全程入图 / 4,154 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| profile | 7.380 | 1.538 | 2.607 | 2.410 | 0.266 | 86 | 3,638 |
| midpoint | 9.565 | 1.474 | 2.679 | 2.214 | 0.289 | 83 | 3,619 |
| windows | 8.678 | 1.541 | 2.770 | 2.228 | 0.245 | 84 | 3,638 |
| cauchy | 9.096 | 1.562 | 2.567 | 2.402 | 0.277 | 101 | 3,608 |
| sparse | 8.327 | 1.629 | 2.819 | 2.205 | 0.349 | 80 | 3,633 |

- 时间分组形成 7,377 组，其中 933 组偏弱，首轮共有 6,640 个通过创新门限的点被降权。最长连续暂停入图从 1.700 秒缩短到 1.550 秒。固定区间的两项误差都减小，全程位置误差增加 1.298 cm。
- 中点积分改善了全程姿态，位置误差增幅最大。Cauchy 在 3,402 个事件中启用，固定区间入图增加 15 次，全程入图减少 30 次。稀疏补匹配增加 4,768 个门限前候选，1 秒相对位置误差增加约 0.212 cm。
- 保留原有 robust 估计和入图配置。若继续研究分组，优先验证如何识别确实需要保护的退化事件。固定区间仅有 26 对相对运动，且其中 18 对来自同一段，局部收益需要在独立走廊数据上复验。

## 改动范围

保留原有相机时刻的联合状态更新、独立扫描交叉确认和入图门限。所有新算法开关默认关闭。两处边界处理对所有配置生效。启动时拒绝小于 1 的 `lio/max_iterations`，相机切分时将因浮点舍入产生的下一帧负起始偏移归零。

| 配置 | 作用和适用条件 |
| --- | --- |
| `baseline`、`profile` | 均使用原有 robust LIVO。前者关闭新增统计，后者只记录 `[ SA-BATCH ]`。 |
| `dynamic` | 根据待关联点数申请线程。少于 128 个用 1 个，128 到 1023 个最多用 2 个，更多点用编译时上限，本机为 4 个。 |
| `reuse` | 复用变换点云和关联临时空间，保留当前事件的有效标志与点序。 |
| `cache` | 有序八叉树查询使用每线程 128 项缓存。键完整匹配，空格也可命中。每次关联结束后释放，地图变更后重新查询。 |
| `compact` | 将通过门限的观测存入连续数组，按平面分区和输入顺序归约，保留原有累加次序和每个分区的支持上限。需要方向可观测性融合。 |
| `runtime`、`optimized` | `runtime` 组合前三项运行时改动，`optimized` 再加入 `compact`。 |
| `midpoint` | IMU 片段跨相机边界时插值，用半步姿态投影比力和线性化，按回波时刻积分角速度。平移采用分段常加速度近似。 |
| `windows` | 对已去畸变的降采样点按时间分组。根据预测速度、事件内角速度峰值、2 cm 平移与 0.01 rad 转角计算 1–15 ms 的目标时长。组内不足 6 个不同平面分区或约束秩不足 3 时，尽量延长至 15 ms。仍弱的组将信息权重乘 0.75。 |
| `cauchy` | 首次线性化时，若上次事件未触发退化保护且有至少 32 个有效创新，用归一化残差绝对值的中位数估计尺度，限制在 1.5 到 3。取原 Huber 与 Cauchy 权重的较小值，保留硬门限。 |
| `sparse` | 原有匹配失败后，从尚未成面的未初始化体素中每格最多取 4 个真实点，并检验当前扫描和局部地图的平面一致性。两侧协方差投影到法向，最多生成一条点到面约束。 |

时间分组只在当前相机事件内调整点的权重。robust 仍用质心采样，分组时间来自降采样点的时间字段。系统没有在每个小组单独更新或发布位姿。稀疏补匹配借用了双侧协方差的思路，未接入完整的三维 GICP 求解。原有永久地图、BTC 和 KISS-Matcher 保持不变。

## 如何复跑

从工作区根目录执行。需要 [2026-12-17 验证批次](../dataset_20261217_1057/README.md)使用的三个本地 bag、真值、标定、输入清单和评分工具。原始 bag 与回放输出不纳入 Git。每个命令使用新的输出目录，串行运行以免同机计时和包内辅助日志互相干扰。

```bash
./build.sh
source devel/setup.bash
./test.sh
cfg=src/yh_livo/config/batch
out=outputs/batch_$(date +%Y%m%d_%H%M%S)
bench=scripts/benchmark_batch_frontend.py
/usr/bin/python3 -B "$bench" hilti "$out/hilti" "$cfg"/{profile,optimized,runtime,compact,midpoint,windows,cauchy,sparse}.yaml
/usr/bin/python3 -B "$bench" hilti "$out/repeat" "$cfg"/{optimized,profile}.yaml
/usr/bin/python3 -B "$bench" easy "$out/easy" "$cfg"/{profile,optimized}.yaml
/usr/bin/python3 -B "$bench" medium "$out/medium" "$cfg"/{optimized,profile}.yaml
/usr/bin/python3 -B "$bench" medium "$out/medium_repeat" "$cfg"/{profile,optimized,compact}.yaml
```

每个 YAML 独立叠加在 robust 配置上。NCD 使用自己的传感器参数和 [方向融合配置](../dataset_20261217_1057/tools/ncd_directional.yaml)。每组子目录保留合并配置、ROS 参数快照、命令、退出码、日志、轨迹、观测及逐帧耗时。用 `--score-only` 和相同的组名列表可以重算输出目录内的汇总。

```bash
/usr/bin/python3 -B "$bench" hilti "$out/hilti" --score-only profile optimized runtime compact midpoint windows cauchy sparse
```

日常 Hilti 建图可在已有的 `roslaunch yh_livo hilti_exp18.launch robust_livo:=true` 命令后追加 `batch_profile_file:="$(rospack find yh_livo)/config/batch/optimized.yaml"`。此覆盖层只应用于建图。通用的 `mapping_livo_loop.launch` 也支持该参数。运行 `optimized` 时基础配置须启用有序邻域和方向融合。

## 如何读取指标

- [汇总表](summary.csv)的 `run` 列对应本机 `outputs/batch_20261223_1109/` 下的目录。`before/hilti` 是改动前的原始对照，`hilti` 是第一轮筛选，当时使用事件末角速度估计分组时长。主表使用最终构建的 `hilti_final`、`repeat`、`easy`、`medium` 和 `medium_repeat`，其中分组改为使用事件内角速度峰值。前两批的计时没有混入主表。
- 使用同一台 Intel Core Ultra 7 256V，Ubuntu 20.04、ROS Noetic、GCC 9、Release。直接读取原始 bag，cam0 使用原始时间戳，关闭回环和固定地图定位。基准源码为 `012055f`，新版本为本次工作区改动。
- 每次检查原始话题计数、相机帧入队、时间切片输入摘要、有限状态、入图条件、真值覆盖和轨迹间隔。对纯性能组逐一比较 `raw_trajectory.tum` 与 `observations.csv` 的 SHA-256。耗时文件不参与等价性比较。
- 位置和角度 RMSE 采用整条轨迹一次刚体对齐，无尺度调整。1 秒相对误差使用实测时间差在 1 秒 ± 50 ms 内且未跨真值中断的配对。Hilti 局部误差沿用 [历史推荐配置的暂停区间](../dataset_20261217_1057/analysis/hilti/recommended/pauses.csv)，按至少 200 ms 筛选得到 5 段、186 个切片。其中 4 段可计算 26 对相对运动，最后一段仅计入图次数。
- `frontend_ms` 沿用项目的相机事件计时，从降采样开始，涵盖视觉处理、联合估计及地图处理，未计入读包、先行 IMU 去畸变等开销。关联耗时累加该事件内的关联调用。线程数表示末次申请值，稀疏匹配数统计创新门限前的候选。单机离线测量会受调度和负载影响。

## 回归测试

最终 Release 构建成功，`./test.sh` 的 25 个 CTest 测试全部通过。新增检查涵盖相机切分舍入、IMU 跨帧积分和拒绝回滚、窗口时长和弱约束、稀疏匹配拒绝条件、缓存生命周期、平面信息归约等价性、启动配置叠加和评分异常输入。完整日志位于本次输出根目录的 `build-final.log` 与 `tests-final.log`。
