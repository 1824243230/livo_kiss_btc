# Scenario→Test 覆盖账本

本表登记拟实现的行为验证。🔴 表示尚待实施。通过具名测试及对应故障反例后才标记 🟢。涉及实包的行还须记录实际分母和结果，算法未达标与测试用例失败分开报告。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| Hawkins 补充图像的可复核派生 | 校正与帧身份守恒 | `scripts/test_hawkins_suppression.py` | `test_frame_partition` | 1.1 / 1.2 / 4.2 | 🔴 |
| Hawkins 补充图像的可复核派生 | 派生输入错绑 | `scripts/test_hawkins_suppression.py` | `test_reject_misbound_frames` | 1.1 / 1.2 | 🔴 |
| 主事件与补充图像的因果配对 | 整纳秒归属与无副作用 | `src/yh_livo/tests/replay_runtime_test.cpp` | `TrackingTimeBoundary` | 3.1 / 3.2 / 4.2 | 🔴 |
| 主事件与补充图像的因果配对 | 补充帧迟到与连续段中断 | `src/yh_livo/tests/replay_runtime_test.cpp` | `TrackingDiscontinuity` | 3.1 / 3.4 / 4.2 | 🔴 |
| 独立几何可观测性 | 先验不改变几何分类 | `src/yh_livo/tests/corridor_geometry_test.cpp` | `IndependentGeometry` | 2.1 / 2.2 / 4.3 | 🔴 |
| 独立几何可观测性 | 等价变换与证据不足 | `src/yh_livo/tests/corridor_geometry_test.cpp` | `StableGeometryProjector` | 2.1 / 2.2 | 🔴 |
| 独立几何可观测性 | 端面恢复与迭代重试 | `src/yh_livo/tests/corridor_geometry_test.cpp` | `GeometryRecoverySequence` | 2.2 / 2.3 / 4.3 | 🔴 |
| 激光退化抑制与噪声补偿 | 弱向抑制与强向保留 | `src/yh_livo/tests/corridor_projection_test.cpp` | `LaserOnlyProjection` | 2.3 / 2.4 / 4.3 | 🔴 |
| 激光退化抑制与噪声补偿 | 噪声传播与多次线性化 | `src/yh_livo/tests/corridor_projection_test.cpp` | `ProjectedPosterior` | 2.3 / 2.4 | 🔴 |
| 激光退化抑制与噪声补偿 | 视觉互补与无效回退 | `src/yh_livo/tests/corridor_projection_test.cpp` | `VisualSurvivesProjection` | 2.4 / 3.3 / 4.3 | 🔴 |
| 跨关键帧视觉纵向约束 | 有尺度的纵向位移 | `src/yh_livo/tests/corridor_visual_test.cpp` | `MetricLongitudinalTrack` | 3.2 / 3.3 / 4.3 | 🔴 |
| 跨关键帧视觉纵向约束 | 同源排除与坏匹配 | `src/yh_livo/tests/corridor_visual_test.cpp` | `RejectReusedTracks` | 3.2 / 3.3 / 4.3 | 🔴 |
| 跨关键帧视觉纵向约束 | 跨帧相关与预算 | `src/yh_livo/tests/corridor_visual_test.cpp` | `CorrelatedTrackWindow` | 3.3 / 3.4 / 4.3 | 🔴 |
| 试验隔离与一致发布 | 缺省关闭与仅诊断 | `src/yh_livo/tests/replay_runtime_test.cpp` | `CorridorModeIsolation` | 1.3 / 2.2 / 3.1 / 3.4 / 4.2 / 4.3 | 🔴 |
| 试验隔离与一致发布 | 状态发布和地图一致 | `src/yh_livo/tests/replay_runtime_test.cpp` | `CorridorAtomicPublication` | 2.4 / 3.4 / 4.2 / 4.3 | 🔴 |
| Hawkins 退化抑制的受控验证 | 冻结与前缀隔离 | `scripts/test_hawkins_suppression.py` | `test_frozen_prefix` | 1.2 / 3.4 / 4.1 / 4.2 / 4.3 | 🔴 |
| Hawkins 退化抑制的受控验证 | 区分判向抑制和补偿收益 | `scripts/test_hawkins_suppression.py` | `test_stage_attribution` | 4.1 / 4.3 | 🔴 |
| Hawkins 退化抑制的受控验证 | 实时首发与独立复算 | `scripts/test_hawkins_suppression.py` | `test_live_score_recheck` | 1.2 / 4.1 / 4.3 | 🔴 |

## 关键断言与反例

- `test_frame_partition`　核对全量时间集合与逐像素摘要，对同序号错时、插帧、频率取整丢图注入反例。
- `test_reject_misbound_frames`　替换外参、掩码、帧内容或已有目标应失败，校验失败后的状态与旧摘要。
- `TrackingTimeBoundary`　用真实量级 epoch 和 ±1、157 ns 在旧模式关闭时穿过预处理、排序及 IMU 实际去畸变，核对左界、右界、整组身份、点坐标、无点时 F 连乘、主输入不变。
- `TrackingDiscontinuity`　注入阻塞、乱序、主传感器间断和新会话，核对撤销后时间原点、来源、F 与克隆清理及退出解绑，无重复提交、正常主路溢出仍拒绝。
- `IndependentGeometry`　分别缩放先验并设非对角项，交换视觉强弱和正反运动，核对三类理想几何与独立增益。
- `StableGeometryProjector`　旋转世界坐标 37° 使旧网格跨界，比较局部分片身份、权重、还原投影和独立支持，构造重根跨门限、全部无效、真三弱与未知的分支。
- `GeometryRecoverySequence`　比较一次与四次迭代、失败后重试的解除帧号，移除端面或跳过提交不得提前解除。
- `LaserOnlyProjection`　与解析零空间和正交强轴对照，核对矩阵、向量、横向及高度误差，并验证强场景原解。
- `ProjectedPosterior`　对照逐行稠密解，分别去掉交叉项、残差重基或重复施加降权，检查故障可被发现。
- `VisualSurvivesProjection`　使用有无视觉、全投影纯预测、计算异常有无回退和过期传播，核对预测协方差、提交与拒绝，检查整个位姿投影或重复先验会触发失败。
- `MetricLongitudinalTrack`　已知墙距、正负位移与纯转合成序列，对比无轨迹和深度高噪声对照的修正、方差及符号。
- `RejectReusedTracks`　逐类混入坏轨和独立好轨，复制同平面、重复帧与已消费轨迹，对比有效支持和全后验。
- `CorrelatedTrackWindow`　改变中间帧数量、截断跨帧相关或提交失败重试，核对稠密解、轨迹消费次数、容量和历史。用超过 2 s 的单弱轴序列对照有无独立临时参考续接及过期回退。
- `CorridorModeIsolation`　核对各模式输出与诊断有无，重点核对 C、H 无辅助回波时常规来源完整、缺失时判向未知，逐项注入错误配置，旧路径做运行对照。
- `CorridorAtomicPublication`　从引导预测至首个成功更新订阅主消息、TF 与已知标记点，核对临时种子、协方差重排及提交历史。单轴缺秩超过 2 s 时禁止后验满秩提升准入，端面恢复后核查确认和直接法准入，永久地图不含受限标记。
- `test_frozen_prefix`　核对隐藏真值、四流后缀替换和单流错绑，旧证据摘要不得改变。
- `test_stage_attribution`　用已知墙地法向核对同向、反号、正交和无支撑的夹角统计。删一组、改两个参数、只增诊断计数及构造全局变好回程变差，分别核对缺证和不推荐。
- `test_live_score_recheck`　复算未舍入阈值等号、积压与缺证，删除一条订阅记录须拒绝。用第二种对齐算法交叉核验。
