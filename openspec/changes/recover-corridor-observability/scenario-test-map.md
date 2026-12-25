# Scenario→Test 覆盖账本

🔴 表示待实现或尚无通过证据。文件均为工作区已有测试载体，新增用例名为实施约定。只有用例被调用、行为断言通过且对应负例确实会使断言失败，才能登记为 🟢。实包验收另见任务 5.2–5.3，夹具成功不能替代定位性能。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 恢复模式的隔离与可观测行为 | 默认关闭和仅诊断等价 | `src/yh_livo/tests/replay_runtime_test.cpp` | `RecoveryOffShadowParity` | 2.1 / 4.4 / 5.2 | 🟢 |
| 恢复模式的隔离与可观测行为 | 配置错误与模式隔离 | `src/yh_livo/tests/replay_runtime_test.cpp` | `RecoveryInvalidSetup` | 2.1 | 🟢 |
| 按平移弱方向的边缘信息增益分配观测 | 平行面与独立端面竞争 | `src/yh_livo/tests/estimation_result_test.cpp` | `MarginalGainEndWall` | 2.3 | 🟢 |
| 按平移弱方向的边缘信息增益分配观测 | 多弱方向与坐标变换 | `src/yh_livo/tests/estimation_result_test.cpp` | `WeakSubspaceInvariance` | 2.3 | 🟢 |
| 有限激光平面上的视觉切向位移 | 无直接回波的平面纹理 | `src/yh_livo/tests/plane_patch_warp_test.cpp` | `FinitePlaneTangent` | 3.1 / 3.2 / 4.2 | 🟢 |
| 有限激光平面上的视觉切向位移 | 错误关联与图像失效 | `src/yh_livo/tests/estimation_result_test.cpp` | `RejectAmbiguousPlaneTracks` | 3.2 / 4.2 | 🟢 |
| 有限激光平面上的视觉切向位移 | 同源深度与跨帧重复使用 | `src/yh_livo/tests/estimation_result_test.cpp` | `UniqueEvidenceAcrossFrames` | 2.2 / 2.3 / 3.2 / 4.2 | 🟢 |
| 运动增量与信息贡献驱动的因果联合估计 | 有限窗口保留互补信息 | `src/yh_livo/tests/estimation_result_test.cpp` | `RetainComplementaryClones` | 4.1 / 4.3 | 🟢 |
| 运动增量与信息贡献驱动的因果联合估计 | 一次提交与失败回退 | `src/yh_livo/tests/estimation_result_test.cpp` | `RecoveryAtomicUpdate` | 4.1 / 4.2 / 4.3 / 4.4 | 🟢 |
| 运动增量与信息贡献驱动的因果联合估计 | 时钟间断和一致发布 | `src/yh_livo/tests/replay_runtime_test.cpp` | `RecoveryBreakAndPublish` | 4.4 / 5.2 | 🟢 |
| 全程实时试验的输入隔离 | 冻结输入与禁止泄漏 | `scripts/test_evaluate_hawkins.py` | `test_recovery_manifest_isolation` | 1.1 / 1.2 / 5.1 / 5.2 | 🟢 |
| 全程实时试验的输入隔离 | 相同前缀与不同后缀 | `src/yh_livo/tests/replay_runtime_test.cpp` | `RecoveryCausalPrefix` | 4.4 / 5.2 | 🟢 |
| 首发轨迹的完整性与实时判定 | 全程覆盖及时间身份 | `scripts/test_evaluate_hawkins.py` | `test_first_publication_identity` | 1.2 / 1.3 / 5.2 / 5.3 | 🟢 |
| 首发轨迹的完整性与实时判定 | 小数边界与实时积压 | `scripts/test_evaluate_hawkins.py` | `test_unrounded_target_and_latency` | 1.2 / 1.3 / 5.2 / 5.3 | 🟢 |
| 弱方向恢复的消融与独立诊断 | 全程改善但局部恶化 | `scripts/test_evaluate_hawkins.py` | `test_ablation_tradeoff` | 1.3 / 5.2 / 5.3 | 🟢 |
| 弱方向恢复的消融与独立诊断 | 标定测距冲突与缺证 | `scripts/test_hawkins_geometry_audit.py` | `test_heldout_geometry_audit` | 2.2 / 5.1 / 5.2 / 5.3 | 🟢 |

## 行为断言

- `RecoveryOffShadowParity` 检查影子模式不改正式状态、显式关闭无诊断及重新启动的窗口、关联与候选为空。完整的缺省、影子对照见 `hawkins_recovery.py::parity`。显式关闭的 107 帧对照见 `scripts/test_hawkins_explicit_off.py`。
- `RecoveryInvalidSetup` 检查十种非法模式、阈值、预算及不支持的组合在首帧前拒绝，异常定位到 `saif/recovery` 参数组。默认路径另由 LIO、视觉和固定地图回归覆盖。
- `MarginalGainEndWall` 检查复制不增信，端面获选并减少纵向方差与误差，横向和高度仍修正。
- `WeakSubspaceInvariance` 检查维数 2、1、0，近重根和坐标变换下投影、支持集合及后验等价。
- `FinitePlaneTangent` 检查4 m 平面恢复 0.5 m 切向移动方向和尺度，增噪不增信。
- `RejectAmbiguousPlaneTracks` 检查逐类拒绝坏区域，保留好区域，全坏与视觉置零的状态和方差一致。
- `UniqueEvidenceAcrossFrames` 检查重复、重试和同源多轨不增信，身份不明无新增贡献。
- `RetainComplementaryClones` 检查容量不越限，保留高贡献项并淘汰过期项，静止转向及冲突不施加强制速度。
- `RecoveryAtomicUpdate` 检查稠密解与边缘解一致，有效帧只提交一次，错误不污染后继状态。
- `RecoveryBreakAndPublish` 检查中断后清空历史、位姿时间与点云坐标。另由 `trial` 比对里程计与 TF，由 `QualityAdmissionAndContinuity` 验证受限帧不写入及不补写。
- `test_recovery_manifest_isolation` 检查篡改和目录复用均拒绝且旧摘要不变。显式关闭实包测试用 inotify 监测真值文件零打开。
- `RecoveryCausalPrefix` 检查当前配对及其同步边界，另由 `prefix_evidence` 比对三路未来流替换前后 77 个事件的主消息、TF 和准入。
- `test_first_publication_identity` 检查 2,756 个消息的时钟、摘要、重复、非有限和删帧。另由 `test_clocks_and_longitudinal_drift` 与实包 `trial` 检查 1,366 个重叠真值时刻、话题和首发身份，未模拟更换同名 ROS 发布节点。
- `test_unrounded_target_and_latency` 检查0.1 m 含等号，100 ms 不含等号，积压与无时钟证据不通过。
- `test_ablation_tradeoff` 检查局部恶化标记、缺组拒绝归因与重复分母。`test_regression_blocks_default_even_when_target_met` 验证单次局部恶化也能阻止默认推荐。
- `test_heldout_geometry_audit` 及同类的标定、时钟、全组交集与五对覆盖测试一起检查错绑、泄漏、表面切换、单线与覆盖不足，诊断切换不改正式分数。由 `scripts/test_evaluate_hawkins.py` 导入。
