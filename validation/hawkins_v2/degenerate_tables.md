# Hawkins Long Corridor 配对实测明细

批次 [hawkins_degenerate_20261212_220738](../hawkins_degenerate_20261212_220738/plan.json)。[机器评分](../hawkins_degenerate_20261212_220738/scoring/results.json)与[各阶段退出记录](../degenerate_evidence/hawkins_degenerate_20261212_220738/status.log)。以下统计保留失败与拒发。数值在展示时取整，判定使用原值。

## 去程地图

C 为已冻结的旧图。C0 在新批次重求。C1 使用统一惯性处理，C4 增加联合弱方向约束，C5 再启用跨窗联系。固定关联对照 C1f、C2、C3v、C3n 分别为对照、恒偏置、移除视觉、移除法向旋转残差。C1f 与 C1 同时有初值和关联策略的差异。

预登记建图 8 组，可评分 8 组。建图退出码 0，整批评分退出码 1。失败组保留在下表，误差与留出统计只包含可评分地图。

| 建图组 | 求解退出码 | C0 留出退出码 | 状态 | 失败摘要 | 失败日志 |
|---|---|---|---|---|---|
| C0 | 0 | 0 | 可评分 | — | — |
| C1 | 0 | — | 可评分 | — | — |
| C1f | 0 | — | 可评分 | — | — |
| C2 | 0 | — | 可评分 | — | — |
| C3v | 0 | — | 可评分 | — | — |
| C3n | 0 | — | 可评分 | — | — |
| C4 | 0 | — | 可评分 | — | — |
| C5 | 0 | — | 可评分 | — | — |


| 组 | 帧 | ATE RMSE m | 平移 P95 m | 旋转 P95 ° | 5 s m | 5 s ° | 30 s m | 30 s ° | 首尾 m / ° | 综合改善 |
|---|---|---|---|---|---|---|---|---|---|---|
| B | 1275 | 1.514 | 3.454 | 2.940 | 0.309 | 1.263 | 1.775 | 1.776 | 9.683 / 4.418 | 基准 |
| C | 1275 | 1.704 | 3.586 | 3.757 | 0.270 | 1.168 | 1.792 | 2.171 | 16.549 / 6.923 | 否 |
| C0 | 1275 | 1.704 | 3.586 | 3.757 | 0.270 | 1.168 | 1.792 | 2.171 | 16.549 / 6.923 | 否 |
| C1 | 1275 | 1.763 | 3.728 | 3.714 | 0.272 | 1.167 | 1.845 | 2.161 | 16.404 / 6.878 | 否 |
| C1f | 1275 | 1.845 | 4.089 | 3.448 | 0.311 | 1.163 | 1.972 | 2.055 | 15.168 / 6.514 | 否 |
| C2 | 1275 | 1.772 | 3.910 | 3.402 | 0.305 | 1.162 | 1.933 | 2.013 | 14.977 / 6.319 | 否 |
| C3v | 1275 | 1.869 | 4.178 | 3.609 | 0.295 | 1.166 | 1.960 | 2.116 | 16.050 / 7.036 | 否 |
| C3n | 1275 | 1.525 | 3.509 | 2.624 | 0.317 | 1.151 | 1.752 | 1.649 | 9.656 / 4.379 | 否 |
| C4 | 1275 | 1.864 | 4.097 | 3.582 | 0.351 | 1.183 | 2.222 | 2.131 | 15.693 / 6.604 | 否 |
| C5 | 1275 | 1.482 | 3.235 | 3.143 | 0.280 | 1.183 | 1.759 | 1.901 | 12.663 / 5.525 | 否 |

5 s 与 30 s 列均为相对 RMSE。所有地图分别用去程进行一次固定尺度刚体对齐。两项平移统计须同时改善，旋转 P95、30 s 两项 RMSE 和首尾两项误差均不得变差。

| 组 | 留出 | 有支撑 | 覆盖 | 与训练重叠 | RMSE m | P95 m | 平面 | 法向 | 视觉 | 窗口 | 跨窗接受 | 拒绝 | 跨度 s | 求解 s / MiB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C0 | 43494 | 25931 | 59.6% | 0 | 0.0845 | 0.1716 | 22780 | — | 2495 | — | — | — | — | 26.5 / 1416 |
| C1 | 43494 | 24901 | 57.3% | 0 | 0.0842 | 0.1639 | 22274 | 22274 | 2491 | 0 | 0 | 0 | 0.00 | 26.9 / 1480 |
| C1f | 43494 | 25447 | 58.5% | 0 | 0.0865 | 0.1664 | 23543 | 23543 | 2049 | 0 | 0 | 0 | 0.00 | 22.0 / 1378 |
| C2 | 43494 | 26684 | 61.4% | 0 | 0.0842 | 0.1614 | 23543 | 23543 | 2049 | 0 | 0 | 0 | 0.00 | 22.0 / 1377 |
| C3v | 43494 | 24661 | 56.7% | 0 | 0.0937 | 0.1864 | 23543 | 23543 | 0 | 0 | 0 | 0 | 0.00 | 22.1 / 1380 |
| C3n | 43494 | 24961 | 57.4% | 0 | 0.0892 | 0.1729 | 23543 | 0 | 2049 | 0 | 0 | 0 | 0.00 | 28.1 / 1380 |
| C4 | 43494 | 20074 | 46.2% | 0 | 0.1194 | 0.2481 | 22607 | 22607 | 2333 | 81 | 0 | 0 | 0.00 | 32.4 / 1480 |
| C5 | 43494 | 19603 | 45.1% | 0 | 0.1015 | 0.2025 | 22758 | 22758 | 2224 | 81 | 158 | 23503 | 28.39 | 30.6 / 1488 |

各列使用末轮计数。资源为外层进程的实耗秒与最大驻留集，C0 的额外留出校验单独计时。— 表示旧格式无此项。留出只和其他扫描的训练表面核验，覆盖存在差异，残差由各组有支撑的回波计算。

## 分段航向与位移


| 组 | 区间 s | 弦长差 m | 沿弦 m | 正交 m | 相对航向差 ° | 陀螺积分航向差 ° | 均值 bg z rad/s | 均值 ba xyz m/s² |
|---|---|---|---|---|---|---|---|---|
| B | 5-65 | 0.013 | -0.052 | 4.564 | 2.720 | 1.117 | -0.0001566 | -0.02207 / 0.00518 / 0.00272 |
| B | 65-95 | 0.218 | 0.215 | 0.366 | 1.281 | 1.402 | -0.0003080 | -0.01892 / -0.00796 / 0.00537 |
| B | 95-125 | 2.884 | 2.875 | 1.207 | 1.353 | 0.819 | -0.0004713 | 0.02464 / -0.02795 / 0.00334 |
| C | 5-65 | 0.402 | 0.245 | 7.146 | 4.529 | 3.215 | -0.0007612 | 0.06434 / -0.02045 / 0.01761 |
| C | 65-95 | 0.207 | 0.204 | 0.419 | 1.468 | 2.053 | -0.0006861 | 0.05624 / -0.02151 / 0.01847 |
| C | 95-125 | 1.660 | 1.646 | 1.501 | 1.758 | 1.279 | -0.0007374 | 0.05237 / -0.02426 / 0.01868 |
| C0 | 5-65 | 0.402 | 0.245 | 7.146 | 4.529 | 3.215 | -0.0007612 | 0.06434 / -0.02045 / 0.01761 |
| C0 | 65-95 | 0.207 | 0.204 | 0.419 | 1.468 | 2.053 | -0.0006861 | 0.05624 / -0.02151 / 0.01847 |
| C0 | 95-125 | 1.660 | 1.646 | 1.501 | 1.758 | 1.279 | -0.0007374 | 0.05237 / -0.02426 / 0.01868 |
| C1 | 5-65 | 0.527 | 0.371 | 7.098 | 4.497 | 2.933 | -0.0006826 | 0.06684 / -0.01345 / -0.00196 |
| C1 | 65-95 | 0.201 | 0.197 | 0.443 | 1.425 | 2.024 | -0.0006691 | 0.05687 / -0.01552 / -0.00094 |
| C1 | 95-125 | 1.957 | 1.943 | 1.528 | 1.806 | 1.279 | -0.0007376 | 0.05485 / -0.01869 / -0.00075 |
| C1f | 5-65 | 0.441 | 0.307 | 6.573 | 4.065 | 2.660 | -0.0006034 | 0.08336 / -0.02076 / -0.00286 |
| C1f | 65-95 | 0.232 | 0.228 | 0.402 | 1.464 | 1.976 | -0.0006408 | 0.06751 / -0.02453 / -0.00134 |
| C1f | 95-125 | 2.835 | 2.820 | 1.586 | 1.799 | 1.289 | -0.0007434 | 0.06703 / -0.02927 / -0.00139 |
| C2 | 5-65 | 0.423 | 0.289 | 6.575 | 4.003 | 1.996 | -0.0004102 | 0.06896 / -0.03100 / -0.00161 |
| C2 | 65-95 | 0.225 | 0.222 | 0.392 | 1.395 | 1.586 | -0.0004102 | 0.06896 / -0.03100 / -0.00161 |
| C2 | 95-125 | 2.752 | 2.737 | 1.549 | 1.748 | 0.720 | -0.0004102 | 0.06896 / -0.03100 / -0.00161 |
| C3v | 5-65 | 0.379 | 0.231 | 6.909 | 4.229 | 2.800 | -0.0006444 | 0.08780 / -0.02274 / -0.00346 |
| C3v | 65-95 | 0.226 | 0.222 | 0.407 | 1.581 | 2.078 | -0.0007004 | 0.07047 / -0.02665 / -0.00157 |
| C3v | 95-125 | 2.642 | 2.627 | 1.606 | 1.945 | 1.435 | -0.0008285 | 0.06860 / -0.03176 / -0.00158 |
| C3n | 5-65 | 0.198 | 0.145 | 4.148 | 2.537 | 1.680 | -0.0003158 | -0.02602 / -0.03408 / 0.00412 |
| C3n | 65-95 | 0.210 | 0.209 | 0.265 | 1.320 | 1.612 | -0.0004284 | -0.00556 / -0.03413 / 0.00295 |
| C3n | 95-125 | 2.995 | 2.986 | 1.289 | 1.311 | 0.902 | -0.0005177 | 0.00113 / -0.03590 / 0.00296 |
| C4 | 5-65 | 0.495 | 0.346 | 6.958 | 4.171 | 1.130 | -0.0001605 | -0.02050 / 0.00476 / 0.00266 |
| C4 | 65-95 | 0.224 | 0.217 | 0.570 | 1.464 | 1.390 | -0.0003041 | -0.01897 / -0.00911 / 0.00544 |
| C4 | 95-125 | 2.768 | 2.749 | 1.817 | 1.808 | 0.770 | -0.0004431 | 0.02107 / -0.02829 / 0.00379 |
| C5 | 5-65 | 0.288 | 0.185 | 5.757 | 3.442 | 1.126 | -0.0001591 | -0.02087 / 0.00501 / 0.00267 |
| C5 | 65-95 | 0.201 | 0.197 | 0.428 | 1.365 | 1.403 | -0.0003107 | -0.01844 / -0.00855 / 0.00536 |
| C5 | 95-125 | 1.952 | 1.939 | 1.505 | 1.617 | 0.798 | -0.0004592 | 0.02301 / -0.02839 / 0.00352 |

沿弦为有符号误差，正交列为模长。对原始角速度统一中点积分，只更换记录或求解的偏置。积分误差用于诊断。

## 固定地图对照

预登记 36 次冷启动，实际执行 36 次。各组分母均为 4，未运行的起点不计通过。

| 图 | 组 | 开关变化 | 全局通过 | 发布帧 | 错误帧 | 输入溢出 | 239 s 尾窗 | 尾窗覆盖 |
|---|---|---|---|---|---|---|---|---|
| C | L0 | 原搜索 | 0/4 | 1034 | 1034 | 0 | 未达标 | 0.0% |
| C | L1 | 仅整圈 | 0/4 | 1067 | 1067 | 0 | 未达标 | 0.0% |
| C | L2 | 原多假设 | 0/4 | 330 | 330 | 1 | 冷启动失败 | 0.0% |
| C | L3 | 原多假设与整圈 | 0/4 | 331 | 331 | 2 | 冷启动失败 | 0.0% |
| C | L4 | 增加异步 | 0/4 | 329 | 329 | 0 | 冷启动失败 | 0.0% |
| C | L5 | 增加方向与远场 | 0/4 | 0 | 0 | 0 | 冷启动失败 | 0.0% |
| C | L6 | 增加跨视角 | 0/4 | 0 | 0 | 0 | 冷启动失败 | 0.0% |
| C5 | L0 | 原搜索 | 0/4 | 993 | 987 | 0 | 未达标 | 0.0% |
| C5 | L6 | 增加跨视角 | 0/4 | 279 | 279 | 0 | 冷启动失败 | 0.0% |

每次 40 s，静止起点 189.80595 s。首发和首个错误列依次为相对首条处理进度的秒、平移误差 m、旋转误差 °。未发布时长按固定输入时间窗统计。局部锚点只作诊断。

| 图 | 组 | 起点 | 全局 | 局部 | 首发 s / m / ° | 首正确 s | 首稳起点 s | 首错 s / m / ° | 错误帧 | 最长正确 s | 未发布 s | 末 5 s | 最大积压 s | 主要前缀事件 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | L0 | static_0 | FAIL | FAIL | 3.51 / 0.72 / 1.01 | — | — | 3.51 / 0.72 / 1.01 | 364 | 0.000 | 3.616 | 0.0% | 0.045 | recovery committed ×1 |
| C | L0 | motion_155 | FAIL | FAIL | 22.99 / 0.56 / 1.70 | — | — | 22.99 / 0.56 / 1.70 | 170 | 0.000 | 23.108 | 0.0% | 0.100 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1 |
| C | L0 | motion_205 | FAIL | FAIL | 3.15 / 0.89 / 3.05 | — | — | 3.15 / 0.89 / 3.05 | 368 | 0.000 | 3.263 | 0.0% | 0.079 | recovery committed ×1 |
| C | L0 | motion_239 | FAIL | PASS | 23.01 / 2.56 / 3.13 | — | — | 23.01 / 2.56 / 3.13 | 132 | 0.000 | 26.912 | 0.0% | 0.086 | ambiguous global candidates ×2，no acceptable global candidate ×2 |
| C | L1 | static_0 | FAIL | FAIL | 3.41 / 0.71 / 0.95 | — | — | 3.41 / 0.71 / 0.95 | 360 | 0.000 | 4.123 | 0.0% | 0.100 | recovery committed ×1 |
| C | L1 | motion_155 | FAIL | FAIL | 23.10 / 0.56 / 0.89 | — | — | 23.10 / 0.56 / 0.89 | 169 | 0.000 | 23.209 | 0.0% | 0.088 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1 |
| C | L1 | motion_205 | FAIL | FAIL | 3.15 / 0.89 / 3.05 | — | — | 3.15 / 0.89 / 3.05 | 368 | 0.000 | 3.263 | 0.0% | 0.075 | recovery committed ×1 |
| C | L1 | motion_239 | FAIL | PASS | 22.91 / 2.55 / 3.43 | — | — | 22.91 / 2.55 / 3.43 | 170 | 0.000 | 23.018 | 0.0% | 0.091 | ambiguous global candidates ×2，no acceptable global candidate ×2 |
| C | L2 | static_0 | FAIL | FAIL | 6.96 / 0.74 / 1.01 | — | — | 6.96 / 0.74 / 1.01 | 330 | 0.000 | 7.061 | 0.0% | 0.037 | recovery committed ×1 |
| C | L2 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 1.743 | verification timeout ×1，recovery committed ×1 |
| C | L2 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 3.046 | sensor queue overrun; discarded integration continuity ×1，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1 |
| C | L2 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.135 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2617, best_correspondences=47, correspondence_candidates=75, solved=35, gravity_pass=0, best_solver_inliers=4, best_inliers=3591, best_overlap=0.562412, refinement=independent geometric validation failed ×1 |
| C | L3 | static_0 | FAIL | FAIL | 6.86 / 0.75 / 0.93 | — | — | 6.86 / 0.75 / 0.93 | 331 | 0.000 | 6.960 | 0.0% | 0.094 | recovery committed ×1 |
| C | L3 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.337 | verification timeout ×1，recovery committed ×1 |
| C | L3 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 3.078 | sensor queue overrun; discarded integration continuity ×1，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1 |
| C | L3 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 3.044 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，sensor queue overrun; discarded integration continuity ×1 |
| C | L4 | static_0 | FAIL | FAIL | 7.06 / 0.74 / 1.17 | — | — | 7.06 / 0.74 / 1.17 | 329 | 0.000 | 7.162 | 0.0% | 0.080 | recovery committed ×1 |
| C | L4 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.092 | verification timeout ×1，recovery committed ×1 |
| C | L4 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.151 | verification timeout ×1，manager shutdown ×1 |
| C | L4 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.131 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，verification propagation exceeds motion limit ×1 |
| C | L5 | static_0 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.060 | verification timeout ×1 |
| C | L5 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.125 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.128 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.117 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1 |
| C | L6 | static_0 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.103 | verification timeout ×1 |
| C | L6 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.123 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.083 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.115 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1 |
| C5 | L0 | static_0 | FAIL | FAIL | 3.51 / 0.58 / 0.85 | — | — | 3.51 / 0.58 / 0.85 | 364 | 0.000 | 3.616 | 0.0% | 0.066 | recovery committed ×1 |
| C5 | L0 | motion_155 | FAIL | FAIL | 27.53 / 0.63 / 1.87 | — | — | 27.53 / 0.63 / 1.87 | 124 | 0.000 | 27.646 | 0.0% | 0.089 | ambiguous global candidates ×3，no acceptable global candidate ×2 |
| C5 | L0 | motion_205 | FAIL | PASS | 3.25 / 0.71 / 0.48 | 33.508 | — | 3.25 / 0.71 / 0.48 | 361 | 0.489 | 3.364 | 0.0% | 0.039 | recovery committed ×1 |
| C5 | L0 | motion_239 | FAIL | PASS | 22.91 / 2.03 / 2.61 | — | — | 22.91 / 2.03 / 2.61 | 138 | 0.000 | 26.199 | 0.0% | 0.092 | ambiguous global candidates ×4，independent scan translation correction exceeds threshold ×1 |
| C5 | L6 | static_0 | FAIL | PASS | 12.10 / 0.57 / 0.76 | — | — | 12.10 / 0.57 / 0.76 | 279 | 0.000 | 12.204 | 0.0% | 0.131 | recovery committed ×1 |
| C5 | L6 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.130 | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: independent geometric validation failed ×1 |
| C5 | L6 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.121 | verification timeout ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 |
| C5 | L6 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.084 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1 |

## 候选与队列

启动统计覆盖全段。其余候选列只统计到首次实际提交。分类先检查生成及保留环节，错选和错提交两列仅覆盖有合格候选的情况。全局错误发布数以上表为准。搜索未完成及证据缺失保留单独类别。未生成、筛除和未能确认均按全局阈值判别。无远场列在同一批候选和图像上复核，单位为比较次数，不能计入冷启动通过数。

| 图 | 组 | 起点 | 启动 | 前缀 | 未生成 | 被筛除 | 未确认 | 截断或缺证 | 错选 | 错提交 | 正确提交 | 比较 | 选中 | 无远场选中 | 20–40 m | ≥40 m | 视觉 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | L0 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L0 | motion_155 | 6 | 6 | 2 | 0 | 0 | 3 | 0 | 0 | 1 | 0 | 0 | — | — | — | — |
| C | L0 | motion_205 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L0 | motion_239 | 6 | 6 | 4 | 0 | 0 | 2 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L1 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L1 | motion_155 | 6 | 6 | 2 | 0 | 0 | 3 | 0 | 0 | 1 | 0 | 0 | — | — | — | — |
| C | L1 | motion_205 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L1 | motion_239 | 6 | 6 | 4 | 0 | 0 | 2 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L2 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L2 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 229 | 0 | — | — | — | — |
| C | L2 | motion_205 | 3 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 148 | 0 | — | — | — | — |
| C | L2 | motion_239 | 5 | 4 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L3 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L3 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 247 | 0 | — | — | — | — |
| C | L3 | motion_205 | 4 | 4 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 63 | 0 | — | — | — | — |
| C | L3 | motion_239 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 201 | 0 | — | — | — | — |
| C | L4 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L4 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 245 | 0 | — | — | — | — |
| C | L4 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 177 | 0 | — | — | — | — |
| C | L4 | motion_239 | 5 | 4 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 13 | 1 | — | — | — | — |
| C | L5 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 230 | 0 | 0 | 8846 / 3491 / 4459 | 1330 / 1388 / 730 | — |
| C | L5 | motion_155 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 245 | 0 | 0 | 3228 / 5489 / 3529 | 552 / 2033 / 863 | — |
| C | L5 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 213 | 0 | 0 | 10893 / 13074 / 21848 | 1150 / 7413 / 7622 | — |
| C | L5 | motion_239 | 4 | 4 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 56 | 1 | 0 | 2264 / 2166 / 3076 | 231 / 943 / 932 | — |
| C | L6 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 221 | 0 | 0 | 8522 / 3346 / 4294 | 1269 / 1343 / 704 | 0 / 0 / 442 |
| C | L6 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 241 | 0 | 0 | 3171 / 5392 / 3441 | 547 / 2008 / 843 | 0 / 0 / 482 |
| C | L6 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 194 | 0 | 0 | 10093 / 11803 / 19749 | 1054 / 6908 / 6803 | 0 / 0 / 970 |
| C | L6 | motion_239 | 3 | 3 | 2 | 0 | 0 | 1 | 0 | 0 | 0 | 120 | 0 | 0 | 1629 / 2086 / 9623 | 96 / 520 / 3228 | 0 / 0 / 240 |
| C5 | L0 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_155 | 7 | 7 | 3 | 0 | 1 | 3 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_205 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_239 | 6 | 6 | 2 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C5 | L6 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 24 | 1 | 0 | 404 / 47 / 176 | 55 / 61 / 41 | 0 / 0 / 24 |
| C5 | L6 | motion_155 | 4 | 4 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 41 | 0 | 0 | 516 / 785 / 387 | 13 / 357 / 58 | 0 / 0 / 82 |
| C5 | L6 | motion_205 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 222 | 0 | 0 | 3211 / 5669 / 10516 | 610 / 2907 / 2893 | 0 / 0 / 444 |
| C5 | L6 | motion_239 | 3 | 3 | 2 | 0 | 0 | 1 | 0 | 0 | 0 | 209 | 0 | 0 | 1343 / 3164 / 5106 | 164 / 1310 / 2106 | 0 / 0 / 209 |

距离带及视觉列按支持 / 反证 / 未知显示，几何按各次比较的独立单元累加，视觉按逐假设的判别次数累加。多个时刻的相同单元可以出现在不同次比较中。

| 图 | 组 | 起点 | 峰值 雷达 / IMU / 图像 | 溢出 | 替换 | 跳过 | 积压 P95 s | 最大 s | 末积压 s | 末进度减末雷达头 s | 尾窗最长空白 s | 降级次数 | 末帧正确 | 进程 s / MiB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | L0 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.026 | 0.045 | 0.013 | -0.000 | 5.000 | 0 | 否 | 45.3 / 363 |
| C | L0 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.026 | 0.100 | 0.011 | -0.038 | 5.000 | 0 | 否 | 45.4 / 391 |
| C | L0 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.025 | 0.079 | 0.015 | -0.037 | 5.000 | 0 | 否 | 45.3 / 365 |
| C | L0 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.023 | 0.086 | 0.015 | -0.046 | 5.000 | 1 | 否 | 45.2 / 391 |
| C | L1 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.053 | 0.100 | 0.029 | -0.000 | 5.000 | 0 | 否 | 45.3 / 364 |
| C | L1 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.063 | 0.088 | 0.001 | -0.038 | 5.000 | 0 | 否 | 45.1 / 393 |
| C | L1 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.042 | 0.075 | 0.016 | -0.037 | 5.000 | 0 | 否 | 45.3 / 364 |
| C | L1 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.043 | 0.091 | 0.027 | -0.046 | 5.000 | 0 | 否 | 45.2 / 383 |
| C | L2 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.024 | 0.037 | 0.023 | -0.000 | 5.000 | 0 | 否 | 45.4 / 529 |
| C | L2 | motion_155 | 18 / 349 / 18 | 0 | 0 | 0 | 1.722 | 1.743 | 0.022 | -0.021 | 5.000 | 0 | 否 | 45.5 / 721 |
| C | L2 | motion_205 | 30 / 611 / 30 | 1 | 0 | 0 | 2.216 | 3.046 | 0.136 | -0.114 | 5.000 | 0 | 否 | 45.6 / 794 |
| C | L2 | motion_239 | 2 / 28 / 2 | 0 | 0 | 0 | 0.067 | 0.135 | -0.004 | -0.000 | 5.000 | 0 | 否 | 45.4 / 725 |
| C | L3 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.053 | 0.094 | 0.034 | -0.000 | 5.000 | 0 | 否 | 45.3 / 528 |
| C | L3 | motion_155 | 4 / 68 / 3 | 0 | 0 | 0 | 0.248 | 0.337 | 0.014 | -0.021 | 5.000 | 0 | 否 | 45.2 / 700 |
| C | L3 | motion_205 | 30 / 617 / 31 | 1 | 0 | 0 | 2.230 | 3.078 | 0.031 | -0.014 | 5.000 | 0 | 否 | 45.2 / 889 |
| C | L3 | motion_239 | 30 / 610 / 31 | 1 | 0 | 0 | 2.472 | 3.044 | 0.015 | -0.000 | 5.000 | 0 | 否 | 45.4 / 721 |
| C | L4 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.054 | 0.080 | 0.032 | -0.000 | 5.000 | 0 | 否 | 44.9 / 528 |
| C | L4 | motion_155 | 2 / 27 / 2 | 0 | 1 | 0 | 0.036 | 0.092 | 0.008 | -0.021 | 5.000 | 0 | 否 | 45.2 / 659 |
| C | L4 | motion_205 | 2 / 30 / 2 | 0 | 40 | 0 | 0.040 | 0.151 | 0.028 | -0.014 | 5.000 | 0 | 否 | 45.3 / 803 |
| C | L4 | motion_239 | 2 / 28 / 2 | 0 | 2 | 1 | 0.032 | 0.131 | 0.021 | -0.000 | 5.000 | 0 | 否 | 45.4 / 719 |
| C | L5 | static_0 | 2 / 28 / 2 | 0 | 0 | 0 | 0.040 | 0.060 | 0.001 | -0.000 | 5.000 | 0 | 否 | 46.0 / 651 |
| C | L5 | motion_155 | 2 / 27 / 2 | 0 | 0 | 0 | 0.047 | 0.125 | 0.037 | -0.021 | 5.000 | 0 | 否 | 46.4 / 685 |
| C | L5 | motion_205 | 2 / 29 / 2 | 0 | 0 | 0 | 0.040 | 0.128 | 0.028 | -0.014 | 5.000 | 0 | 否 | 46.3 / 684 |
| C | L5 | motion_239 | 2 / 28 / 2 | 0 | 0 | 0 | 0.041 | 0.117 | -0.001 | -0.000 | 5.000 | 0 | 否 | 46.4 / 792 |
| C | L6 | static_0 | 2 / 28 / 2 | 0 | 6 | 0 | 0.035 | 0.103 | 0.002 | -0.000 | 5.000 | 0 | 否 | 46.3 / 751 |
| C | L6 | motion_155 | 2 / 27 / 2 | 0 | 4 | 0 | 0.036 | 0.123 | 0.024 | -0.021 | 5.000 | 0 | 否 | 46.3 / 803 |
| C | L6 | motion_205 | 2 / 29 / 2 | 0 | 17 | 0 | 0.038 | 0.083 | 0.028 | -0.014 | 5.000 | 0 | 否 | 46.2 / 875 |
| C | L6 | motion_239 | 2 / 28 / 2 | 0 | 14 | 0 | 0.052 | 0.115 | 0.035 | -0.000 | 5.000 | 0 | 否 | 46.3 / 826 |
| C5 | L0 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.016 | 0.066 | 0.016 | -0.000 | 5.000 | 0 | 否 | 45.0 / 376 |
| C5 | L0 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.022 | 0.089 | -0.001 | -0.038 | 5.000 | 0 | 否 | 44.8 / 437 |
| C5 | L0 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.021 | 0.039 | 0.011 | -0.037 | 5.000 | 0 | 否 | 45.0 / 376 |
| C5 | L0 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.023 | 0.092 | 0.011 | -0.046 | 5.000 | 1 | 否 | 45.5 / 405 |
| C5 | L6 | static_0 | 2 / 33 / 2 | 0 | 2 | 1 | 0.051 | 0.131 | 0.042 | -0.000 | 5.000 | 0 | 否 | 46.3 / 749 |
| C5 | L6 | motion_155 | 2 / 27 / 2 | 0 | 3 | 0 | 0.051 | 0.130 | 0.004 | -0.021 | 5.000 | 0 | 否 | 46.1 / 877 |
| C5 | L6 | motion_205 | 2 / 29 / 2 | 0 | 10 | 0 | 0.056 | 0.121 | -0.007 | -0.014 | 5.000 | 0 | 否 | 46.6 / 839 |
| C5 | L6 | motion_239 | 2 / 28 / 2 | 0 | 11 | 0 | 0.053 | 0.084 | 0.028 | -0.000 | 5.000 | 0 | 否 | 46.4 / 831 |

积压按外部仿真时钟减处理时间戳计算。替换和跳过只统计复核任务，输入溢出另列。最后 5 秒以每次起点加 40 秒为终点，要求同时间与同一传感器周期的合格位姿。未进入跟踪的片段不能判定整圈恢复效果。
## 时序和拒绝原因

时序相关原因从每次运行的状态字段统计，同一原因可持续多帧。截断或取消的搜索保留最后一条理由。前缀列记录首次提交前的搜索结论和最后事件。

| 图 | 组 | 起点 | 时序相关状态 | 前缀搜索 | 前缀末事件 |
|---|---|---|---|---|---|
| C | L0 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L0 | motion_155 | — | ambiguous global candidates ×3，verified ×2，no acceptable global candidate ×1 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1，no acceptable global candidate ×1，recovery committed ×1 |
| C | L0 | motion_205 | — | verified ×1 | recovery committed ×1 |
| C | L0 | motion_239 | — | ambiguous global candidates ×2，no acceptable global candidate ×2，verified ×2 | ambiguous global candidates ×2，no acceptable global candidate ×2，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C | L1 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L1 | motion_155 | — | ambiguous global candidates ×3，verified ×2，no acceptable global candidate ×1 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1，no acceptable global candidate ×1，recovery committed ×1 |
| C | L1 | motion_205 | — | verified ×1 | recovery committed ×1 |
| C | L1 | motion_239 | — | ambiguous global candidates ×2，no acceptable global candidate ×2，verified ×2 | ambiguous global candidates ×2，no acceptable global candidate ×2，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C | L2 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L2 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L2 | motion_205 | local scan registration: invalid IMU or scan timing ×5，sensor queue overrun; discarded integration continuity ×1 | ambiguous global candidates ×2，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1 | sensor queue overrun; discarded integration continuity ×1，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1，manager shutdown ×1 |
| C | L2 | motion_239 | local scan registration: invalid IMU or scan timing ×5 | verified ×2，no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2617, best_correspondences=47, correspondence_candidates=75, solved=35, gravity_pass=0, best_solver_inliers=4, best_inliers=3591, best_overlap=0.562412, refinement=independent geometric validation failed ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2617, best_correspondences=47, correspondence_candidates=75, solved=35, gravity_pass=0, best_solver_inliers=4, best_inliers=3591, best_overlap=0.562412, refinement=independent geometric validation failed ×1，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C | L3 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L3 | motion_155 | verification timeout ×16 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L3 | motion_205 | local scan registration: invalid IMU or scan timing ×6 | ambiguous global candidates ×2，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1，no acceptable global candidate: tiles=67, query=2757, best_correspondences=51, correspondence_candidates=118, solved=25, gravity_pass=0, best_solver_inliers=4, best_inliers=2866, best_overlap=0.420975, refinement=GICP did not converge ×1 | sensor queue overrun; discarded integration continuity ×1，no acceptable global candidate: tiles=67, query=2792, best_correspondences=57, correspondence_candidates=119, solved=27, gravity_pass=0, best_solver_inliers=5, best_inliers=3183, best_overlap=0.467195, refinement=independent geometric validation failed ×1，no acceptable global candidate: tiles=67, query=2757, best_correspondences=51, correspondence_candidates=118, solved=25, gravity_pass=0, best_solver_inliers=4, best_inliers=2866, best_overlap=0.420975, refinement=GICP did not converge ×1，manager shutdown ×1 |
| C | L3 | motion_239 | local scan registration: invalid IMU or scan timing ×13，sensor queue overrun; discarded integration continuity ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，ambiguous global candidates ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，sensor queue overrun; discarded integration continuity ×1 |
| C | L4 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L4 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L4 | motion_205 | verification timeout ×16 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L4 | motion_239 | local scan registration: invalid IMU or scan timing ×5 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，ambiguous global candidates ×1，no acceptable global candidate: tiles=67, query=2127, best_correspondences=45, correspondence_candidates=99, solved=46, gravity_pass=0, best_solver_inliers=6, best_inliers=4360, best_overlap=0.830634, refinement=independent geometric validation failed ×1，verified ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，verification propagation exceeds motion limit ×1，no acceptable global candidate: tiles=67, query=2127, best_correspondences=45, correspondence_candidates=99, solved=46, gravity_pass=0, best_solver_inliers=6, best_inliers=4360, best_overlap=0.830634, refinement=independent geometric validation failed ×1，recovery committed ×1 |
| C | L5 | static_0 | verification timeout ×45 | ambiguous global candidates ×1 | verification timeout ×1 |
| C | L5 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_239 | — | 未返回搜索 ×2，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，independent scan verification failed: independent geometric validation failed ×1，local scan registration: independent geometric validation failed / adjacent scan: independent geometric validation failed ×1 |
| C | L6 | static_0 | verification timeout ×44 | ambiguous global candidates ×1 | verification timeout ×1 |
| C | L6 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_239 | — | 未返回搜索 ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，manager shutdown ×1 |
| C5 | L0 | static_0 | — | verified ×1 | recovery committed ×1 |
| C5 | L0 | motion_155 | — | ambiguous global candidates ×3，no acceptable global candidate ×2，verified ×2 | ambiguous global candidates ×3，no acceptable global candidate ×2，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C5 | L0 | motion_205 | — | verified ×1 | recovery committed ×1 |
| C5 | L0 | motion_239 | — | ambiguous global candidates ×4，verified ×2 | ambiguous global candidates ×4，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C5 | L6 | static_0 | — | verified ×1 | recovery committed ×1 |
| C5 | L6 | motion_155 | — | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1，no acceptable global candidate: tiles=67, query=2587, best_correspondences=25, correspondence_candidates=94, solved=32, gravity_pass=0, best_solver_inliers=7, best_inliers=1519, best_overlap=0.221042, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2702, best_correspondences=37, correspondence_candidates=154, solved=59, gravity_pass=0, best_solver_inliers=8, best_inliers=3635, best_overlap=0.544243, refinement=independent geometric validation failed ×1 | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: independent geometric validation failed ×1，no acceptable global candidate: tiles=67, query=2587, best_correspondences=25, correspondence_candidates=94, solved=32, gravity_pass=0, best_solver_inliers=7, best_inliers=1519, best_overlap=0.221042, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2702, best_correspondences=37, correspondence_candidates=154, solved=59, gravity_pass=0, best_solver_inliers=8, best_inliers=3635, best_overlap=0.544243, refinement=independent geometric validation failed ×1 |
| C5 | L6 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 | verification timeout ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 |
| C5 | L6 | motion_239 | — | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，未返回搜索 ×1，verified ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，manager shutdown ×1 |


## 文件与复算

真值文件 SHA-256 为 \`e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64\`。该文件只在评分和复算读取。每条位姿误差保存在评分文件的 \`localization → 地图 → 组 → trials → 起点 → pose_errors\`，候选前缀在同级 \`candidates\`。

[封存目录清单](../hawkins_degenerate_20261212_220738/seal.json) · [求解结果与状态](../hawkins_degenerate_20261212_220738/mapping/collection.json) · [36 个定位槽位](../hawkins_degenerate_20261212_220738/localization/collection.json) · [复算日志](../degenerate_evidence/hawkins_degenerate_20261212_220738/audit.log)
