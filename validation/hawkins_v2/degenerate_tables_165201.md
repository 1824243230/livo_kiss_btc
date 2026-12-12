# Hawkins Long Corridor 配对实测明细

批次 [hawkins_degenerate_20261212_165201](../hawkins_degenerate_20261212_165201/plan.json)。[机器评分](../hawkins_degenerate_20261212_165201/scoring/results.json)与[各阶段退出记录](../degenerate_evidence/hawkins_degenerate_20261212_165201/status.log)。以下统计保留失败与拒发。数值在展示时取整，判定使用原值。

## 去程地图

C 为已冻结的旧图。C0 在新批次重求。C1 使用统一惯性处理，C4 增加联合弱方向约束，C5 再启用跨窗联系。固定关联对照 C1f、C2、C3v、C3n 分别为对照、恒偏置、移除视觉、移除法向旋转残差。C1f 与 C1 同时有初值和关联策略的差异。

| 组 | 帧 | ATE RMSE m | 平移 P95 m | 旋转 P95 ° | 5 s m | 5 s ° | 30 s m | 30 s ° | 首尾 m / ° | 综合改善 |
|---|---|---|---|---|---|---|---|---|---|---|
| B | 1275 | 1.514 | 3.454 | 2.940 | 0.309 | 1.263 | 1.775 | 1.776 | 9.683 / 4.418 | 基准 |
| C | 1275 | 1.704 | 3.586 | 3.757 | 0.270 | 1.168 | 1.792 | 2.171 | 16.549 / 6.923 | 否 |
| C0 | 1275 | 1.704 | 3.586 | 3.757 | 0.270 | 1.168 | 1.792 | 2.171 | 16.549 / 6.923 | 否 |
| C1 | 1275 | 1.763 | 3.728 | 3.714 | 0.272 | 1.167 | 1.845 | 2.161 | 16.404 / 6.878 | 否 |
| C1f | 1275 | 1.845 | 4.089 | 3.448 | 0.311 | 1.163 | 1.972 | 2.055 | 15.168 / 6.514 | 否 |
| C2 | 1275 | 1.772 | 3.910 | 3.402 | 0.305 | 1.162 | 1.933 | 2.013 | 14.977 / 6.319 | 否 |
| C3v | 1275 | 1.869 | 4.178 | 3.609 | 0.295 | 1.166 | 1.960 | 2.116 | 16.050 / 7.036 | 否 |
| C3n | 1275 | 1.541 | 3.547 | 2.693 | 0.319 | 1.151 | 1.766 | 1.665 | 9.697 / 4.419 | 否 |
| C4 | 1275 | 1.864 | 4.097 | 3.582 | 0.351 | 1.183 | 2.222 | 2.131 | 15.693 / 6.604 | 否 |
| C5 | 1275 | 1.482 | 3.235 | 3.143 | 0.280 | 1.183 | 1.759 | 1.901 | 12.663 / 5.525 | 否 |

5 s 与 30 s 列均为相对 RMSE。所有地图分别用去程进行一次固定尺度刚体对齐。两项平移统计须同时改善，旋转 P95、30 s 两项 RMSE 和首尾两项误差均不得变差。

| 组 | 留出 | 有支撑 | 覆盖 | 与训练重叠 | RMSE m | P95 m | 平面 | 法向 | 视觉 | 窗口 | 跨窗接受 | 拒绝 | 跨度 s | 求解 s / MiB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C0 | 43494 | 25931 | 59.6% | 0 | 0.0845 | 0.1716 | 22780 | — | 2495 | — | — | — | — | 27.7 / 1417 |
| C1 | 43494 | 24901 | 57.3% | 0 | 0.0842 | 0.1639 | 22274 | 22274 | 2491 | 0 | 0 | 0 | 0.00 | 28.6 / 1480 |
| C1f | 43494 | 25447 | 58.5% | 0 | 0.0865 | 0.1664 | 23543 | 23543 | 2049 | 0 | 0 | 0 | 0.00 | 22.9 / 1381 |
| C2 | 43494 | 26684 | 61.4% | 0 | 0.0842 | 0.1614 | 23543 | 23543 | 2049 | 0 | 0 | 0 | 0.00 | 23.0 / 1377 |
| C3v | 43494 | 24661 | 56.7% | 0 | 0.0937 | 0.1864 | 23543 | 23543 | 0 | 0 | 0 | 0 | 0.00 | 23.1 / 1380 |
| C3n | 43494 | 24747 | 56.9% | 0 | 0.0925 | 0.1759 | 23543 | 0 | 2049 | 0 | 0 | 0 | 0.00 | 26.9 / 1379 |
| C4 | 43494 | 20074 | 46.2% | 0 | 0.1194 | 0.2481 | 22607 | 22607 | 2333 | 81 | 0 | 0 | 0.00 | 34.2 / 1481 |
| C5 | 43494 | 19603 | 45.1% | 0 | 0.1015 | 0.2025 | 22758 | 22758 | 2224 | 81 | 158 | 23503 | 28.39 | 32.0 / 1488 |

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
| C3n | 5-65 | 0.143 | 0.089 | 4.145 | 2.613 | 1.727 | -0.0003295 | -0.02779 / -0.02612 / 0.00409 |
| C3n | 65-95 | 0.205 | 0.203 | 0.272 | 1.282 | 1.617 | -0.0004318 | -0.00340 / -0.02721 / 0.00271 |
| C3n | 95-125 | 3.027 | 3.018 | 1.295 | 1.323 | 0.904 | -0.0005189 | 0.00715 / -0.02854 / 0.00240 |
| C4 | 5-65 | 0.495 | 0.346 | 6.958 | 4.171 | 1.130 | -0.0001605 | -0.02050 / 0.00476 / 0.00266 |
| C4 | 65-95 | 0.224 | 0.217 | 0.570 | 1.464 | 1.390 | -0.0003041 | -0.01897 / -0.00911 / 0.00544 |
| C4 | 95-125 | 2.768 | 2.749 | 1.817 | 1.808 | 0.770 | -0.0004431 | 0.02107 / -0.02829 / 0.00379 |
| C5 | 5-65 | 0.288 | 0.185 | 5.757 | 3.442 | 1.126 | -0.0001591 | -0.02087 / 0.00501 / 0.00267 |
| C5 | 65-95 | 0.201 | 0.197 | 0.428 | 1.365 | 1.403 | -0.0003107 | -0.01844 / -0.00855 / 0.00536 |
| C5 | 95-125 | 1.952 | 1.939 | 1.505 | 1.617 | 0.798 | -0.0004592 | 0.02301 / -0.02839 / 0.00352 |

沿弦为有符号误差，正交列为模长。对原始角速度统一中点积分，只更换记录或求解的偏置。积分误差用于诊断。

## 固定地图对照


| 图 | 组 | 开关变化 | 全局通过 | 发布帧 | 错误帧 | 输入溢出 | 239 s 尾窗 | 尾窗覆盖 |
|---|---|---|---|---|---|---|---|---|
| C | L0 | 原搜索 | 0/4 | 1040 | 1040 | 0 | 未达标 | 0.0% |
| C | L1 | 仅整圈 | 0/4 | 1033 | 1033 | 0 | 未达标 | 0.0% |
| C | L2 | 原多假设 | 0/4 | 330 | 330 | 2 | 冷启动失败 | 0.0% |
| C | L3 | 原多假设与整圈 | 0/4 | 562 | 562 | 1 | 未达标 | 0.0% |
| C | L4 | 增加异步 | 0/4 | 328 | 328 | 0 | 冷启动失败 | 0.0% |
| C | L5 | 增加方向与远场 | 0/4 | 0 | 0 | 0 | 冷启动失败 | 0.0% |
| C | L6 | 增加跨视角 | 0/4 | 0 | 0 | 0 | 冷启动失败 | 0.0% |
| C5 | L0 | 原搜索 | 0/4 | 997 | 982 | 0 | 未达标 | 0.0% |
| C5 | L6 | 增加跨视角 | 0/4 | 279 | 279 | 0 | 冷启动失败 | 0.0% |

每次 40 s，静止起点 189.80595 s。首发和首个错误列依次为相对首条处理进度的秒、平移误差 m、旋转误差 °。未发布时长按固定输入时间窗统计。局部锚点只作诊断。

| 图 | 组 | 起点 | 全局 | 局部 | 首发 s / m / ° | 首正确 s | 首稳起点 s | 首错 s / m / ° | 错误帧 | 最长正确 s | 未发布 s | 末 5 s | 最大积压 s | 主要前缀事件 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | L0 | static_0 | FAIL | FAIL | 3.51 / 0.72 / 1.01 | — | — | 3.51 / 0.72 / 1.01 | 364 | 0.000 | 3.616 | 0.0% | 0.045 | recovery committed ×1 |
| C | L0 | motion_155 | FAIL | FAIL | 22.99 / 0.56 / 1.70 | — | — | 22.99 / 0.56 / 1.70 | 170 | 0.000 | 23.108 | 0.0% | 0.085 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1 |
| C | L0 | motion_205 | FAIL | FAIL | 3.15 / 0.89 / 3.05 | — | — | 3.15 / 0.89 / 3.05 | 368 | 0.000 | 3.263 | 0.0% | 0.049 | recovery committed ×1 |
| C | L0 | motion_239 | FAIL | PASS | 22.91 / 2.55 / 3.43 | — | — | 22.91 / 2.55 / 3.43 | 138 | 0.000 | 26.199 | 0.0% | 0.065 | ambiguous global candidates ×2，no acceptable global candidate ×2 |
| C | L1 | static_0 | FAIL | FAIL | 3.41 / 0.71 / 0.95 | — | — | 3.41 / 0.71 / 0.95 | 360 | 0.000 | 4.123 | 0.0% | 0.086 | recovery committed ×1 |
| C | L1 | motion_155 | FAIL | FAIL | 22.99 / 0.56 / 1.70 | — | — | 22.99 / 0.56 / 1.70 | 170 | 0.000 | 23.108 | 0.0% | 0.096 | ambiguous global candidates ×3，independent scan verification failed: GICP did not converge ×1 |
| C | L1 | motion_205 | FAIL | FAIL | 3.15 / 0.89 / 3.05 | — | — | 3.15 / 0.89 / 3.05 | 368 | 0.000 | 3.263 | 0.0% | 0.070 | recovery committed ×1 |
| C | L1 | motion_239 | FAIL | PASS | 26.44 / 2.98 / 4.24 | — | — | 26.44 / 2.98 / 4.24 | 135 | 0.000 | 26.548 | 0.0% | 0.095 | ambiguous global candidates ×4，no acceptable global candidate ×1 |
| C | L2 | static_0 | FAIL | FAIL | 6.96 / 0.74 / 1.01 | — | — | 6.96 / 0.74 / 1.01 | 330 | 0.000 | 7.061 | 0.0% | 0.060 | recovery committed ×1 |
| C | L2 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.361 | verification timeout ×1，recovery committed ×1 |
| C | L2 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 3.035 | sensor queue overrun; discarded integration continuity ×1，manager shutdown ×1 |
| C | L2 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 3.059 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，sensor queue overrun; discarded integration continuity ×1 |
| C | L3 | static_0 | FAIL | FAIL | 6.96 / 0.74 / 1.01 | — | — | 6.96 / 0.74 / 1.01 | 330 | 0.000 | 7.061 | 0.0% | 0.068 | recovery committed ×1 |
| C | L3 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.338 | verification timeout ×1，recovery committed ×1 |
| C | L3 | motion_205 | FAIL | FAIL | 24.53 / 26.58 / 1.68 | — | — | 24.53 / 26.58 / 1.68 | 98 | 0.000 | 30.205 | 0.0% | 3.073 | sensor queue overrun; discarded integration continuity ×1，recovery committed ×1 |
| C | L3 | motion_239 | FAIL | FAIL | 24.82 / 242.87 / 132.50 | — | — | 24.82 / 242.87 / 132.50 | 134 | 0.000 | 26.646 | 0.0% | 0.093 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，local scan registration: GICP did not converge / adjacent scan: independent geometric validation failed ×1 |
| C | L4 | static_0 | FAIL | FAIL | 7.16 / 0.75 / 0.97 | — | — | 7.16 / 0.75 / 0.97 | 328 | 0.000 | 7.262 | 0.0% | 0.075 | recovery committed ×1 |
| C | L4 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.073 | verification timeout ×1，recovery committed ×1 |
| C | L4 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.078 | verification timeout ×1，manager shutdown ×1 |
| C | L4 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.056 | verification propagation exceeds motion limit ×2，no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1 |
| C | L5 | static_0 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.095 | verification timeout ×1 |
| C | L5 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.072 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.067 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.075 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1 |
| C | L6 | static_0 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.077 | verification timeout ×1 |
| C | L6 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.072 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.095 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.072 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1 |
| C5 | L0 | static_0 | FAIL | FAIL | 3.51 / 0.58 / 0.85 | — | — | 3.51 / 0.58 / 0.85 | 364 | 0.000 | 3.616 | 0.0% | 0.046 | recovery committed ×1 |
| C5 | L0 | motion_155 | FAIL | FAIL | 23.50 / 0.44 / 1.43 | 23.499 | — | 24.32 / 0.52 / 0.27 | 156 | 0.700 | 23.612 | 0.0% | 0.087 | ambiguous global candidates ×3，no acceptable global candidate ×1 |
| C5 | L0 | motion_205 | FAIL | PASS | 3.25 / 0.71 / 0.48 | 33.508 | — | 3.25 / 0.71 / 0.48 | 361 | 0.489 | 3.364 | 0.0% | 0.044 | recovery committed ×1 |
| C5 | L0 | motion_239 | FAIL | PASS | 26.64 / 2.36 / 2.55 | — | — | 26.64 / 2.36 / 2.55 | 101 | 0.000 | 29.931 | 0.0% | 0.090 | ambiguous global candidates ×4，no acceptable global candidate ×1 |
| C5 | L6 | static_0 | FAIL | PASS | 12.10 / 0.57 / 0.76 | — | — | 12.10 / 0.57 / 0.76 | 279 | 0.000 | 12.204 | 0.0% | 0.070 | recovery committed ×1 |
| C5 | L6 | motion_155 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.096 | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1 |
| C5 | L6 | motion_205 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.100 | verification timeout ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 |
| C5 | L6 | motion_239 | FAIL | FAIL | — | — | — | — | 0 | 0.000 | 40.000 | 0.0% | 0.059 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1 |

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
| C | L1 | motion_239 | 7 | 7 | 3 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L2 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L2 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 246 | 0 | — | — | — | — |
| C | L2 | motion_205 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 196 | 0 | — | — | — | — |
| C | L2 | motion_239 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 198 | 0 | — | — | — | — |
| C | L3 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L3 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 244 | 0 | — | — | — | — |
| C | L3 | motion_205 | 3 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 54 | 0 | — | — | — | — |
| C | L3 | motion_239 | 4 | 3 | 2 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L4 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C | L4 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 245 | 0 | — | — | — | — |
| C | L4 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 179 | 0 | — | — | — | — |
| C | L4 | motion_239 | 5 | 5 | 4 | 0 | 0 | 1 | 0 | 0 | 0 | 12 | 1 | — | — | — | — |
| C | L5 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 229 | 0 | 0 | 8810 / 3481 / 4445 | 1322 / 1386 / 728 | — |
| C | L5 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 244 | 0 | 0 | 3190 / 5456 / 3516 | 551 / 2028 / 861 | — |
| C | L5 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 210 | 0 | 0 | 10632 / 12806 / 21597 | 1147 / 7371 / 7577 | — |
| C | L5 | motion_239 | 4 | 4 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 58 | 1 | 0 | 2327 / 2235 / 3169 | 244 / 993 / 962 | — |
| C | L6 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 226 | 0 | 0 | 8690 / 3443 / 4379 | 1298 / 1364 / 708 | 0 / 0 / 452 |
| C | L6 | motion_155 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 241 | 0 | 0 | 3159 / 5391 / 3442 | 548 / 1995 / 845 | 0 / 0 / 482 |
| C | L6 | motion_205 | 2 | 2 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 190 | 0 | 0 | 9723 / 11469 / 19333 | 1042 / 6799 / 6769 | 0 / 0 / 950 |
| C | L6 | motion_239 | 4 | 4 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 46 | 1 | 0 | 1858 / 1797 / 2510 | 197 / 769 / 774 | 0 / 0 / 138 |
| C5 | L0 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_155 | 6 | 6 | 2 | 0 | 0 | 3 | 0 | 0 | 1 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_205 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | — | — | — | — |
| C5 | L0 | motion_239 | 7 | 7 | 3 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 0 | — | — | — | — |
| C5 | L6 | static_0 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 23 | 1 | 0 | 386 / 46 / 173 | 54 / 57 / 38 | 0 / 0 / 23 |
| C5 | L6 | motion_155 | 3 | 3 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 127 | 0 | 0 | 55 / 474 / 2178 | 1 / 54 / 421 | 0 / 0 / 129 |
| C5 | L6 | motion_205 | 2 | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 234 | 0 | 0 | 3409 / 6277 / 10876 | 618 / 2934 / 2932 | 0 / 0 / 468 |
| C5 | L6 | motion_239 | 3 | 3 | 2 | 0 | 0 | 1 | 0 | 0 | 0 | 208 | 0 | 0 | 1335 / 3127 / 5112 | 160 / 1318 / 2058 | 0 / 0 / 208 |

距离带及视觉列按支持 / 反证 / 未知显示，几何按各次比较的独立单元累加，视觉按逐假设的判别次数累加。多个时刻的相同单元可以出现在不同次比较中。

| 图 | 组 | 起点 | 峰值 雷达 / IMU / 图像 | 溢出 | 替换 | 跳过 | 积压 P95 s | 最大 s | 末积压 s | 末进度减末雷达头 s | 尾窗最长空白 s | 降级次数 | 末帧正确 | 进程 s / MiB |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C | L0 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.025 | 0.045 | 0.014 | -0.000 | 5.000 | 0 | 否 | 45.4 / 365 |
| C | L0 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.025 | 0.085 | 0.011 | -0.038 | 5.000 | 0 | 否 | 45.4 / 405 |
| C | L0 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.024 | 0.049 | 0.014 | -0.037 | 5.000 | 0 | 否 | 45.3 / 364 |
| C | L0 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.022 | 0.065 | 0.015 | -0.046 | 5.000 | 1 | 否 | 45.4 / 401 |
| C | L1 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.056 | 0.086 | 0.034 | -0.000 | 5.000 | 0 | 否 | 45.2 / 364 |
| C | L1 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.064 | 0.096 | 0.007 | -0.038 | 5.000 | 0 | 否 | 45.2 / 404 |
| C | L1 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.046 | 0.070 | 0.029 | -0.037 | 5.000 | 0 | 否 | 45.3 / 365 |
| C | L1 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.044 | 0.095 | 0.033 | -0.046 | 5.000 | 0 | 否 | 45.2 / 406 |
| C | L2 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.026 | 0.060 | 0.013 | -0.000 | 5.000 | 0 | 否 | 45.3 / 528 |
| C | L2 | motion_155 | 4 / 72 / 4 | 0 | 0 | 0 | 0.233 | 0.361 | 0.014 | -0.021 | 5.000 | 0 | 否 | 45.7 / 706 |
| C | L2 | motion_205 | 30 / 608 / 30 | 1 | 0 | 0 | 2.152 | 3.035 | 0.132 | -0.114 | 5.000 | 0 | 否 | 46.8 / 743 |
| C | L2 | motion_239 | 30 / 612 / 31 | 1 | 0 | 0 | 2.522 | 3.059 | 0.017 | -0.000 | 5.000 | 0 | 否 | 45.8 / 721 |
| C | L3 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.053 | 0.068 | 0.035 | -0.000 | 5.000 | 0 | 否 | 45.1 / 528 |
| C | L3 | motion_155 | 4 / 67 / 4 | 0 | 0 | 0 | 0.287 | 0.338 | 0.010 | -0.021 | 5.000 | 0 | 否 | 45.5 / 706 |
| C | L3 | motion_205 | 30 / 615 / 31 | 1 | 0 | 0 | 2.172 | 3.073 | 0.023 | -0.014 | 5.000 | 0 | 否 | 45.4 / 809 |
| C | L3 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.040 | 0.093 | 0.026 | -0.046 | 5.000 | 1 | 否 | 45.4 / 651 |
| C | L4 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.054 | 0.075 | 0.034 | -0.000 | 5.000 | 0 | 否 | 45.2 / 527 |
| C | L4 | motion_155 | 2 / 27 / 2 | 0 | 1 | 0 | 0.035 | 0.073 | 0.018 | -0.021 | 5.000 | 0 | 否 | 45.6 / 714 |
| C | L4 | motion_205 | 2 / 29 / 2 | 0 | 38 | 0 | 0.035 | 0.078 | 0.029 | -0.014 | 5.000 | 0 | 否 | 45.5 / 801 |
| C | L4 | motion_239 | 2 / 28 / 2 | 0 | 1 | 1 | 0.032 | 0.056 | 0.023 | -0.000 | 5.000 | 0 | 否 | 45.3 / 779 |
| C | L5 | static_0 | 2 / 28 / 2 | 0 | 0 | 0 | 0.042 | 0.095 | -0.002 | -0.000 | 5.000 | 0 | 否 | 46.2 / 644 |
| C | L5 | motion_155 | 2 / 27 / 2 | 0 | 0 | 0 | 0.042 | 0.072 | 0.065 | -0.021 | 5.000 | 0 | 否 | 46.2 / 693 |
| C | L5 | motion_205 | 2 / 29 / 2 | 0 | 0 | 0 | 0.043 | 0.067 | 0.035 | -0.014 | 5.000 | 0 | 否 | 46.1 / 759 |
| C | L5 | motion_239 | 2 / 28 / 2 | 0 | 0 | 0 | 0.043 | 0.075 | -0.004 | -0.000 | 5.000 | 0 | 否 | 46.3 / 673 |
| C | L6 | static_0 | 2 / 28 / 2 | 0 | 3 | 0 | 0.036 | 0.077 | 0.003 | -0.000 | 5.000 | 0 | 否 | 46.2 / 756 |
| C | L6 | motion_155 | 2 / 27 / 2 | 0 | 3 | 0 | 0.036 | 0.072 | 0.061 | -0.021 | 5.000 | 0 | 否 | 46.5 / 810 |
| C | L6 | motion_205 | 2 / 29 / 2 | 0 | 18 | 0 | 0.037 | 0.095 | 0.025 | -0.014 | 5.000 | 0 | 否 | 46.4 / 865 |
| C | L6 | motion_239 | 2 / 28 / 2 | 0 | 10 | 1 | 0.039 | 0.072 | -0.005 | -0.000 | 5.000 | 0 | 否 | 46.2 / 814 |
| C5 | L0 | static_0 | 2 / 33 / 2 | 0 | 0 | 0 | 0.024 | 0.046 | 0.017 | -0.000 | 5.000 | 0 | 否 | 45.2 / 376 |
| C5 | L0 | motion_155 | 2 / 33 / 2 | 0 | 0 | 0 | 0.024 | 0.087 | 0.002 | -0.038 | 5.000 | 0 | 否 | 45.5 / 404 |
| C5 | L0 | motion_205 | 2 / 33 / 2 | 0 | 0 | 0 | 0.026 | 0.044 | 0.016 | -0.037 | 5.000 | 0 | 否 | 45.4 / 374 |
| C5 | L0 | motion_239 | 2 / 34 / 2 | 0 | 0 | 0 | 0.024 | 0.090 | 0.015 | -0.046 | 5.000 | 1 | 否 | 45.4 / 405 |
| C5 | L6 | static_0 | 2 / 33 / 2 | 0 | 3 | 1 | 0.054 | 0.070 | 0.034 | -0.000 | 5.000 | 0 | 否 | 46.6 / 737 |
| C5 | L6 | motion_155 | 2 / 27 / 2 | 0 | 3 | 0 | 0.041 | 0.096 | 0.036 | -0.021 | 5.000 | 0 | 否 | 46.4 / 910 |
| C5 | L6 | motion_205 | 2 / 29 / 2 | 0 | 9 | 0 | 0.037 | 0.100 | 0.002 | -0.014 | 5.000 | 0 | 否 | 46.6 / 783 |
| C5 | L6 | motion_239 | 2 / 28 / 2 | 0 | 11 | 0 | 0.049 | 0.059 | 0.029 | -0.000 | 5.000 | 0 | 否 | 46.4 / 819 |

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
| C | L1 | motion_239 | — | ambiguous global candidates ×4，verified ×2，no acceptable global candidate ×1 | ambiguous global candidates ×4，no acceptable global candidate ×1，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C | L2 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L2 | motion_155 | verification timeout ×16 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L2 | motion_205 | local scan registration: invalid IMU or scan timing ×5 | ambiguous global candidates ×2 | sensor queue overrun; discarded integration continuity ×1，manager shutdown ×1 |
| C | L2 | motion_239 | local scan registration: invalid IMU or scan timing ×14，sensor queue overrun; discarded integration continuity ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，ambiguous global candidates ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，sensor queue overrun; discarded integration continuity ×1 |
| C | L3 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L3 | motion_155 | verification timeout ×16 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L3 | motion_205 | local scan registration: invalid IMU or scan timing ×5，sensor queue overrun; discarded integration continuity ×1 | ambiguous global candidates ×1，verified ×1 | sensor queue overrun; discarded integration continuity ×1，recovery committed ×1 |
| C | L3 | motion_239 | local scan registration: invalid IMU or scan timing ×5 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，未返回搜索 ×1，verified ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，local scan registration: GICP did not converge / adjacent scan: independent geometric validation failed ×1，recovery committed ×1 |
| C | L4 | static_0 | — | verified ×1 | recovery committed ×1 |
| C | L4 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，recovery committed ×1 |
| C | L4 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L4 | motion_239 | — | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，ambiguous global candidates ×1，no acceptable global candidate: tiles=67, query=2127, best_correspondences=45, correspondence_candidates=99, solved=46, gravity_pass=0, best_solver_inliers=6, best_inliers=4360, best_overlap=0.830634, refinement=independent geometric validation failed ×1，verified ×1，未返回搜索 ×1 | verification propagation exceeds motion limit ×2，no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=88, solved=41, gravity_pass=0, best_solver_inliers=6, best_inliers=1103, best_overlap=0.165467, refinement=GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2127, best_correspondences=45, correspondence_candidates=99, solved=46, gravity_pass=0, best_solver_inliers=6, best_inliers=4360, best_overlap=0.830634, refinement=independent geometric validation failed ×1，manager shutdown ×1 |
| C | L5 | static_0 | verification timeout ×45 | ambiguous global candidates ×1 | verification timeout ×1 |
| C | L5 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L5 | motion_239 | — | 未返回搜索 ×2，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，independent scan verification failed: independent geometric validation failed ×1，local scan registration: independent geometric validation failed / adjacent scan: independent geometric validation failed ×1 |
| C | L6 | static_0 | verification timeout ×44 | ambiguous global candidates ×1 | verification timeout ×1 |
| C | L6 | motion_155 | verification timeout ×15 | ambiguous global candidates ×1，verified ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，未返回搜索 ×1 | verification timeout ×1，manager shutdown ×1 |
| C | L6 | motion_239 | — | 未返回搜索 ×2，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1 | local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，no acceptable global candidate: tiles=67, query=2380, best_correspondences=15, correspondence_candidates=93, solved=45, gravity_pass=0, best_solver_inliers=6, best_inliers=3295, best_overlap=0.533258, refinement=independent geometric validation failed ×1，independent scan verification failed: independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: independent geometric validation failed ×1 |
| C5 | L0 | static_0 | — | verified ×1 | recovery committed ×1 |
| C5 | L0 | motion_155 | — | ambiguous global candidates ×3，verified ×2，no acceptable global candidate ×1 | ambiguous global candidates ×3，no acceptable global candidate ×1，independent scan verification failed: GICP did not converge ×1，recovery committed ×1 |
| C5 | L0 | motion_205 | — | verified ×1 | recovery committed ×1 |
| C5 | L0 | motion_239 | — | ambiguous global candidates ×4，verified ×2，no acceptable global candidate ×1 | ambiguous global candidates ×4，no acceptable global candidate ×1，independent scan translation correction exceeds threshold ×1，recovery committed ×1 |
| C5 | L6 | static_0 | — | verified ×1 | recovery committed ×1 |
| C5 | L6 | motion_155 | — | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，ambiguous global candidates ×1，verified ×1 | no acceptable global candidate: tiles=67, query=2456, best_correspondences=28, correspondence_candidates=113, solved=35, gravity_pass=0, best_solver_inliers=6, best_inliers=571, best_overlap=0.0931333, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，manager shutdown ×1 |
| C5 | L6 | motion_205 | verification timeout ×15 | ambiguous global candidates ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 | verification timeout ×1，no acceptable global candidate: tiles=67, query=2637, best_correspondences=36, correspondence_candidates=119, solved=36, gravity_pass=0, best_solver_inliers=6, best_inliers=4000, best_overlap=0.612276, refinement=GICP did not converge ×1 |
| C5 | L6 | motion_239 | — | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，未返回搜索 ×1，verified ×1 | no acceptable global candidate: tiles=67, query=2631, best_correspondences=47, correspondence_candidates=115, solved=20, gravity_pass=0, best_solver_inliers=5, best_inliers=4159, best_overlap=0.623912, refinement=independent geometric validation failed ×1，local scan registration: GICP did not converge / adjacent scan: GICP did not converge ×1，manager shutdown ×1 |


## 文件与复算

真值文件 SHA-256 为 \`e4b6d79ac500d517dbb88c8933df31ca6b0bffb2fdf5e5988456be81f7280b64\`。该文件只在评分和复算读取。每条位姿误差保存在评分文件的 \`localization → 地图 → 组 → trials → 起点 → pose_errors\`，候选前缀在同级 \`candidates\`。

[封存目录清单](../hawkins_degenerate_20261212_165201/seal.json) · [求解结果与状态](../hawkins_degenerate_20261212_165201/mapping/collection.json) · [36 个定位槽位](../hawkins_degenerate_20261212_165201/localization/collection.json) · [复算日志](../degenerate_evidence/hawkins_degenerate_20261212_165201/audit.log)
