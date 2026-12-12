# 反向视角校正与视觉验证

## 结论与适用范围

本目录 `probe-` 开头的记录固定[上一版 C5 的去程轨迹和地图](../../hawkins_refine/runs/final/mapping/C5/mapping/)。重新生成视觉证据后，再用同一份程序和同一张地图的摘要检查回程图像。两个方向均不读取参考轨迹。每张图先做描述子检索，再独立计算两次 PnP。地图约束未改变，新图的整体回放另算。

| 观测 | 原版 | 侧视校正 |
| --- | ---: | ---: |
| 具有双视角、近场 LiDAR 支撑的地标 | 7,179 | 8,597 |
| 949 张去程非关键帧中通过两次 PnP | 184 | 229 |
| 相对冻结相机位姿超出 0.5 m 或 5° 的通过帧 | 0 | 0 |
| 1,600 张回程图像中达到 18 对互检 | 751 | 1,242 |
| 回程合格内点数的单帧最大值 | 10 | 12 |
| 回程达到 6 个合格内点的帧数 | 44 | 29 |
| 回程达到 18 个合格内点的帧数 | 0 | 0 |

[逐帧配对](probe-compare.log)显示，去程非关键帧双次通过有 171 张相同，新增 58 张，损失 13 张。首轮合格意味着至少 18 个内点，每个内点均为正深度、误差不超过 3 px，且至少覆盖 4 × 3 划分中的 6 个网格。随后按估计视角与遮挡过滤，重新要求完整的 PnP 条件，并检查两次结果的差异。只有最初的候选互检数量在回程明显改善。合格内点不足，当前结果无法确认回程获得可靠的视觉位姿。

[去程检查](probe-outbound.log)重新匹配了 17,194 个真实传感器像素，重投影误差中位数 0.681 px、P95 为 1.6612 px，最大 1.9993 px。校正后地标涉及 309 张去程源图像，其中 122 张通过双次 PnP。非关键帧 229 张通过的相机与冻结轨迹平移差中位数 0.0157 m、P95 为 0.0504 m，旋转差分别为 0.2755°、0.7649°。此偏差仅检查图内一致性。

[回程检查](probe-return.log)的四段峰值分别为 12、10、12、8 个合格内点。[逐阶段统计](probe-stages.md)给出每道门的数量。回程帧依赖相同走廊和相近时刻的观测，不作为独立场景样本。单帧诊断不替代在线的双帧一致性、几何竞争与连续确认。

## 改动和保护条件

1. 保留原始图像 ORB。对已标定的针孔图像，相机绕自身光心向左、右、上、下各作 90° 旋转，再从虚拟图像偏移的视窗中取样。只能使用原图已有像素，未增加实际视场。对遮挡掩膜做相同变换并收缩有效区。每一方向的 ORB 数量和视窗面积均有上限。
2. 把每个新关键点投影回物理相机。双向互检、观测基线、视差、三角化、双视角 2 px 重投影与近场独立端点支持继续在物理相机坐标下检查。地图端同一张图中的像素和 0.12 m 体素均去重。查询端同一原始像素重复出现在不同视窗时只能贡献一个内点。
3. 固定地图 v3 证据显式标识使用校正描述子，保留 v1 和 v2 的读取路径。所有裁剪共享原始曝光时间，绝不把同图的两个虚拟视窗算成两帧。跨地点等距最佳匹配仍剔除，远距离第一名票数打平时保留未知。法向、回环或里程计不参与这条视觉检索。
4. [反向墙面回归](ctest.log)按几何模型对固定纹理做两次相向投影，使用相距 4 m、相差 180° 的相机。已知几何下的 3 px 双向互检内点由 1 增至 53。这条测试仅证明几何变换与描述子能够在有共同纹理时工作。单面墙的点可能过于集中，不能单独证明全局重定位。

## 反向同侧检查与最终程序

最终代码在第二轮可见性判断中补充了近场同侧检查。观察方向夹角超过 90° 时，只有附近的直接近场回波形成可信平面，且两次观测位于同侧并离开平面一定距离，才允许进入遮挡复核。单线、交界处、墙背面和远距回波无法通过[专项反例](side-green.log)。角度测试的[旧行为](side-red.log)会拒绝同侧反向观测。

[原地转向的几何容量统计](visibility_v4.log)覆盖新 C5 的 325 个关键帧。保持相机中心不动，绕地图竖直方向旋转 180°。遍历全目录、检查相机有效区域、8 px 深度遮挡和 0.12 m 体素去重后，至少有 18 个地标的位置从 33 增至 292。再要求覆盖 6 个图像网格时，位置数从 6 增至 80，正向维持 288。这只反映已知位姿下的几何上限，不涉及描述子、真实回程位姿或 PnP 求解。

最终的[逐阶段诊断](final-stages.md)及[全量回程检查](final-return.log)使用同一冻结地图和绑定的最终库。旧中间诊断的第二轮遮挡检查使用了与提取相同的联合掩膜。最终脚本按生产代码使用相机有效区域做遮挡检查，特征提取仍使用联合掩膜。两版去程通过数不可用于直接推算同侧检查的增益。适配器名称 v4 标识诊断版本，证据文件仍为 v3。

## 复现

原较早版本的数据见[视觉复核](../../hawkins_refine/visual/README.md)。本目录代码要求运行本次项目构建。用于正式新图的命令如下，在工作区根目录运行。第一个参数为新批次目录，需包含 `mapping/C5/mapping`、`localization/runtime.json`、`localization/C5/assets`。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
d=validation/hawkins_geometry/visual
tmp=$(mktemp -d)
run=${1:?run directory}
unset OUTBOUND_PROBE_ASSETS
bash "$d/build_adapter_v4.sh" "$tmp/catalogue.so"
/usr/bin/python3 -B "$d/check_geometry.py" "$run/mapping/C5/mapping" "$run/localization/C5/assets/outbound.rays"
/usr/bin/python3 -B "$d/check_pnp_v4.py" "$run" "$tmp/catalogue.so" "$tmp/outbound.csv" outbound outbound_nonkey
/usr/bin/python3 -B "$d/check_pnp_v4.py" "$run" "$tmp/catalogue.so" "$tmp/return.csv" static_0 motion_155 motion_205 motion_239
/usr/bin/python3 -B "$d/attrition.py" "$tmp/outbound.csv" "$tmp/return.csv"
/usr/bin/python3 -B "$d/visibility_v4.py" "$run" "$tmp/catalogue.so" "$tmp/visibility.csv"
```

适配器调用生产版校正特征生成和地图检索函数，Python 独立执行三维点投影、互检、RANSAC、深度及可见性判断。正式新图检查必须与批次绑定的动态库 SHA-256 和证据 SHA-256 一致。仅开发时的去程对照使用 `OUTBOUND_PROBE_ASSETS` 指向临时重建的 `outbound.idx` 和 `outbound.rays`。回程对照被限定为已完成去程核验且程序、地图摘要一致的版本。任何新摘要必须走正式批次核验。
