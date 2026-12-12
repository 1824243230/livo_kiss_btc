# 去程视觉几何复核

这项诊断按图像核对冻结地标、描述子与位姿求解。无需参考轨迹，定位端的双帧时序一致性和独立雷达验证仍应查阅正式回放。

## final 批次实测

[最终代码](../changes.diff)进一步排除了跨地点等距描述子在局部 PnP 中的重复使用。[地标](final-geometry.log)和中间版本相同。[去程](final-outbound.log)中，源图像 97/308、非关键帧 184/949 通过两次 PnP。[回程](final-return.log)的互检通过帧为 751/1,600，首次 PnP 的有效内点最多 10 个，仍无合格位姿。详见[逐阶段统计](final-stages.md)与[最终结论](../README.md)。

## second 批次实测

[原批次检查](before.log)和[本次检查](second-geometry.log)均只依赖去程。原批次从 LK 像素附近借用 ORB 描述子，本次直接由真实 ORB 像素三角化。两次轨迹也有差异，不能将全部变化归于单项代码修正。

| 去程指标 | 原 C5 | 本次 C5 |
| --- | ---: | ---: |
| 有多视角支持的地标 | 236 | 7,179 |
| 对应的描述子 | 961 | 14,358 |
| 与首帧的汉明距离中位数，位 | 73 | 28 |
| 与首帧的汉明距离 P95，位 | 140.8 | 46 |
| 至冻结点云最近距离中位数，m | 0.1420 | 0.1090 |
| 至冻结点云最近距离 P95，m | 0.7003 | 0.2019 |
| 离冻结点云超过 0.30 m 的地标 | 46 | 0 |

[索引构建](../runs/second/localization/C5/assets/build.log)自动屏蔽 27,831 个重复出现的固定像素。43,582 对互检结果中，有 17,834 对通过三角化几何检查，7,179 对经去重和近场直接端点检查保留。复核时从原图重提全部 14,358 个描述子，逐项匹配原始像素，正深度均合格，重投影偏差中位数 0.6913 px，P95 为 1.6528 px，最大值 1.9988 px。近场直接端点最大偏差不超过 0.20 m。冻结点云经过下采样，因此与直接端点的最近距离统计不同。

[去程核验](second-outbound.log)及[逐帧结果](second-outbound.csv)采用正式定位的动态库。1,275 张图像中有 3 张未准入。323 张准入关键帧中有 308 张实际生成了地标，其中 94 张通过双次 PnP。另有 949 张准入非关键帧，其中 769 张达到 18 个有效内点，216 张同时覆盖 6 个网格，186 张通过可见性复核和两解一致性检查。后者相对冻结相机位姿的平移差中位数为 0.0159 m，P95 为 0.0481 m，旋转差分别为 0.2579°、0.7012°。空间分布不足导致 553 张非关键帧未能进入可见性复核。图内一致性不衡量全局漂移。

[逐阶段统计](second-stages.md)和[回程逐帧记录](second-return.csv)显示，1,600 张回程图像中有 1,362 张得到至少 18 个候选地标，740 张得到至少 18 对互检匹配。正深度且重投影不超过 3 px 的 RANSAC 内点数在四段的峰值分别为 8、9、8、10，均未达到 18。失败发生在第一次几何位姿求解，不能归因于双帧时间限制。相机自检通过仍无法证实反向跨视角匹配有效。详见[日志](second-return.log)。

本段针对 second 的已封存程序。其后代码进一步修复了跨地点描述子等距时，少量独立票选出的局部邻域仍可能借用等距特征进行 PnP 的问题。修正后的运行需核对新批次记录，避免混用程序身份与性能结论。

## 生成与检查边界

- 旧 v1 索引继续存储原有 LK 附近的描述子。新版 `--evidence` 改为直接匹配准入的去程关键帧，依据取到的真实 ORB 中心做跨帧三角化。相机位姿为 IMU 的世界位姿乘以相机到 IMU 的刚体变换。
- 遮挡掩膜仅在至少 8 个彼此相距 1.5 m 的相机中心有数据时启用，最多采 24 个视角。重复检测的像素区域扩展半个描述子宽度。新增遮挡超过原有效面积的四分之一时保留原掩膜。在线与标定掩膜求交。
- 每个当前关键帧最多尝试 3 个时间间隔不超过 2 s 的先前视角。要求基线至少 0.1 m、视差角正弦至少 0.02、双向最近描述子一致、比值小于 0.75、汉明距离至多 64 位、两视角均在正深度 0.6–30 m 内、重投影误差至多 2 px。每幅图像中像素和 0.12 m 体素均不可重复使用。
- 三维点必须距准入近场雷达端点至多 0.20 m。近场槽逐一保存原始距离小于 30 m 的直接端点，不读取占据和自由空间投票。回波留出区从 31 m 开始，两者互不相交。端点邻近只能说明局部几何相符，无法单独证明遮挡关系。
- 检索先由描述子投票生成局部邻域，查询端没有初始位姿。空间分离地点之间的等距描述子不投票，最高票的远距地点并列时返回空。原有两次 PnP、至少 18 个有效内点、六个图像网格、3 px 重投影误差及时间一致性要求保持不变。

## 复核命令

从工作区根目录执行。命令在临时目录生成新的只读适配器和诊断结果，不覆盖已封存的内容。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
d=validation/hawkins_refine/visual
r=validation/hawkins_refine/runs/final
old=validation/hawkins_degenerate_20261212_220738
temp=$(mktemp -d)
bash "$d/build_adapter.sh" "$temp/catalogue.so"
if [[ $r == */second ]]; then
  export LD_LIBRARY_PATH="$PWD/$d/second-runtime:$LD_LIBRARY_PATH"
fi
for run in "$old" "$r"; do
  /usr/bin/python3 -B "$d/check_geometry.py" "$run/mapping/C5/mapping" "$run/localization/C5/assets/outbound.rays"
done
/usr/bin/python3 -B "$d/check_pnp.py" "$r" "$temp/catalogue.so" "$temp/outbound.csv" outbound outbound_nonkey
/usr/bin/python3 -B "$d/check_pnp.py" "$r" "$temp/catalogue.so" "$temp/return.csv" static_0 motion_155 motion_205 motion_239
/usr/bin/python3 -B "$d/attrition.py" "$temp/outbound.csv" "$temp/return.csv"
```

`catalogue.cpp` 链接工作区的 `liblocalization.so` 并调用 `MapEvidence::load`、`MapEvidence::retrieve`。Python 端检查实际加载路径，并逐项匹配对应批次的动态库及证据 SHA-256。second 的复核可加载另存的同一动态库。随后读取原图，重新提取 ORB，按逐像素投影、双次 PnP 与可见性复核。采用与项目相同的 OpenCV 4.2.0。单图通过还须两次相机中心之差不超过 0.30 m，旋转之差不超过 4°。

去程源图像为参与地标生成的关键帧，属于自检。去程非关键帧仅纳入状态记录允许使用且不在关键帧表中的原图，图像未用于本次地标描述子生成。去程优化里程计仍利用去程传感器，因此仅在检索和求解后对照冻结相机位姿检查内部一致性。四段回程的图像单独报告，使用同一冻结地标库，片段间有重叠。

`before.log` 是原始批次的复核。开发过程中的 `build.log`、`build-verified.log` 和 `after-initial.log` 均来自旧 C5 轨迹上的中间版本。最终表现只采用新批次。反例见 `near-red.log`，修复后见 `near-green.log` 和完整测试记录。
