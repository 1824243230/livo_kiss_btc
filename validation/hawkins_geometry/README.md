# Hawkins 走廊的几何检索、视觉跨视角匹配和离线优化

## 最终回放结果

**全局定位未通过，四段均未发布位姿，输入溢出为零。** [评分](score-final.log)返回 1，[独立复算](audit-final.log)确认同一失败结果。下表是搜索候选误差，与发布位姿误差分开。各段先选局部误差相对 0.5 m 和 5° 两个门槛的最大比值最小者，再用全局变换复算同一候选。

| 起点 | 有效搜索返回次数 | 保留候选总数 | 局部最佳 m / ° | 同一候选全局 m / ° |
| --- | ---: | ---: | ---: | ---: |
| 静止 | 1 | 5 | 0.194 / 0.60 | 0.634 / 0.64 |
| 155 s | 1 | 42 | 0.136 / 0.50 | 0.840 / 1.66 |
| 205 s | 1 | 33 | 0.262 / 0.48 | 0.468 / 0.76 |
| 239 s | 2 | 21 | 0.258 / 2.53 | 1.790 / 1.29 |

[最终逐次评分](recall/final.csv)中 618 个种子经精配准与几何验证后，有 110 个通过，合并后保留 101 个，其中局部合格 4 个、全局合格 1 个。四段均出现局部合格候选。新增起伏分支的 28 个种子中局部合格仍为零。155 s 的前两次查询因局部配准失败取消。异步调度会改变实际采集的锚点、搜索量和验证次数，单次回放不能隔离不同分支的因果贡献。

[最终拒绝原因](recall/final-rejection.csv)显示，205 s 的全局合格候选参与 73 次比较，只有 3 次满足回波数量、比例、扇区等必要条件，均未同时排除反向。239 s 首次查询启动约 15.55 s 后出现持续横墙并提前重搜。第二次尝试因局部配准失败取消，第三次完成搜索。第三次的局部最佳候选在 20 次比较中均没有独立远距支撑，最近去程锚点本身的全局位置误差为 1.828 m。此时已经超过 30 s 冷启动时限。末 5 s 正确覆盖率为 0%，未能评价初始化成功以后的跟踪稳定性。

优先解决首轮跨视角对应点的空间分布不足和新锚点的独立观测不足，同时保留歧义拒发。相机与雷达未确认同一位置前，局部贴合的解仍不能安全用于重置。

## 验证边界

本轮在一个数据集上做 C5 建图、L6 定位专项验证。[原专项结果](../hawkins_refine/README.md)和[上次全矩阵结果](../hawkins_v2/degenerate_report.md)保留。复用已封存的在线 B 输出和去程 LiDAR、IMU、相机观测，未重新运行在线 B 或完整的 36 组对照。只在去程结束后优化并冻结地图，回程仅用于固定地图上的在线定位和诊断。参考真值只用于评分。全部去程轨迹均为相同的 1,275 个时刻。按原约定，参考刚体与 IMU 重合，未单独标定两者外参。

主批次 [primary](runs/primary/results.json) 用新求解器建图和采集四组定位，随后修正反向可见性，在[同一张冻结地图](runs/final/map_origin.json)上重新构建索引并采集 [final](runs/final/results.json)。两次地图封存、索引和地标证据文件的 SHA-256 分别一致。用于离线优化的参数和求解器未改动，保留原有默认地图与配置。四段有时间重叠。

按去程的唯一固定尺度刚体变换统一验收。每段 1 倍速 40 s，冷启动后 30 s 内须开始 5 s 连续正确跟踪，最大间隔 0.5 s。任一已发布位姿平移超过 0.5 m 或旋转超过 5° 均判失败，无发布也失败。239 s 另查 [274,279) s 的正确覆盖、无降级、末态和溢出。最近去程锚点对齐只用于事后诊断。

## 离线建图

[消融设计与同点对照](normals/README.md)记录了相同输入下的全部试验。比较的是同一批 43,494 个留出回波，训练交集为零。留出数据参与了开发比较，不能视作独立泛化测试。冻结方案后，使用[独立评分脚本](normals/score_frozen.py)计算[各变体全局误差](normals/scored.csv)。

| 受控改变 | 第二轮跨窗联系 | 留出支撑数 | 留出距离 RMSE，m | 轨迹 RMSE，m |
| --- | ---: | ---: | ---: | ---: |
| 上轮 C5，法向分组、方差、独立 Huber 和跨窗均启用 | 142 | 16,691 | 0.10289 | 2.098 |
| 只关闭分组 | 137 | 17,739 | 0.11077 | 1.913 |
| 只关闭方差 | 149 | 17,646 | 0.10628 | 2.045 |
| 只关闭跨窗 | 0 | 20,518 | 0.10774 | 1.820 |
| 关闭分组和方差，独立 Huber | 154 | 20,121 | 0.10970 | 1.784 |
| 关闭分组和方差，合并 Huber | 158 | 19,603 | 0.10151 | 1.482 |
| 本轮 C5，全部保留并改进步长选择 | 156 | 27,083 | 0.07745 | 1.566 |

前四行隔离分组、方差、跨窗的单独影响。第五、六行在相同等权条件下隔离鲁棒损失耦合。单独禁用跨窗或分组能减小全局误差，同时会增加共同留出点的残差。不能仅根据跨窗数量判断好坏。受控改动会影响下一轮关联，差值不可相加。

旧版首轮允许 IMU 代价下降掩盖平面和视觉代价恶化。新版先对整组状态和地标插值，再约束弱可观方向。同时检查总成本、平面和视觉成本。两轮均拒绝了 3 个破坏几何的更新，分别采用 1/16、1/32 的正步长。全部失败时禁止导出。12 个诊断组中 11 个成功，1 个强惩罚试验达迭代上限，保留了[失败记录](normals/verify.log)。

[正式去程摘要](runs/final/mapping/C5/mapping/offline_summary.yaml)与受控试验一致。与上次去重版相比，12,890 个共同支撑点上的距离 RMSE 从 0.09841 降至 0.06749 m。首尾相对平移从 13.075 降至 10.201 m，旋转从 5.717° 降至 4.621°。全局平移 RMSE 仍高于在线 B 的 1.514 m 和历史等权合并损失的 1.482 m，未达到 1 m 的阶段目标。

## 候选召回与独立验证

1. 在方向检查启用时，分别提取两侧墙的有序横向起伏。局部拟合两墙中心线，去除缓慢弯曲，反向同时交换左右和反转纵向顺序。只补充种子，原有强峰和全图三维搜索保留。继续使用 KISS-Matcher 粗配准、small_gicp 精配准和独立验证。
2. 对最初仅观测到平行墙面、仍有多个竞争解且没有累计支持的查询，检测后续近场点云中持续出现的横墙。确认后取消旧任务并重新采集，遵守原重试等待和尝试上限。旧帧不能验证新解。详见[判据和无真值复核](spatial/README.md)。
3. [浅凹槽与相似走廊反例](recall/red3.log)中，最接近反向种子的平移误差从 4.127 降至 [0.066 m](recall/axial.log)。简单单走廊对照在旧程序上已能通过。合成结果只检验检索分支，无法代替真实回程。

[前一版实测](recall/control.csv)中 239 s 没有局部合格的保留候选，局部最佳误差 20.953 m。[本轮首批](recall/primary.csv)在首次搜索启动 15.33 s 后因持续出现横墙而取消旧会话，第二次完成的查询将局部误差降到 0.421 m、0.43°，同一候选的全局误差为 1.486 m、2.26°。两个查询锚点不同，比较反映整段重新搜索能力。新增的 40 个墙面起伏种子中，局部合格数为零。不能把真实回程的改善归给起伏特征。

205 s 的首批全局合格候选为 0.468 m、0.76°。在 71 次比较中，3 次满足有效回波数量、比例和扇区等必要条件，只有 1 次还能排除反向。在此次比较中只排除了 32 个其他候选中的 21 个。没有任何比较能排除全部竞争者。[验证记录](recall/primary-rejection.csv)只复核必要条件，未放宽可观测性或时序要求。

## 视觉跨视角匹配

用标定的相机内参把原图内的侧墙、顶面和地面投影到多个观察方向。ORB 特征仍映射回原像素，三角化时检查正深度、双向互检、两视角重投影和近场回波支撑。对同一曝光的重复像素只计一次。新视觉证据文件为 v3，继续读取 v1 和 v2。

- [同一旧图对照](visual/README.md)中，回程至少有 18 对互检的帧从 751/1,600 增至 1,242/1,600，但没有一帧通过首次 PnP。此处只更换了视觉处理。
- [最终地图](runs/final/localization/C5/assets/build.log)保留 8,172 个地标，2,028 个使用了校正特征。16,344 次观测对原像素的重投影 P95 为 1.68 px。所有地标距直接近场端点不超过 0.20 m。[去程图内自检](visual/final-outbound.log)中，120/310 张源图和 233/949 张非关键帧通过两次 PnP，后一组相对冻结相机位置差 P95 为 0.055 m。
- 旧可见性判据用两条视线的夹角筛除反向观察，会剔除同一墙面上从两端拍到的地标。现在允许可信局部平面补充同侧判断。对 325 个去程关键帧原地反转 180°，[有至少 18 个地标和 6 个网格的地点](visual/visibility_v4.log)从 6 增至 80。正向维持 288 个地点。此项仅在第一轮 PnP 通过后使用。
- [真实回程诊断](visual/final-stages.md)逐帧重算了所有 1,600 张图的几何验证。[1,195 张](visual/final-return.log)达到至少 18 对互检，但各段第一轮有效内点峰值为 16、12、16、11，均未达到 18。两处 16 个内点来自重叠片段的同一时间戳，且仅覆盖 3 个网格。真实回程没有帧进入第二轮，因此同侧补充未在这里产生有效位姿。离线逐帧统计与在线验证次数分开。仍须双次 PnP、至少 18 个正深度且重投影不超过 3 px 的独立内点、6 个网格以及时序一致性。

## 验证与复现

[本轮代码补丁](changes.diff)基于开始时的工作区生成，含 17 个生产和测试文件，在隔离目录重放并逐字节比较。诊断脚本及数据位于本目录，未包含在补丁里。未改动原有验收脚本和评分规则。运行后保留了采集数据，并[恢复原工程日志](restore.log)。

[编译](current-build.log)、[18 项 CTest](current-ctest.log)、[35 项评分测试](current-test_score_runs.log)、[4 项在线测试](current-test_online_probe.log)、[2 项专项测试](current-test_refined.log)及[离线失败处理](current-multiline.log)通过。新增用例包括 AxialReliefRecall、FreshTransverseWall、CanonicalReverseDescriptors、ReverseWallVisibility 和 GeometrySafeBacktracking。部分 ROS 测试输出了瞬时 XML-RPC 连接告警，所有测试进程正常结束。验收按实际采集的传感器收发、队列、时间和位姿记录另行检查。

从工作区根目录执行，需保留已安装的 ROS 依赖和注册输入。以下命令核验已有批次，重建程序前可先检查运行库摘要。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_HOME="$PWD/.ros" PYTHONPATH="$PWD/scripts:$PYTHONPATH"
v=validation/hawkins_v2
d=validation/hawkins_geometry
batch="$PWD/$d/runs/final"
/usr/bin/python3 -B "$v/run_refined.py" audit "$batch"
/usr/bin/python3 -B "$d/normals/score_frozen.py" "$batch"
/usr/bin/python3 -B "$d/recall/measure.py" "$batch"
/usr/bin/python3 -B "$d/recall/validation.py" "$batch" "$d/recall/final.csv"
```

新建独立批次可继续运行以下命令。score 返回 1 表示性能未通过，此时仍应执行 audit。返回 2 表示执行或证据校验出错。

```bash
set -e
./build.sh --make-args -j3 -l18
source devel/setup.bash
(cd build/yh_livo && ctest -j2 -V --output-on-failure)
for name in test_score_runs test_online_probe test_refined
do
  /usr/bin/python3 -B "$v/$name.py" -v
done
batch="$PWD/$d/runs/$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 -B "$v/run_refined.py" mapping "$batch"
/usr/bin/python3 -B "$v/run_refined.py" localization "$batch"
status=0
/usr/bin/python3 -B "$v/run_refined.py" score "$batch" || status=$?
test "$status" -le 1
/usr/bin/python3 -B "$v/run_refined.py" audit "$batch"
echo "score exit $status"
```
