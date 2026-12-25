# 实施任务

> 已停用，原计划 0/14 项实施。本目录仅保留设计历史，不执行其中的任务或同步规范。现行方案见[弱光长走廊的激光惯性定位](../../changes/strengthen-corridor-lio/proposal.md)。

先保留当前工作区的未提交内容。**完成 1.1、1.2 及两轮旧版 P0 后才开始修改生产代码或重编译。** 新工具在封存前实现，不改旧程序和旧评分入口。

关键链按共享求解器、版本快照与独占回放资源串行安排。1.1 → 1.2 → 1.3 → 2.1 → 2.2 → 2.3 → 2.4 → 3.1 → 3.2 → 3.3 → 3.4 → 4.1 → 4.2 → 4.3。工程工作量估算 52 小时。大型变更 project buffer 取 50% 即 26 小时，供跨模块集成、负例复核与失败重跑。估时不代表实包运行耗时。

各任务先按[覆盖账本](scenario-test-map.md)注册失败用例，修复后重跑并保存证据。C++ 文件先运行 `./build.sh -DCATKIN_ENABLE_TESTING=ON`，新增测试函数必须通过测试入口实际调用。无匹配或无行为断言不算通过。命令均在仓库根目录加载 `source devel/setup.bash` 后运行。以下是拟实现的命令约定，目录参数统一指向同一新批次。

- `prepare` 指 `/usr/bin/python3 -B scripts/prepare_hawkins_tracking.py --root "$batch"`。
- 其余实验子命令使用 `/usr/bin/python3 -B scripts/hawkins_suppression.py <子命令> --root "$batch"`，每次采集输出目录独占，复算只读。调度器的采集部分与评分部分分开封存。改动采集行为须从可复原快照重跑 P0。

## 1. 输入与改动前基线

- [ ] 1.1 实现补充图像独立派生与验封
  - 文件：`scripts/prepare_hawkins_tracking.py`、`scripts/test_hawkins_suppression.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`/usr/bin/python3 -B scripts/test_hawkins_suppression.py -v` 先跑错绑负例，再执行 `prepare`。核对 6,720 张原图、2,800 张主图和 3,920 张补充帧的时间集合、像素、掩码和原三路摘要。
  - 覆盖 scenario：校正与帧身份守恒 / 派生输入错绑
  - 分系统影响：数据准备与评分
  - 依赖：无
  - 估时：3 小时

- [ ] 1.2 建立隔离调度器并封存改动前 P0 两轮
  - 文件：`scripts/hawkins_suppression.py`、`scripts/test_hawkins_suppression.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`/usr/bin/python3 -B scripts/test_hawkins_suppression.py -v` 及 `freeze --group P0`、`capture --group P0`、`verify --group P0`。在不提供参考轨迹的估计环境核对两轮订阅、运行依赖和首发时钟。缺证时保留失败记录，禁止以新版伪造 P0。
  - 覆盖 scenario：校正与帧身份守恒 / 派生输入错绑 / 冻结与前缀隔离 / 实时首发与独立复算
  - 分系统影响：输入、发布与评分
  - 依赖：1.1
  - 估时：4 小时

- [ ] 1.3 注册模式校验与影子状态隔离
  - 文件：`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/include/corridor_suppression.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/cmake/Tests.cmake`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^replay_runtime_test$'` 和 `./test.sh -R '^(localization_runtime_test|long_corridor_config_test)$'`。逐项非法参数须含字段名，缺省与显式 off 无新增订阅，冲突在读首帧前拒绝。
  - 覆盖 scenario：缺省关闭与仅诊断
  - 分系统影响：节点装配、配置与运行时
  - 依赖：1.2
  - 估时：2 小时

## 2. 几何与激光退化抑制

- [ ] 2.1 实现独立分片几何、消元和投影分解
  - 文件：`src/yh_livo/include/corridor_geometry.h`、`src/yh_livo/src/frontend/corridor_geometry.cpp`、`src/yh_livo/cmake/Libraries.cmake`、`src/yh_livo/cmake/Tests.cmake`、`src/yh_livo/tests/corridor_geometry_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。固定关联缩放先验，从无噪声秩 3/5/6 及旋转耦合构造验证单位、坐标系和输入顺序不变，旋转世界坐标 37° 跨旧网格时局部分片成员和权重不变，复制造成增信则失败。
  - 覆盖 scenario：先验不改变几何分类 / 等价变换与证据不足
  - 分系统影响：激光几何与前端测试
  - 依赖：1.3
  - 估时：4 小时

- [ ] 2.2 接入同帧谱诊断与按提交推进的滞回
  - 文件：`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/include/voxel_map.h`、`src/yh_livo/include/corridor_suppression.h`、`src/yh_livo/src/frontend/corridor_geometry.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/corridor_geometry_test.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/include/preprocess.h`、`src/yh_livo/src/frontend/preprocess.cpp`、`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/include/recovery_inputs.h`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'` 和 `./test.sh -R '^replay_runtime_test$'`。对多次迭代、引导地图重试、端面出现与消失检查方向和解除时刻。五个试验模式均核对常规来源。C、H 在旧模式关闭且无辅助回波时也须穿过实际切分、排序和降采样完成判向。校验缺来源回退及影子统计不影响常规状态。
  - 覆盖 scenario：先验不改变几何分类 / 等价变换与证据不足 / 端面恢复与迭代重试 / 缺省关闭与仅诊断
  - 分系统影响：平面关联、几何与运行时
  - 依赖：2.1
  - 估时：4 小时

- [ ] 2.3 在原始平面行上实现单位对照和 DALIO 投影
  - 文件：`src/yh_livo/include/saif.h`、`src/yh_livo/src/frontend/saif.cpp`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/include/voxel_map.h`、`src/yh_livo/tests/corridor_projection_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/cmake/Tests.cmake`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。对照手算及稠密解检查转平移交叉、残差重基、方向与后验。对比单位投影与硬投影，重复降权和只改右端均须失败。
  - 覆盖 scenario：端面恢复与迭代重试 / 弱向抑制与强向保留 / 噪声传播与多次线性化
  - 分系统影响：激光信息与联合求解
  - 依赖：2.2
  - 估时：5 小时

- [ ] 2.4 验证联合求解、直接视觉保留和失败回退
  - 文件：`src/yh_livo/src/frontend/saif.cpp`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/tests/corridor_projection_test.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'` 和 `./test.sh -R '^replay_runtime_test$'`。交叉先验与独立先验分别比较，分别测试合法引导、全投影无观测、数值失败有无回退及过期版本。核对视觉信息、预测协方差、提交次数、历史和临时与永久地图。
  - 覆盖 scenario：弱向抑制与强向保留 / 噪声传播与多次线性化 / 视觉互补与无效回退 / 状态发布和地图一致
  - 分系统影响：联合估计、传播与提交
  - 依赖：2.3
  - 估时：3 小时

## 3. 跨关键帧视觉和一次提交

- [ ] 3.1 隔离补充订阅并实现辅助点整数时间切分
  - 文件：`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/include/recovery_inputs.h`、`src/yh_livo/include/preprocess.h`、`src/yh_livo/src/frontend/preprocess.cpp`、`src/yh_livo/include/IMU_Processing.h`、`src/yh_livo/src/frontend/IMU_Processing.cpp`、`src/yh_livo/include/corridor_suppression.h`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^replay_runtime_test$'`。关闭旧模式，从预处理、切分、同步排序直至真实 IMU 去畸变核对 epoch 边界 ±1 ns 和 157 ns，验证来源、左界整组、无点转移和版本。注入队列溢出、补充迟到、主相机失联、IMU 撤销与重启，核对回滚、指针解绑及主时钟。
  - 覆盖 scenario：整纳秒归属与无副作用 / 补充帧迟到与连续段中断 / 缺省关闭与仅诊断
  - 分系统影响：传感器输入与连续性
  - 依赖：2.4
  - 估时：4 小时

- [ ] 3.2 实现关键帧度量重投影、连续跟踪和来源排除
  - 文件：`src/yh_livo/include/recovery_visual.h`、`src/yh_livo/src/frontend/recovery_visual.cpp`、`src/yh_livo/src/frontend/sa_vio.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/tests/corridor_visual_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`src/yh_livo/cmake/Tests.cmake`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。合成双向位移、纯转、静止、间隔小的中间图和端点视差。分别验证深度噪声、坏轨剔除、同源互斥及直接法失效但独立纹理可用。
  - 覆盖 scenario：有尺度的纵向位移 / 同源排除与坏匹配 / 整纳秒归属与无副作用
  - 分系统影响：视觉与激光深度
  - 依赖：3.1
  - 估时：5 小时

- [ ] 3.3 接入带历史交叉协方差的视觉因子
  - 文件：`src/yh_livo/src/frontend/recovery_window.cpp`、`src/yh_livo/include/recovery_window.h`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/tests/corridor_visual_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^estimation_result_test$'`。对比保留全部相关项的显式稠密解，增减中间图且固定端点不能增信。验证同版本 F 连乘、来源单次消费、预算和失败回滚。连续单弱轴并关闭直接法贡献超过 2 s，核对临时参考续接及过期无参考时回退。
  - 覆盖 scenario：视觉互补与无效回退 / 有尺度的纵向位移 / 同源排除与坏匹配 / 跨帧相关与预算
  - 分系统影响：跨帧窗口与状态更新
  - 依赖：3.2
  - 估时：5 小时

- [ ] 3.4 统一正式提交、地图准入与首发证据
  - 文件：`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperRecovery.cpp`、`src/yh_livo/src/mapper/LIVMapperLoop.cpp`、`src/yh_livo/include/corridor_suppression.h`、`src/yh_livo/tests/replay_runtime_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^replay_runtime_test$'`。实际订阅首帧引导至首个成功更新，核对临时种子退出、协方差顺序、TF 时间与位姿、注册标记点。单轴缺秩超过 2 s 后给出端面，核对基础秩、门权、恢复确认、直接法参考及受限帧不补写。确保影子无副作用、状态重置且未来输入不得改变前缀。
  - 覆盖 scenario：补充帧迟到与连续段中断 / 跨帧相关与预算 / 缺省关闭与仅诊断 / 状态发布和地图一致 / 冻结与前缀隔离
  - 分系统影响：地图、发布与观测记录
  - 依赖：3.3
  - 估时：3 小时

## 4. 复核与实包验收

- [ ] 4.1 实现单变量归因和独立复算规则
  - 文件：`scripts/hawkins_suppression.py`、`scripts/test_hawkins_suppression.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`/usr/bin/python3 -B scripts/test_hawkins_suppression.py -v` 和 `./test.sh -R '^hawkins_scoring_test$'`。留出面轴向对照与缺证、缺组、删帧、局部恶化、相同输出、无轨迹、时延缺证和等号边界均须按设计给出独立判定。保留旧评分程序和历史清单。
  - 覆盖 scenario：冻结与前缀隔离 / 区分判向抑制和补偿收益 / 实时首发与独立复算
  - 分系统影响：隔离评分与对照
  - 依赖：3.4
  - 估时：3 小时

- [ ] 4.2 构建、回归并核查四路真实前缀
  - 文件：`scripts/hawkins_suppression.py`、`scripts/test_hawkins_suppression.py`、`src/yh_livo/tests/replay_runtime_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./build.sh -DCATKIN_ENABLE_TESTING=ON && ./test.sh`，再执行 `freeze --group B` 和 `prefix`。核对显式关闭短测及四路后缀替换，至少 50 个完整事件同源，篡改对照必须失败。
  - 覆盖 scenario：校正与帧身份守恒 / 整纳秒归属与无副作用 / 补充帧迟到与连续段中断 / 缺省关闭与仅诊断 / 状态发布和地图一致 / 冻结与前缀隔离
  - 分系统影响：系统级集成与时间身份
  - 依赖：4.1
  - 估时：3 小时

- [ ] 4.3 完成各组实包回放并封存全量报告
  - 文件：`scripts/hawkins_suppression.py`、`scripts/test_hawkins_suppression.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：执行 `matrix` 和 `verify --group V24` 两次独立复算，复用两份 P0，核对共 14 份完整记录、全部分母、贡献、积压及禁用判定。临时副本删一条实收记录必须拒绝。未达标时保存负结果。
  - 覆盖 scenario：先验不改变几何分类 / 端面恢复与迭代重试 / 弱向抑制与强向保留 / 视觉互补与无效回退 / 有尺度的纵向位移 / 同源排除与坏匹配 / 跨帧相关与预算 / 缺省关闭与仅诊断 / 状态发布和地图一致 / 冻结与前缀隔离 / 区分判向抑制和补偿收益 / 实时首发与独立复算
  - 分系统影响：全链路验收与复现
  - 依赖：4.2
  - 估时：4 小时
