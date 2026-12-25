# 实施任务

所有路径均相对于仓库根目录。先运行 1.1 和 1.2，封存当前工作区的可执行程序和首发记录，再修改生产代码。现有未提交文件应一同保留。每项新增行为先注册[覆盖账本](scenario-test-map.md)中的失败用例，再实现、运行并记录证据。C++ 测试函数必须由原测试入口实际调用。

**关键链**　1.1 → 1.2 → 2.1 → 2.2 → 2.3 → 3.1 → 3.2 → 4.1 → 4.2 → 4.3 → 4.4 → 5.2 → 5.3，按单条依赖链估计 49 小时。**project buffer** 按大型项目 50% 计 24.5 小时，留给跨模块集成、复核和失败重跑。评分支线 1.3 → 5.1 估计 7 小时，另留 3.5 小时汇入缓冲。时间为工作量估算，不承诺交付日期。

1.3 可与 2.1 起的前端工作分开进行，5.1 还需要 2.2 的来源记录。共享文档按章节顺序合并。涉及同一求解或测试文件的工作串行。跨组试验由同一调度端执行，禁止共用非空运行目录。

终端命令以仓库根目录为起点。C++ 变动先运行 `./build.sh -DCATKIN_ENABLE_TESTING=ON`。测试命令须返回成功且实际执行指定测试，零匹配算缺证。实包任务使用新入口 `/usr/bin/python3 -B scripts/hawkins_recovery.py` 的 `freeze`、`capture`、`matrix` 和 `verify` 子命令，按设计逐阶段实现并将完整参数记录在 `docs/experiments/hawkins.md`。实验完整性核验与性能门槛分别返回结果，未达标不能改写为通过。

## 验证记录

各项命令、负例及复算证据见[实施与验证记录](implementation-log.md)。5.1 的端墙诊断缺证，5.2 和 5.3 的性能结论为未达到目标。勾选仅表示实施与核查动作已执行。

## 已知问题

- 任务 1.2 的两次主话题 B0 已复验，各收到 2,756 个位姿。历史原始文件和修正话题均不能代替这两次采集。如果覆盖不符，保存输入和发布审计，隔离触发差异，不得靠删改数据放行。
- 任务 5.1 的端墙对照存在多线有效配对不足的风险。逐段记录支撑线数和诊断是否可用。缺证时继续正式精度评分，但不推荐默认启用。

## 1. 冻结输入与首发基线

- [x] 1.1 冻结工作区、校正包与原参数，验证禁用真值时的启动及篡改拒绝
  - 文件：`scripts/hawkins_recovery.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(hawkins_scoring_test)$'`。对清单逐项替换并尝试复用非空目录，断言拒绝且旧文件不变。记录源码、未跟踪依赖、参数和二进制摘要。
  - 覆盖 scenario：冻结输入与禁止泄漏
  - 分系统影响：输入与评估
  - 依赖：无
  - 估时：3 小时

- [x] 1.2 实现同机首发采集和时间核验，录制两次实施前 B0 并核对发布身份
  - 文件：`scripts/hawkins_recovery.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(hawkins_scoring_test)$'`。启动独立订阅后才送数据，验证每帧消息与发布摘要，注入漏收、时钟缺失、积压和边界样本。B0 缺证则记录基线问题，禁止补帧。
  - 覆盖 scenario：冻结输入与禁止泄漏 / 全程覆盖及时间身份 / 小数边界与实时积压
  - 分系统影响：ROS 输入、发布与计时
  - 依赖：1.1
  - 估时：4 小时

- [x] 1.3 实现独立复算、长廊指标与分项判定，用伪造的局部恶化对照验证报告
  - 文件：`scripts/hawkins_recovery.py`、`scripts/evaluate_hawkins.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：medium
  - 验证：`./test.sh -R '^(hawkins_scoring_test)$'`。双算法复算误差差值 ≤ 1e−6 m，核对 125 对弦长及未舍入阈值，错组、删帧和短时恶化不可通过推荐判据。
  - 覆盖 scenario：全程覆盖及时间身份 / 小数边界与实时积压 / 全程改善但局部恶化
  - 分系统影响：评分端
  - 依赖：1.2
  - 估时：3 小时

## 2. 观测来源与弱方向选择

- [x] 2.1 接入默认关闭的配置与隔离诊断，回放确认旧路径等价
  - 文件：`src/yh_livo/include/LIVMapper.h`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperLoop.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(replay_runtime_test)$'`。比较缺省、关闭和影子的位姿、协方差、时间与准入，非法输入在首帧前失败，验证旧模式。
  - 覆盖 scenario：默认关闭和仅诊断等价 / 配置错误与模式隔离
  - 分系统影响：装配、建图与发布
  - 依赖：1.2
  - 估时：3 小时

- [x] 2.2 沿点云处理链保留原始来源并建立事件观测清单，用重复样本验证唯一消费
  - 文件：`src/yh_livo/include/preprocess.h`、`src/yh_livo/src/frontend/preprocess.cpp`、`src/yh_livo/include/voxel_map.h`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。重复点、抽样相位变化、体素合并和来源缺失均有确定归属，合并后的来源并集与原索引匹配，留出集合无交集。
  - 覆盖 scenario：同源深度与跨帧重复使用 / 标定测距冲突与缺证
  - 分系统影响：点云预处理与激光观测
  - 依赖：2.1
  - 估时：4 小时

- [x] 2.3 实现平移弱方向与边缘增益选择，用几何夹具验证 G 阶段
  - 文件：`src/yh_livo/include/saif.h`、`src/yh_livo/src/frontend/saif.cpp`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。比较理想平面、走廊、正交端面、近重根、复制点和坐标变换，归一化误差 ≤ 1e−6，预算内保留强方向。
  - 覆盖 scenario：平行面与独立端面竞争 / 多弱方向与坐标变换 / 同源深度与跨帧重复使用
  - 分系统影响：激光与方向性融合
  - 依赖：2.2
  - 估时：4 小时

## 3. 平面辅助视觉

- [x] 3.1 实现有限平面求交与相关噪声传播，用解析解验证尺度和雅可比
  - 文件：`src/yh_livo/include/plane_patch_warp.h`、`src/yh_livo/tests/plane_patch_warp_test.cpp`
  - 风险：medium
  - 验证：`./test.sh -R '^(plane_patch_warp_test)$'`。无直接回波时深度误差 < 1e−6 m，中心差分相对误差 ≤ 1e−5，增大平面噪声不能增加权重。
  - 覆盖 scenario：无直接回波的平面纹理
  - 分系统影响：视觉与平面几何
  - 依赖：2.3
  - 估时：3 小时

- [x] 3.2 接入视觉轨迹和同源排除，注入遮挡与重复纹理验证拒绝原因
  - 文件：`src/yh_livo/include/sa_vio.h`、`src/yh_livo/src/frontend/sa_vio.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。逐项验证坏关联贡献为零，合格区域仍使切向扰动减小，全图失效与视觉置零后验一致。
  - 覆盖 scenario：无直接回波的平面纹理 / 错误关联与图像失效 / 同源深度与跨帧重复使用
  - 分系统影响：视觉观测与质量诊断
  - 依赖：3.1
  - 估时：4 小时

## 4. 因果联合估计

- [x] 4.1 传播参考位姿与当前状态的交叉协方差，对照完整联合解和连续性重置
  - 文件：`src/yh_livo/include/IMU_Processing.h`、`src/yh_livo/src/frontend/IMU_Processing.cpp`、`src/yh_livo/include/recovery_window.h`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。覆盖完全相关克隆、转向、静止、中断和淘汰，边缘协方差与小规模完整解相对误差 ≤ 1e−6。
  - 覆盖 scenario：有限窗口保留互补信息 / 一次提交与失败回退
  - 分系统影响：惯性传播与历史状态
  - 依赖：3.2
  - 估时：5 小时

- [x] 4.2 接入 V 阶段联合求解与失败回退，验证重试也只提交一次
  - 文件：`src/yh_livo/include/voxel_map.h`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/include/recovery_window.h`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。固定先进先出窗口，覆盖弱视差、非有限值、传播版本过期和候选上限。回退与原更新等价，失败后下一帧不受污染。
  - 覆盖 scenario：无直接回波的平面纹理 / 错误关联与图像失效 / 同源深度与跨帧重复使用 / 一次提交与失败回退
  - 分系统影响：联合估计与提交
  - 依赖：4.1
  - 估时：5 小时

- [x] 4.3 逐级启用增量检验 I 与按贡献保留 J，验证容量和淘汰顺序
  - 文件：`src/yh_livo/include/recovery_window.h`、`src/yh_livo/src/frontend/voxel_map.cpp`、`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(estimation_result_test)$'`。在相同输入和容量下单独切换增量检验与参考替换规则，验证高贡献项留存、失效清理、冲突拒绝及无二次 IMU 先验。
  - 覆盖 scenario：有限窗口保留互补信息 / 一次提交与失败回退
  - 分系统影响：关键帧与联合估计
  - 依赖：4.2
  - 估时：4 小时

- [x] 4.4 接通提交、窗口和地图准入，用后缀替换和时钟故障验证发布一致性
  - 文件：`src/yh_livo/src/mapper/LIVMapper.cpp`、`src/yh_livo/src/mapper/LIVMapperLoop.cpp`、`src/yh_livo/tests/replay_runtime_test.cpp`、`src/yh_livo/tests/estimation_result_test.cpp`
  - 风险：high
  - 验证：`./test.sh -R '^(replay_runtime_test|estimation_result_test)$'`。检查影子无副作用，替换未来三路消息不改前缀，断流、回退、重启后历史隔离，消息与 TF 及点云一致，受限帧不写入。
  - 覆盖 scenario：默认关闭和仅诊断等价 / 一次提交与失败回退 / 时钟间断和一致发布 / 相同前缀与不同后缀
  - 分系统影响：运行时与地图
  - 依赖：4.3
  - 估时：4 小时

## 5. 独立核查与整体验收

- [x] 5.1 实现标定和留出回波核验，注入错绑验证测距诊断与评分隔离
  - 文件：`scripts/hawkins_geometry_audit.py`、`scripts/test_evaluate_hawkins.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./test.sh -R '^(hawkins_scoring_test)$'`。核对外参方向、相机校正、点时钟及全组回波交集，单线、平面切换、泄漏和覆盖不足分列，正式评分结果不随诊断开关改变。
  - 覆盖 scenario：冻结输入与禁止泄漏 / 标定测距冲突与缺证
  - 分系统影响：独立测距与评估
  - 依赖：1.3、2.2
  - 估时：4 小时

- [x] 5.2 执行全量构建、回归及受控回放，逐组核验输入、覆盖和时间预算
  - 文件：`scripts/hawkins_recovery.py`、`docs/experiments/hawkins.md`
  - 风险：high
  - 验证：`./build.sh -DCATKIN_ENABLE_TESTING=ON && ./test.sh`。每组两次，复用锁定的 B0。验证共 14 份清单、B0/B/S 等价、三路后缀变体与拒绝证据，缺失必须有失败归因且不得发出通过结论。
  - 覆盖 scenario：默认关闭和仅诊断等价 / 时钟间断和一致发布 / 冻结输入与禁止泄漏 / 相同前缀与不同后缀 / 全程覆盖及时间身份 / 小数边界与实时积压 / 全程改善但局部恶化 / 标定测距冲突与缺证
  - 分系统影响：全链路集成
  - 依赖：4.4、5.1
  - 估时：4 小时

- [x] 5.3 封存报告并从原始订阅证据复算，验证失败也能复现
  - 文件：`scripts/hawkins_recovery.py`、`docs/experiments/hawkins.md`
  - 风险：medium
  - 验证：`./test.sh -R '^(hawkins_scoring_test)$'`。对只读批次运行独立复算，检查精度、实时性与推荐结论以及分母、差值、退化原因，删除一条记录应拒绝验收。
  - 覆盖 scenario：全程覆盖及时间身份 / 小数边界与实时积压 / 全程改善但局部恶化 / 标定测距冲突与缺证
  - 分系统影响：结果复核
  - 依赖：5.2
  - 估时：2 小时

## 6.1 覆盖账本独立审计

reviewed-by: subagent

16 个场景、15 个已完成任务、44 条双向对应关系均已核对。11 个 C++ 入口及 5 个 Python 主用例均已注册。[覆盖账本](scenario-test-map.md)注明实包补证、其他测试入口和未模拟的边界。独立复核原文如下。

> reviewed-by: subagent
>
> 只读复核无新增阻塞。独立核对四组封存摘要及参数，显式 `off` 的 107 帧里程计、TF 时间与消息摘要、求解和准入均与 B0-1、B-1、S-1 前缀一致。新增断言覆盖重启后状态清空、十种配置错误定位至参数组，以及单次局部恶化阻止默认推荐。
>
> 限制：显式关闭和真值文件零打开仅验证这 107 帧。`inotify` 记录文件打开事件，未设置读取权限隔离。账本中 1,366 个重叠时刻由 `test_clocks_and_longitudinal_drift` 和实包评分补证，`test_first_publication_identity` 未直接模拟更换发布节点。
