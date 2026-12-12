# 实施任务

以[设计与实验矩阵](design.md)和[场景账本](proposal.md#scenariotest-覆盖账本)为准。19 项工程任务均已执行，详见[最终验证](verification.md)与[收尾复审](reviews/20261212-225336-closing.md)。[最终实测](../../../../validation/hawkins_v2/degenerate_report.md)和[首批实测](../../../../validation/hawkins_v2/degenerate_report_165201.md)均未通过性能验收。所有复跑使用新目录。每项先运行对应反例，再实现和回归。不得将发布后诊断、参考轨迹或回程观测用于去程估计与选参。

**关键链**　1.1 → 1.2 → 2.1 → 2.2 → 2.3 → 2.4 → 2.5 → 2.6 → 3.1 → 3.2 → 3.3 → 3.4 → 3.5 → 3.6 → 3.7 → 4.1 → 4.2 → 4.3 → 5.1。因共用同一构建树、运行机器及封存流程，按资源约束串行推进，合计 66 工时，链末 project buffer 为 66 × 35% = 23.1 工时，无并行支流。估时用于排程。每个关键链检查点记录变更、调用方、测试命中和退出码。

**验证命令约定**　从工作区根目录执行。C++ 改动先运行 `./build.sh --make-args -j3 -l6`，在 ROS 环境加载工作区后测试。下文 `T 名称…` 表示逐名在 `build/sa_livo` 运行 `ctest -V --output-on-failure -R '^名称$'`，逐个确认命中 1 个目标且实际执行账本中的具名用例，零匹配和跳过均失败。新增 C++ 函数注册到对应主程序，`offline_contract.h` 注册到 `loop_pipeline_test.cpp`。`P` 表示运行 `/usr/bin/python3 -B validation/hawkins_v2/test_score_runs.py -v`，确认命中新用例。所有测试保留正例、反例、边界和可区分的失败原因。脚本入口、配置及下方复跑命令由本变更实现。

## 1. 输入隔离与实验编排

- [x] 1.1 锁定输入和旧批次，对照历史摘要并拒绝越界路径
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-163431-current-change.md)。
  - 文件：`validation/hawkins_v2/degenerate_contract.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。逐项校验 29 条摘要和两个 seal，隐藏无权输入后以独立进程加载去程。异常别名、缺项、越界和非空目的地均在创建输出前失败。
  - 覆盖 scenario：真值隔离与旧批次兼容
  - 分系统影响：验证、数据边界
  - 依赖：无
  - 估时：2 工时

- [x] 1.2 增加版本化计划和启动检查，验证单变量与旧绑定隔离
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-163439-current-change.md)。
  - 文件：`validation/hawkins_v2/run_degenerate.py`、`validation/hawkins_v2/degenerate_contract.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。验证计划含 8 个离线求解组、两图共 36 个定位试次与固定资源，篡改单项即退出 2。用已有基线重放旧绑定单测。
  - 覆盖 scenario：预先固定实验变量
  - 分系统影响：实验编排、运行参数
  - 依赖：1.1
  - 估时：3 工时

## 2. P0 去程离线联合建图

- [x] 2.1 恢复初始化惯性样本和标度，核对传播解析解与预积分协方差
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-163440-current-change.md)。
  - 文件：`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/tools/offline_mapping.cpp`、`src/sa_livo/src/offline_recording.cpp`、`src/sa_livo/src/offline_mapping.cpp`、`src/sa_livo/src/offline_factors.cpp`、`src/sa_livo/tests/loop_pipeline_test.cpp`、`src/sa_livo/tests/offline_contract.h`
  - 风险：high
  - 验证：`T loop_pipeline_test`。覆盖非单位标度、缺样、重复先验和时间断口，核对旋转 ≤1e-5 rad、位置 ≤1e-4 m 与对称半正定协方差。旧命令仍识别原清单。
  - 覆盖 scenario：非单位标度与非零偏置 / 缺少初始化依据或时间断口
  - 分系统影响：前端记录、离线求解
  - 依赖：1.2
  - 估时：4 工时

- [x] 2.2 实现关联冻结与 C1f、C2、C3v、C3n 对照，逐组核对来源
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-163441-current-change.md)。
  - 文件：`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/src/offline_association.cpp`、`src/sa_livo/src/offline_factors.cpp`、`src/sa_livo/tests/loop_pipeline_test.cpp`、`src/sa_livo/tests/offline_contract.h`
  - 风险：high
  - 验证：`T loop_pipeline_test`。分别验证四个固定关联组按共同常值展开两类偏置初值后摘要一致、全量组保持 B 逐帧初值，比对共同约束 ID，分别断言共享偏置、零视觉、保留距离而移除法向旋转，禁止因重新关联改变其他观测。
  - 覆盖 scenario：偏置与两类观测分开消融
  - 分系统影响：离线关联、惯性与视觉约束
  - 依赖：2.1
  - 估时：3 工时

- [x] 2.3 消去地标并限制联合弱方向的累计校正，以秩亏和转弯夹具验证
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164508-current-change.md)。
  - 文件：`src/sa_livo/src/offline_factors.cpp`、`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/src/offline_association.cpp`、`src/sa_livo/tests/loop_pipeline_test.cpp`、`src/sa_livo/tests/offline_contract.h`
  - 风险：high
  - 验证：`T loop_pipeline_test`。已知零空间的投影误差与累计位移在夹具容差内，改变单位和整体坐标后同一物理方向判定不变。新增支撑释放对应自由度，真实转弯和坡度未被抹平。
  - 覆盖 scenario：单独平移可观但航向偏置耦合 / 转弯带来新支撑
  - 分系统影响：离线求解
  - 依赖：2.2
  - 估时：5 工时

- [x] 2.4 增加有限结构跨窗口复核，以重复墙面反例验证拒绝与拆分
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164509-current-change.md)。
  - 文件：`src/sa_livo/src/offline_association.cpp`、`src/sa_livo/include/offline_mapping.h`、`src/sa_livo/tests/loop_pipeline_test.cpp`、`src/sa_livo/tests/offline_contract.h`
  - 风险：high
  - 验证：`T loop_pipeline_test`。同一结构形成超过 4 s 的独立支撑，分叉和重复墙面不合并。重复点不增信，去掉长关联仍能完成零回环对照。
  - 覆盖 scenario：相同结构和外观相似的重复墙面
  - 分系统影响：几何和视觉关联
  - 依赖：2.3
  - 估时：4 工时

- [x] 2.5 统一重建、留出校验和版本化冻结，独立复载并注入中断
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164510-current-change.md)。
  - 文件：`src/sa_livo/src/offline_export.cpp`、`src/sa_livo/src/offline_mapping.cpp`、`src/sa_livo/include/offline_export.h`、`src/sa_livo/tools/offline_mapping.cpp`、`src/sa_livo/tests/loop_map_export_test.cpp`
  - 风险：high
  - 验证：`T loop_map_export_test`。逐点坐标误差 ≤1e-4 m，独立进程 --verify 成功。逐组核验去程 43,494 条留出回波身份、与训练集合空交集和跨扫描检验。留出污染、断连、中断和篡改不能产生可选新图，旧资产摘要不变。
  - 覆盖 scenario：校正失败和冻结地图复载
  - 分系统影响：求解、地图导出
  - 依赖：2.4
  - 估时：3 工时

- [x] 2.6 实现去程实验和分段评分，在已封存 B 与 C 上验证退化判定
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164511-current-change.md)。
  - 文件：`validation/hawkins_v2/run_degenerate.py`、`validation/hawkins_v2/score_degenerate.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。历史输入复算到三位小数为 1.514 与 1.704 m，首尾为 9.683 与 16.549 m，综合改善为否。构造其余门槛均通过、30 s 相对 RMSE 恶化但 P95 下降及相反方向的对照，平移和旋转分别测试，前者拒绝、后者通过。缺帧、换初值及仅短时改善均不能通过。
  - 覆盖 scenario：分段改善与整体恶化
  - 分系统影响：建图、盲评
  - 依赖：2.5
  - 估时：3 工时

## 3. P0 固定地图重定位

- [x] 3.1 导出去程可见性证据并在加载时验证地图与索引绑定
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164826-current-change.md)。
  - 文件：`src/sa_livo/tools/build_map_index.cpp`、`src/sa_livo/src/localization_map.cpp`、`src/sa_livo/include/localization.h`、`src/sa_livo/src/localization_index.h`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/relocalization_pipeline_test.cpp`
  - 风险：high
  - 验证：`T relocalization_pipeline_test`。独立调用索引工具及加载器，核对多视角来源、自由空间终止和未知区。错图、错轨迹、改字节均拒绝。旧地图单独加载和 v1 原摘要不变。
  - 覆盖 scenario：附属证据错配或缺失 / 射线遮挡与重复视角
  - 分系统影响：地图、定位加载
  - 依赖：2.6
  - 估时：4 工时

- [x] 3.2 在降采样前分流独立回波，核对源 ID 和真实时钟
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164827-current-change.md)。
  - 文件：`src/sa_livo/include/preprocess.h`、`src/sa_livo/src/preprocess.cpp`、`src/sa_livo/include/LIVMapper.h`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/include/localization.h`、`src/sa_livo/src/hypothesis_manager.cpp`、`src/sa_livo/tests/localization_runtime_test.cpp`
  - 风险：high
  - 验证：`T localization_runtime_test`。原扫描字节、点序和时间与分流结果逐点对应，拟合与验证集合交集为空，原查询不变。注入惯性缺口后跨段支持为零。
  - 覆盖 scenario：近远场来源与采样时间
  - 分系统影响：传感器入口、定位
  - 依赖：3.1
  - 估时：4 工时

- [x] 3.3 保留多位置和相反朝向的候选，验证单簇也走独立复核
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164828-current-change.md)。
  - 文件：`src/sa_livo/src/kiss_relocalizer.cpp`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/include/localization.h`、`src/sa_livo/include/ncd_search_trace.h`、`src/sa_livo/tests/ncd_search_trace_test.cpp`、`src/sa_livo/tests/relocalization_lifecycle_test.cpp`
  - 风险：high
  - 验证：`T ncd_search_trace_test relocalization_lifecycle_test`。交换工作顺序结果相同，异地与同地反向均可见。截断、单簇缺证和取消均无恢复。重放第 6 号历史查询仅诊断各阶段淘汰，不加入主评分。
  - 覆盖 scenario：同地反向与异地重复结构 / 高重叠单簇仍待验证
  - 分系统影响：全图搜索、状态机
  - 依赖：3.2
  - 估时：4 工时

- [x] 3.4 按距离、方位和视角累计独立几何证据，验证对称结构拒绝
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164829-current-change.md)。
  - 文件：`src/sa_livo/src/hypothesis_manager.cpp`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/include/localization.h`、`src/sa_livo/tests/relocalization_pipeline_test.cpp`
  - 风险：high
  - 验证：`T relocalization_pipeline_test`。用同一候选集切换留出远场，对非对称结构选出真解，对称与未知不提交。近场重复采样和重复视角不改变有效分母。
  - 覆盖 scenario：近场相似而远处结构不同
  - 分系统影响：候选验证、局部运动
  - 依赖：3.3
  - 估时：4 工时

- [x] 3.5 接入多视角地标与独立视觉复核，检验未知和反证
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164830-current-change.md)。
  - 文件：`src/sa_livo/src/hypothesis_manager.cpp`、`src/sa_livo/include/localization.h`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/tests/relocalization_pipeline_test.cpp`
  - 风险：high
  - 验证：`T relocalization_pipeline_test`。缺图不能淘汰真实候选，充分几何可独立通过，可靠矛盾阻止提交，未来图像和重置前图像的票数为零。
  - 覆盖 scenario：视觉缺证和可靠矛盾
  - 分系统影响：视觉、候选验证
  - 依赖：3.4
  - 估时：3 工时

- [x] 3.6 把候选比较移出传感器处理路径，用慢任务验证有界调度与取消
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164929-current-change.md)。
  - 文件：`src/sa_livo/include/localization.h`、`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/hypothesis_manager.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/CMakeLists.txt`、`src/sa_livo/tests/localization_runtime_test.cpp`、`src/sa_livo/tests/relocalization_lifecycle_test.cpp`
  - 风险：high
  - 验证：`T localization_runtime_test relocalization_lifecycle_test`。阻塞比较线程直至收到超过队列容量的传感器流，本地进度持续增长，计算任务至多一运行一等待，输入无溢出。重置、超时、销毁后无旧结果写入。
  - 覆盖 scenario：慢复核和计算积压 / 取消重启与晚到结果
  - 分系统影响：异步工作、传感器时序
  - 依赖：3.5
  - 估时：5 工时

- [x] 3.7 实现两帧独立复核和当前边界提交，检查过期与重复恢复
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164930-current-change.md)。
  - 文件：`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/include/localization_state.h`、`src/sa_livo/include/localization.h`、`src/sa_livo/tests/relocalization_lifecycle_test.cpp`
  - 风险：high
  - 验证：`T relocalization_lifecycle_test`。重复或消歧用帧不得推进计数。两新帧及共同锚点都合格才出现一次恢复。异步延迟超限、位移超限、版本改变均拒绝。
  - 覆盖 scenario：消歧后重新计两帧
  - 分系统影响：状态机、惯性恢复
  - 依赖：3.6
  - 估时：3 工时

## 4. P1 整圈跟踪与评分

- [x] 4.1 独立开启整圈判断，按原始扫描验证低支持、计时与撤销
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164931-current-change.md)。
  - 文件：`src/sa_livo/src/localization_manager.cpp`、`src/sa_livo/src/LIVMapperLocalization.cpp`、`src/sa_livo/src/LIVMapper.cpp`、`src/sa_livo/src/localization_map.cpp`、`src/sa_livo/launch/localization.launch`、`src/sa_livo/include/localization.h`、`src/sa_livo/tests/tracking_quality_test.cpp`、`src/sa_livo/tests/localization_runtime_test.cpp`
  - 风险：high
  - 验证：`T tracking_quality_test localization_runtime_test`。断言 49/696 扇区与整圈分开，0.4889 s 不恢复、0.5 s 可恢复，初始恢复同时满足 10 帧和 1 s。旧配置重启不继承开关，严重失效立即停发所有受保护输出。
  - 覆盖 scenario：短扇区误降级与恢复临界 / 旧搜索独立开启完整扫描
  - 分系统影响：跟踪、启动与发布
  - 依赖：3.7
  - 估时：3 工时

- [x] 4.2 实现独立冷启动与参数审计，逐图核对试次和缺失原因
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164932-current-change.md)。
  - 文件：`validation/hawkins_v2/run_degenerate.py`、`validation/hawkins_v2/degenerate_contract.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。对每行执行参数解析，断言 C 有 28 次、C5 有 8 次且 L1 只开整圈。错绑资产、实际参数漂移或错起点被拒绝。模拟新图失败后逐条保留 8 个缺失项。
  - 覆盖 scenario：同图试次与跨图试次
  - 分系统影响：实验编排、定位采集
  - 依赖：4.1
  - 估时：3 工时

- [x] 4.3 实现全局评分、固定尾窗和独立封存复算，验证临界值与改动检测
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-164933-current-change.md)。
  - 文件：`validation/hawkins_v2/score_degenerate.py`、`validation/hawkins_v2/run_degenerate.py`、`validation/hawkins_v2/degenerate_contract.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。用合成进度和历史事件核对边界等号、一次越界、整段拒发、积压截尾和 239 s 尾窗。校验原始启动记录与任务前缀，任一证据被删改均拒绝复算。
  - 覆盖 scenario：错误发布与末尾积压 / 独立复算与证据篡改
  - 分系统影响：验证、报告
  - 依赖：4.2
  - 估时：3 工时

## 5. 最终配对实测

- [x] 5.1 在最终构建上执行完整配对实验、独立复算与默认配置回归
  - 检查记录见 [系统审计](../../../.td-state/audits/20261212-224845-current-change.md)。
  - 修复前证据见 [首轮审计](../../../.td-state/audits/20261212-173158-current-change.md)。
  - 文件：`validation/hawkins_v2/run_degenerate.py`、`validation/hawkins_v2/score_degenerate.py`、`validation/hawkins_v2/README.md`、`validation/hawkins_v2/test_score_runs.py`
  - 风险：high
  - 验证：`P`。执行下方验收流程，所有计划槽位有证据或明确失败。校验每组实际文件、摘要、退出码和逐项结论。构建与测试需全绿，性能退出 1 时按实际失败逐项报告，证据无效须修复后新建批次。
  - 覆盖 scenario：独立复算与证据篡改
  - 分系统影响：全系统
  - 依赖：4.3
  - 估时：3 工时

## 验收流程与复跑入口

以下为任务 5.1 使用的命令。`plan` 创建独占批次根，后续阶段各自只创建新的子目录。`mapping` 和 `localization` 运行并封存原始证据，`score` 独立评分，`audit` 在独立进程只读复算。每阶段记录状态和摘要。若算法失败仍继续已具备输入的对照，失败的地图不进入定位。若输入或封存错误，停止受影响的消费路径，保留失败目录。

```bash
source /opt/ros/noetic/setup.bash
./build.sh --make-args -j3 -l6
source devel/setup.bash
export LD_LIBRARY_PATH="$PWD/.deps/install/lib:$LD_LIBRARY_PATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_HOME="$PWD/.ros"
export PYTHONPATH="$PWD/scripts:$PYTHONPATH"
v=validation/hawkins_v2
r=openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization
sha256sum -c "$r/baseline.sha256"
(cd build/sa_livo && ctest -j2 -V --output-on-failure)
/usr/bin/python3 -B "$v/test_score_runs.py" -v
/usr/bin/python3 -B "$v/test_online_probe.py" -v
run="$PWD/validation/hawkins_degenerate_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 -B "$v/run_degenerate.py" plan --lock "$r/baseline.sha256" --out "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" mapping --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" localization --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" score --run "$run"
/usr/bin/python3 -B "$v/run_degenerate.py" audit --run "$run"
```

每条命令须独立检查退出码。前置构建、摘要、测试或计划失败时不得运行正式批次。采集和评分退出 1 表示实测失败，2 表示证据无效。保留各自原始退出码，任何后续成功都不能覆盖前项失败。各组封存实际命令、配置、程序和库身份、传感器计数、地图与索引、调度记录、状态、事件、公开位姿、资源与拒绝原因。评分单列参考轨迹摘要。独立复算核对完整证据、关键文件篡改反例和结果可复现性。

**报告要求**　按图和起点逐次列出全局判定、首次错误、最长连续正确跟踪、尾窗、积压与拒绝原因。说明是否抵达验收目标、哪一部分仍缺证、独立复算结果及默认配置是否保持。先前变更的归档先后关系见设计，不纳入实施任务。

### 收尾修正的检查点

任务 1.2、3.5、4.1、5.1 再次复核。首轮审查的 1 项 critical 和 2 项 warning 以及修正见[实施设计](design.md#收尾审查后的修正)。定向反例见 [C++ 失败](../../../../validation/degenerate_evidence/closing-red.log)、[C++ 通过](../../../../validation/degenerate_evidence/closing-green.log)、[归档检查失败](../../../../validation/degenerate_evidence/closing-lock-red.log)和[归档检查通过](../../../../validation/degenerate_evidence/closing-lock-green.log)。

独立预审原文如下。

三项修正预审通过，未发现阻塞新批次启动的问题。

- 视觉冲突在同次尝试内持续生效。重叠与不重叠两个窗口场景均拒绝 B，新尝试用相同几何证据可接受 B。
- 首次启动可以创建日志目录，重复启动会拒绝覆盖已有文件。
- 两把锁同时归档的只读模拟保留原清单键和摘要，分别修改任一锁均可检测到摘要变化。

已核对红绿日志，`closing-green.log` 中两项 CTest 均通过，`closing-lock-green.log` 中 35 项 Python 测试均通过。本次仅复核修正，最终收尾结论待新批次和 6.1、6.2 验证完成。
