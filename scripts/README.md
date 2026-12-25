# 脚本入口

从工作区根目录运行。先按[构建说明](../README.md)加载 ROS 环境。Python 命令使用 `/usr/bin/python3`，便于导入 Noetic 提供的模块。

| 任务 | 入口和参数 |
| --- | --- |
| 构建和测试 | [./build.sh](../build.sh) 调用 [build_ros1.sh](build_ros1.sh)，[./test.sh](../test.sh) 调用 CTest |
| M2DGR gate_01 | [雷达时间换算](prepare_m2dgr_gate.py) · [位置误差评测](evaluate_m2dgr_gate.py) · [复测命令](../docs/experiments/m2dgr-gate/README.md) |
| NTNU 隧道 | [Ouster 解码与同步](prepare_ntnu_tunnel.py) · [回放命令](../docs/experiments/ntnu-tunnel/README.md) |
| Hawkins 在线建图 | [传感器回放](replay_corridor_online.py) · [地图评测](evaluate_corridor_map.py) · [实验说明](../docs/experiments/hawkins-online-mapping.md) |
| Hilti 退化对照 | [run_hilti_frontend.sh](run_hilti_frontend.sh) 支持 `livo recommended robust`，用 `OUTPUT_DIR` 指定新目录 |
| Hilti 结果分析 | [evaluate_hilti_frontend.py](evaluate_hilti_frontend.py) 检查单组轨迹，[compare_hilti_degeneracy.py](compare_hilti_degeneracy.py) 以第一组为基准对比退化区间 |
| Batch-LIO 前端对照 | [benchmark_batch_frontend.py](benchmark_batch_frontend.py) 支持 `hilti`、`easy`、`medium`，按配置串行回放，也可以用 `--score-only` 复算[已有结果](../validation/batch_frontend_20261223/README.md) |
| NCD 直接回放 | [ncd/run_ncd_direct.sh](ncd/run_ncd_direct.sh) 支持 `easy`、`medium` 或 `both`，可指定 `--output`、`--camera`、`--eval`、`--loop` |
| NCD 地图与定位 | [导出 PCD](ncd/gen_ncd_pcd_serial.sh) · [定位回放](ncd/run_ncd_localization.py) · [轨迹评分](ncd/eval_ncd_ape.py) |
| NCD 正式验收 | [evaluate_ncd.py](evaluate_ncd.py) 按 `prepare`、`mapping`、`localize`、`score` 四步执行，详见[验收方案](../docs/experiments/ncd-protocol.md) |
| 回环与定位用例 | [validate_loop_localization.py](validate_loop_localization.py) 按 [cases.json](../validation/loop_localization/cases.json) 执行，支持 `--level`、`--case` 和 `--output` |

## 研究脚本

- [research_ncd.py](research_ncd.py) 负责运动重定位与图边消融。[accuracy_ncd.py](accuracy_ncd.py)、[motion_ncd_study.py](motion_ncd_study.py) 和 [score_accuracy_ncd.py](score_accuracy_ncd.py) 用于地图精度与运动对照。
- [ncd_stage2_capture.py](ncd_stage2_capture.py)、[run_ncd_motion_matrix.py](run_ncd_motion_matrix.py) 和 [score_ncd_stage2.py](score_ncd_stage2.py) 用于组合实验。操作顺序和输入清单见[复跑步骤](../docs/experiments/ncd-protocol.md)。
- `ncd_common.py`、`ncd_easy.py`、`ncd_medium.py` 和 `ncd_replay.py` 也被历史验证脚本导入。保留这些模块及研究脚本的原有路径，便于按既有命令复现。

原先混在数据目录内的四个工具集中在 [ncd/](ncd/)。旧的 `data/ncd/` 和 `dataset/ncd/` 通过相对链接调用同一份实现。原始 bag 和真值仍放在数据目录。
