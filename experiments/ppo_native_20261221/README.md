# V67原生PPO候选集成与验收（2026-12-21—23）

这是队友12月21日交付的原始候选及导航侧集成，不是将队友训练环境成绩直接当成原生通过。旧12月10日V2/148D结果独立保留。

## 源码和权重

`received/`保留原始交付源码、说明、SHA256SUMS及其原始换行。checkpoint未放Git，从[Release](https://github.com/qw-ren/isaacsim-jetbot-nav/releases/tag/jetbot-demo-20261223)下载原始`PPO_HANDOFF_20261221.zip`，用仓库恢复器写到`received/model/V67_selected_20000.pt`，再在已有Torch环境运行：

```bash
python experiments/ppo_native_20261221/received/tools/validate_candidate.py
```

权重SHA `45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d`；V67名称、`jetbot.ppo.local_v65.314`契约、314维、5Hz按交付保留。不能仅替换旧节点的checkpoint。`integration/candidate_entry.py`在不改冻结runtime的情况下处理ROS已退出时的清理；兼容原云端deployment布局和本仓库received布局。

## 实际结果

- 隔离ROS七类保护验证通过；不是原生绕障验收。
- 原始候选短程、12月21/23静态纸箱绕行均有Nav2=4结果；最新静态估计误差4.12cm。
- 动态A近距离及提前触发的原始候选出现预测净距保护停车。DWB提前A通过。
- `speed_preview/`为独立的只减速预检变体，保留原动作stamp与原门，动态A曾通过；不能冒称原始策略通过。
- B曾在封路触发前缺测停车；未证明已处理该封路。种子3001原始PPO blind_hold止损，DWB到达。C无当前候选完整通过证明。
- 12月23日DWB静态复验末段失败也保留，不能以12月21日成功记录顶替。

`received/docs/`是原交付时刻的说明，最新验收以本页、[当前状态](../../docs/PROJECT_STATUS_20261223.md)、[覆盖表](../demo_showcase_20261221/materials_showcase/experiment_matrix/EXPERIMENT_COVERAGE.json)为准。

## 配置与运行

`integration/`、`static_comparison/`保留实际实验配置与适配源码；历史绝对路径指向原云副本。`tools/prepare_demo_profile.py`可生成当前仓库entry/checkpoint路径的隔离覆盖配置，再通过现有manage_jetbot.sh运行；不启动第二个控制器或绕过门。没有把候选设为所有旧配置的默认，也没有发布生产稳定性承诺。

完整原始运行、录像和模型交付在Release；Git保留源码、配置、小型结果、图表与清单。模型训练归队友；导航侧提供真实数据、适配和验收，不以改checkpoint/安全条件替代补训。
