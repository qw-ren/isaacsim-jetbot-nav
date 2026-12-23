# V6.7 PPO 集成交接手册

## 候选身份

- 检查点：`model/V67_selected_20000.pt`
- SHA256：`45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d`
- 来源：V6.7 ABC 长训 40000 步运行中严格选中的 20000 步权重
- 推理契约：`jetbot.ppo.local_v65.314`，314 维输入，5 Hz 推理
- 训练验证范围：独立 CPU PhysX、真值位姿、几何扫描和全图代理
- 部署状态：仿真候选，尚未通过团队原生环境验收

权重和部署代码均按 V6.7 归档原始字节交付。修改 `rl/deployment/` 中的文件会使 checkpoint runtime identity 检查失败。

## 安全拓扑

PPO 节点只向 `/jetbot/policy_proposal` 发布建议。不得重映射成 `/jetbot/cmd_vel` 或绕过 mux、velocity gate、watchdog。PPO、DWB 对照时必须一次只启用一个控制器。先保持 motion disabled 验证输入、TF、路径和 proposal，再由集成负责人按已有团队流程进入受控仿真。

现有节点要求 CASE 明确设置 `simulation_only=true`，启用 `command_mux=true`，并设置 `control_source=ppo`。必须使用团队当前生成并核准的 ABC CASE。不要直接拿历史 CASE 或本地 `project_scenarios/*.json` 充当原生 CASE。

## 预检

在团队 ROS 2 / Isaac Python 环境中，从本目录运行：

```bash
python tools/validate_candidate.py
```

随后先在 motion disabled 环境检查 `/jetbot/scan`、`/jetbot/odom`、`/plan`、`/clock` 和 map→odom→chassis TF。节点会拒绝过期输入、错误 frame、非 1440 全周扫描、无效扫描、地图/速度契约不符，并只发带门控的 proposal。

## 启动节点

先 source 团队已有 ROS 环境，设置正确 `ROS_DOMAIN_ID`，然后使用实际 CASE 路径启动。示例参数：

```bash
python rl/deploy_native_candidate.py \
  --ros-args \
  -p checkpoint:="$(pwd)/model/V67_selected_20000.pt" \
  -p candidate_sha256:=45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d \
  -p case_path:=/ABSOLUTE/PATH/TO/CURRENT_ABC_CASE.json \
  -p scan_topic:=/jetbot/scan \
  -p odom_topic:=/jetbot/odom \
  -p path_topic:=/plan \
  -p clock_topic:=/clock \
  -p proposal_topic:=/jetbot/policy_proposal \
  -p control_hz:=5.0
```

先保持 motion disabled，确认 node 的 `PPO_NATIVE_CANDIDATE_STATUS.json` 中 fault 为空、proposal 数增长、推理频率为 5 Hz。运行必须受团队 gate/mux/watchdog 控制。

## 逐级验收

1. 静态验证 checkpoint SHA、部署代码 runtime identity、模型维度与有限参数。
2. motion disabled 记录一段真实 scan/odom/path/clock，检查 frame、时间戳和观察覆盖。
3. motion disabled 发布 proposal，验证 gate/mux 来源标识、拒绝原因、零速故障动作及 shutdown zero。
4. 小速度、空旷路线冒烟，保持所有 safety thresholds 原值。
5. 以固定 ABC CASE 分别跑 A、B、C。保留真实路线、动态事件、估计反馈和原生终态证据。
6. 完成 PPO 与 DWB 成对对照，协议见 `DWB_COMPARISON_GUIDE.md`。

若任何阶段出现 stale input、TF 错误、proposal 不新鲜、unexpected controller source、gate bypass、碰撞、保护停车或 Nav2 终态不一致，停止该轮并保留日志。不要通过放宽 safety gate 让任务通过。
