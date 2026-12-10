# PPO 集成运行手册

先读 [HANDOFF.md](HANDOFF.md)，了解范围、依据和限制。本文件给出逐步运行命令。此交接包不含新训练完成的导航权重。

## 1. 解压与文件校验

在目标 Linux 主机解压后进入包根目录：

```bash
unzip PPO_TEAM_HANDOFF_20261210_CLOUD_FIX.zip
cd PPO_TEAM_HANDOFF_20261210_CLOUD_FIX
python3 tools/verify_package.py
```

训练和真实策略运行要用团队已安装的 Isaac Sim 4.5 环境。不要为该任务安装另一个 Isaac／ROS，也不要改用二维环境。外部 USD 资产由团队现有安装提供。

## 2. 运行 smoke 和 PPO 训练

将实际 Isaac Sim `python.sh` 路径交给入口；此处不假设云端安装目录：

```bash
read -r -p '现有 Isaac Sim 4.5 python.sh 实际路径: ' ISAAC_PYTHON
export ISAAC_PYTHON
bash run_train_native.sh
```

默认 seed=71、4096 个 PhysX PPO 步、rollout=256、完整与缺测回合比例 50%。这些是待评估的实验起点，不是最优超参或效果保证。增加步数可设 `PPO_NATIVE_STEPS=8192`。入口先校验源码、测试、地图／夹具和已有资产，再执行完整与缺测两种真实 Isaac reset smoke；任一步失败即停止。

入口启动前会打印 smoke 和 training 输出路径。只在出现 `SMOKE.json` 后才继续训练。训练结束检查输出里的 `FINAL.json`、`HISTORY.json`、`CONFIG.json`、日志、`contacts.jsonl` 和 reset diagnostics。`best_native_policy.pt` 可能不会产生；如果没有，不能将冻结模型改名当作候选。`last_native_policy.pt` 是最后更新实验权重，也要依据结果审查。

如果要从已有输出目录续训，使用日志打印的真实路径并保留原配置；不要新建目录后添加 `--resume`：

```bash
read -r -p '已有训练输出目录: ' PPO_TRAIN_OUTPUT
"$ISAAC_PYTHON" isaac/train_native_ppo.py --headless --resume \
  --seed 71 --steps 8192 --rollout-steps 256 \
  --complete-probability 0.5 --output "$PPO_TRAIN_OUTPUT"
```

## 3. 固定候选后运行离线 replay

从 `FINAL.json` 取得一个实际候选文件路径及该文件 SHA-256。对 checkpoint 做只读检查；不要用 holdout 反复调参：

```bash
read -r -p 'checkpoint 的实际路径: ' PPO_CHECKPOINT
read -r -p '该 checkpoint 的 SHA256: ' PPO_CANDIDATE_SHA256
replay_parent="$(mktemp -d)"
"$ISAAC_PYTHON" tools/audit_native_replay.py \
  --candidate "$PPO_CHECKPOINT" --sha256 "$PPO_CANDIDATE_SHA256" \
  --output "$replay_parent/candidate_replay"
```

结果比较 train_candidate 与 holdout 的固定输入诊断，不包含环境交互，proposal 非零也不是安全或导航通过证据。

## 4. 运行隔离 ROS transport 检查

使用已能导入 ROS 2、rclpy、Torch、NumPy、tf2_ros 和项目消息类型的实际 Python 可执行文件。该工具会用它启动候选节点和原 mux/gate。采用隔离 ROS domain 52；先确认没有其他仿真或机器人订阅者／执行器处于此域。源 CASE 是交接数据快照，工具不会启动原仿真。

```bash
read -r -p '已配置 ROS 的 Python 可执行文件: ' PPO_PYTHON
export PPO_PYTHON
transport_parent="$(mktemp -d)"
ROS_DOMAIN_ID=52 "$PPO_PYTHON" tools/validate_native_transport_ros.py \
  --deployment "$PWD" --source-case data/native/train_candidate_CASE.json \
  --checkpoint "$PPO_CHECKPOINT" --candidate-sha256 "$PPO_CANDIDATE_SHA256" \
  --python "$PPO_PYTHON" --domain 52 --output "$transport_parent/transport"
```

测试完整输入、断节点、停钟、scan 断流、完全无效 scan、clock 回退、部分 mask 和部分可见扇区近障碍。七种模式都应通过；结果只证明 ROS proposal/mux/gate transport 和故障保护，不证明导航。

## 5. 真实 PPO CASE 验收

从团队现有 CASE 管理器创建专用仿真 CASE，并取得它实际生成的 CASE 路径和 ROS domain。必须配置 `simulation_only=true`、`command_mux=true`、`control_source="ppo"`，使用原 FAST-LIVO/AMCL 估计反馈和 Nav2 全局 plan。确认场景 idle、robot disarmed，再使用候选启动脚本：

```bash
read -r -p '本次生成的 PPO CASE.json 实际路径: ' PPO_CASE
read -r -p '此 CASE 的 ROS_DOMAIN_ID: ' ROS_DOMAIN_ID
export PPO_CASE ROS_DOMAIN_ID PPO_CHECKPOINT PPO_CANDIDATE_SHA256
bash rl/run_native_candidate.sh
```

节点只向 `/jetbot/policy_proposal` 发布；状态文件写在此 CASE 目录。确认 policy、mux、gate 状态和正常退出后，再测试货架通道、A/B 绕行、C 无路停车与恢复，并保存每个场景的最终 gate 命令、接触、到点、估计反馈和失败日志。不要放宽 mux、gate 或 watchdog 来追求非零输出。
