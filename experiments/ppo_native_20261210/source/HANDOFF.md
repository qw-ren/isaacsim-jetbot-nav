# PPO 集成交接 | 2026-12-08

**收件人：负责全局导航与 ROS 集成的队友。** 本包包含 PPO 原生缺测适配源码、训练数据、原 Isaac 训练依赖、检查工具和本地证据。团队可在现有 Isaac Sim／ROS 环境按以下顺序推进联调。

## 状态与执行顺序

本地代码和离线检查已完成；**没有新训练权重，也没有新策略的原生 ROS 导航验收结果**。开发本机不含 Isaac Sim／ROS，训练入口不会回退到二维环境。

1. 按本包 `README.md` 在现有 Isaac Sim 4.5 环境运行 `run_train_native.sh`。脚本先验包、测试、场景夹具和已有资产，完成完整／缺测 smoke 后才开始 PPO 训练。
2. 训练后固定 checkpoint 与 SHA，运行 README 中的只读 recorded-context replay。保留 holdout 作独立报告，不用它调参或选 checkpoint。
3. 在隔离 ROS domain 运行 `tools/validate_native_transport_ros.py`，逐项检查候选节点、原 mux／gate、缺测、停钟、断流、近障碍和时间戳。
4. 在管理器新建的实际仿真 CASE 做导航联调：FAST-LIVO/AMCL 估计反馈，Nav2 提供全局 path；测货架通道、A/B 绕行、C 无路停车／恢复、接触和 gate 输出。CASE 路径和 domain 使用当次生成值。

命令、检查标志、状态文件、限制和训练输出说明见包内 `README.md`。新权重在以上步骤完成前均是实验候选。

## 关键依据与契约

- 原始链路是 RTX 仿真传感器 → FAST-LIVO/AMCL → Nav2，**不是实物机器人**。seed1001 train_candidate 有 307 scans／274 个上下文；seed2001 holdout 有 326／298。整 run 隔离，合计 633 扫描、572 个估计反馈上下文。两次记录均由 Nav2 驾驶且以原生 status 6 结束；不是 PPO 成功示范。C 恢复未有通过证据。
- 原完整扇区规则在 572/572 帧输出零。V2 `jetbot.ppo.native_scan_fraction_v2` 保留部分可见扇区最近有效距离，coverage 是有效束比例；0/0 表示未知，从不填成最大距离。训练、回放、候选节点共用编码。
- 训练在已有 PhysX 物理流程上叠加 train run 的实际 return mask，不把导航记录伪装成 PPO 教师标签。它不是原生 RTX 回波训练或 FAST-LIVO/AMCL 验收。
- 当前 CASE 动作约束：v≤0.8 m/s、|w|≤0.6 rad/s、wheelbase 0.2802 m、轮半径 0.1008658983 m；PPO 旧映射轮半径 0.1005 m 保留说明，最终受原 CASE/mux/gate 约束。0.40 m 原始有效回波保护保留。
- 候选发布沿用 `/jetbot/policy_proposal`、`TwistStamped`、`frame_id=chassis`、物理单位及原计算 timestamp；候选节点不发布 `/cmd_vel`。

## 材料清单

`rl/deployment/` 含冻结接口与 V2 编码、连续 mask 和共享策略；`rl/deploy_native_candidate.py` 是新的仿真候选 ROS 节点。`isaac/` 只保留训练所需 PhysX 代码、原来的场景生成依赖、地图、30 个 aisle fixtures、机器人 USD、资产检查器和精确初始 checkpoint。`data/native/` 保存训练／留出 ranges、masks、timestamps、完整对齐上下文和 CASE 快照。`tools/` 与 `tests/` 包含 replay、传输联调、包校验和测试。`isaac_sim/jetbot_fastlivo/` 是隔离传输测试使用的原 mux/gate 副本。`results/` 只保留摘要证据。

不包含 Isaac Sim 安装、外部官方资产、ROS 环境、云凭据、bag 原件、未相关历史报告或新训练权重。原手交接包仍保留在原处；本包的数据对齐上下文可解压后按原 SHA 校验。
