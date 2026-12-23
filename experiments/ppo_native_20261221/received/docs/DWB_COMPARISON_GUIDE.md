# PPO 与 DWB 同条件配对对比手册

## 目的和职责边界

由管理 Isaac Sim/ROS 2 集成环境的同学执行。只比较局部控制器，地图、全局规划器、定位、RTX scan、机器人、目标、障碍事件、mux、velocity gate、watchdog 和 arrival checker 都保持一致。每次只启用一个 controller source。PPO 与 DWB 不能同时发布到执行链。

PPO 候选发布 `/jetbot/policy_proposal`，由现有 mux/gate 决定是否执行。DWB 通过原有 Nav2 controller source 进入相同 mux/gate。两边都不得直连 `/jetbot/cmd_vel`，不得关闭、绕过或调整 safety gate 来提高成功率。

C 的无路判定主要属于全局规划和任务管理。C 可作为系统级安全结束对照，不能把 C 的结果单独解释成 PPO 局部控制优势。A/B 是本手册的主要 controller 对照任务。

## 冻结清单

每个配对块开始前固定并记录：

- 仓库 USD、地图 hash、Isaac Sim/PhysX、机器人资产和质量参数
- PR6 项目 ABC CASE 的具体版本和 hash
- 估计器、scan bridge、TF frame、QoS、仿真速度
- Nav2 global planner、costmap、goal checker、终点控制
- gate/mux/watchdog 参数和 0.40 m radial guard
- DWB 完整参数文件及 hash
- PPO checkpoint SHA、部署代码 manifest、314D contract
- 场景 ID、随机 seed、箱体插入事件、起点/终点和观测缺失条件

不允许在两控制器间改变障碍位置、触发时机、路线、目标、局部/全局 costmap、速度上限、安全门或重置流程。若确需变更，建立新实验组，不能和旧结果合并。

## 配对执行

1. 在 motion disabled 下分别确认 PPO 和 DWB 的 source 选择、scan/odom/path/clock、TF 和安全门状态。
2. 先跑同一个场景 seed 的一对试验。控制器顺序随机或交替，例如第 1 对 PPO→DWB，第 2 对 DWB→PPO，减轻机器热状态和仿真启动顺序影响。
3. 两次均从同一 reset procedure 开始。记录 reset 后位姿误差、资产 hash、动态事件实际出现的仿真时间和位置。
4. 每个控制器试验完整跑到项目定义的终态或安全终止，不因一边提前失败而缩短另一边时限。
5. 先用每个 A/B 子场景 10 对做流程 pilot。若流程稳定，建议至少 20 对/子场景，并覆盖多个预先指定的 event seeds；最终样本数在看结果前固定。
6. 训练和调参期间的试验不算最终对照。冻结 PPO checkpoint 和 DWB 参数后，使用未参与调参的 seed 做最终比较。

## 必录数据

每个 trial 一行，使用 `tools/paired_trials_template.csv`。`scenario_id + seed` 唯一标识一对，controller 为 PPO 或 DWB。终态分类要保留原始语义，例如 `pose_reached`、`nav2_aborted`、`collision`、`clearance_stop`、`timeout`、`operator_abort`。不要把保护停车、超时或 Nav2 abort 合成成功。

建议从 rosbag 与现有 probes 计算并归档：

- 任务成功及失败类别、Nav2 action result、目标 XY/yaw 误差
- 真实障碍触发证据、B 的 `pre_event_crossed`、`post_event_avoided`、`alternate_aisle_crossed`
- 碰撞/contact 原始记录、最近车体到障碍间距、保护停车和 gate rejection
- 轨迹长度、仿真时间、墙钟时间、进度停滞时间、转向变化和速度饱和比例
- `/jetbot/policy_proposal` 或 DWB proposal、mux 输入/输出、gate 输出、实际 cmd_vel
- scan、odom、plan、TF、clock 的 header stamp 和 freshness

距离指标需明确是激光返回距离还是车体 footprint 到障碍物的几何间距。两者不能混称。

## 分析规则

使用：

```bash
python tools/paired_compare.py trials.csv --out comparison
```

工具检查每个 `scenario_id + seed` 是否同时有 PPO、DWB 两行，输出逐对差值和按场景汇总的成功数、碰撞数、失败类别、轨迹和时间差，以及 bootstrap 描述区间。

报告时按 A/B、观测条件、seed 组分别给分子/分母。成功率差用配对试验的百分点差。另报不一致对数，PPO-only successes 和 DWB-only successes。样本小的时候把区间称为描述性不确定范围，不宣称统计显著。最终论文级推断建议对成功终态使用精确 McNemar 检验，对连续指标使用配对 bootstrap 或预先指定的非参数检验，由分析负责人锁定方法。

路径长度和时长不能只对成功试验报告。主表先报成功率、碰撞与安全终止，再报告完成样本中的效率。失败回合的已行驶距离/时间单列，防止提前碰撞造成较短耗时看起来更好。发生碰撞后任务计失败，即使终点距离很小。

## 通过门槛

项目和安全负责人需要事先书面确定门槛。建议最低报告门槛如下：

- A/B 成功率按场景单独列出，PPO 不出现新增碰撞或 safety-gate 退化
- PPO 和 DWB 都使用同一安全门，所有 gate rejection 保留
- B 必须有事件确实发生且替代通道轨迹证据
- C 单独报告原生 planner/action 终态，不能从代理结果代填
- 任何传感器/TF/clock fault、人工接管或测试环境差异都标记无效并保留原始 trial

此手册不给出“PPO 必胜”预设。若 DWB 更安全或成功率更高，应照实报告。
