> 本页为12月10日旧候选的历史验收，不是当前V67/314D。当前源码、权重获取与结果见[V67集成](../experiments/ppo_native_20261221/README.md)。

# PPO候选云端快速联调验收（2026-12-10）

结论：真实输入链路和故障保护已通过本轮测试，可继续作为固定实验候选联调；**尚未满足完整导航/绕障要求**。A障碍场景未绕过箱子，原安全门正确锁停。补训可继续，当前模型不替换稳定版本。没有新训练、没有修改模型/安全门/watchdog，没有推GitHub或操作电源。

## 固定版本与环境

候选SHA256 `1951372b935e8932083704b964c2d3daedb6b02cef202aacd77a31a8677a13a1`。使用包内V2编码和候选节点；云端现有Isaac4.5、Torch2.5.1cu118、ROS2 Humble。按项目既有nav_env设置可导入tf2_ros，不需要重新安装。隔离副本 `/home/admin/jetbot-warehouse/ppo_candidate_20261210_01`，稳定代码未覆盖；复用既有管理器，supervisor只增加受管理PPO候选子进程。Domain52合成保护测试，Domain51有头原生仿真；无重复仿真或重复控制源。

## 结果

- **隔离ROS transport：7/7通过。** 策略断开、停钟、scan断流、全无效scan、时钟回退、部分缺测、近障碍回波，均按夹具预期通过。真实policy/mux/gate进程，合成输入、无执行器，不等于导航验收。
- **原生短程：接口和XY到点可用，完整Nav2动作失败。** 实际RTX scan、FAST-LIVO/AMCL估计反馈、Nav2全局path，mux只选PPO。目标[2.5,6,0]，最终估计XY[2.46646,5.99411]，估计误差0.03405m；不是PhysX真值精度。末段yaw约0.14683rad，超过既有0.05rad；PPO在XY容差内返回零速，Nav2尚需朝向，最后status6。输入故障=null、速度门fault=null，81次推理、1528次正常proposal。此项属于导航完成契约/末段朝向适配，不能全归因PPO权重。
- **行进中A箱子：未通过。** 在估计x>1m时插入NVIDIA既有纸箱资产，中心[2.5,6]、尺寸约0.7×0.5×0.5m；不是临时方块，触发不读真值，不改地图。随后在估计[1.56661,5.85712]锁停，目标误差约2.93687m，native status6。触发原因PREDICTED_SCAN_CLEARANCE，不是缺测编码拒绝或输入断流。没有自动重启/重置安全门来绕过失败。
- **安全门拒绝快照独立复算：** sim12.009999732，原始/裁剪动作均[v=0.19852364m/s,w=0.33520167rad/s]；当前最近回波距底盘原点0.55577874m，按原安全门保持动作1.5s的弧线预测，最近点距预测底盘中心0.26648768m，低于0.40m阈值。该常动作预测证明本次拒绝符合既有规则，不是放宽安全门的依据；不等于已经发生碰撞，或断言后续重规划一定碰撞。
- B/C、本候选长程、多种子闭环未在本轮重跑；A已出现明确失败，先保留这个反例。

## 归属与下一步

1. PPO侧优先改进实际缺测与动态箱子场景下的动作，使动作与**现有1.5s预测距离门**一致：更早选择绕行、合适减速/转向；训练仅有当前径向0.40m保护不等于通过当前预测门。需要检查扫描/目标/动作约束的训练部署一致性，再以当前失败CASE做固定回归；不保证单纯多训步数就解决。此处是候选与整套接口组合失败证据，不是已经排除所有导航规划适配因素的根因断言。
2. 集成侧负责明确XY容差停车与Nav2最终朝向完成的衔接，不让PPO同学为纯导航收尾盲目改权重。用户此前明确末端朝向非当前优先项，因此本轮保留失败而未改goal checker。
3. 新候选节点退出时node.stop()在rclpy context失效后publish，产生RCLError并返回1；发生在受监督停机阶段，正常行驶期间未退出。原gate记录shutdown_zero_published=true。属于ROS节点清理代码问题，不是需要补训才能解决。

## 证据说明

`PPO_VALIDATION_EVIDENCE_20261210.tgz`含原始transport、两CASE、源码、日志、proposal/scan原始录制、首次门控拒绝快照。已完整取回本机、17504482字节并通过SHA256校验；归档SHA256 `bb42c4efc0860f44b03cd50d89b5a25106b9dceaf21382237b1508faa69f7740`。`GATE_REJECTION_RECHECK.json`为本机NumPy独立复算。

旧录制器RESULT的capture_source文案固定写“Nav2 drives; PPO not selected”，**该文案不适用于本轮**：CASE实际control_source=ppo，原始policy_proposal有真实消息、supervisor启动候选节点。保留原文件，另附CAPTURE_PROVENANCE_NOTE.json纠正，不改录制数值。Recorder无truth订阅；sim附带truth_trajectory若归档仅供评估，绝未作为PPO输入。首轮录制有一个对齐快照缺TF，不能把全部录制快照说成有效PPO推理。

任务已完成并正常清理；确认tmux无server，未见残留run_sim/supervise/record/transport进程，云电脑未关机。
