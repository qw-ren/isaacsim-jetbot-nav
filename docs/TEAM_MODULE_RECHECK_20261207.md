# 模块交付前再次复核（2026-12-07）

## 结论边界

两个可转交队友的问题已有独立复现：PPO实际扫描拒绝、视觉车轮区域pallet分类。没有证明“所有问题均已找到”，也没有证明视觉物体位置误差或PPO导航表现。本轮不启动仿真，不发送Nav2目标，不改权重。

## 排除混淆

PPO复核使用冻结模型的原部署节点，domain52独立初始化；20帧真实扫描保留NaN，使用合成新鲜时间/路径/零速度夹具与身份TF，使检查能够到达扫描分支。20次均输出物理零且故障原因完全相同。独立理想完整扫描fixture产生约[.180599m/s,-.101098rad/s]输出，证明模型可加载且路径/时钟fixture可通过门控；此输出仅写入本地Recorder，未向控制话题或执行器发送。该节点测试不是完整ROS DDS重放，更不是实际导航。

视觉复核绕过ROS图像接收、所有TF与导航，仅用保存的同帧PNG交给原检测器，权重SHA/类别表/参数不变，得到与保存结果相同的两个框。pallet .7814框在叉车车轮附近，box .643框在画面左缘实际箱体附近。前者应交视觉同学复核标注定义和误检，后者不能直接说定位错误。59个连续帧中对应车轮ROI均有pallet框，53帧置信>=.65；不将这59帧当独立样本估计总体误检率。

RGB来源明确为rgb8，节点使用cv_bridge转换bgr8；保存PNG使用OpenCV，与独立推理的bgr读取一致。实际权重与八类顺序都匹配。分类复现不依赖坐标变换，所以不能归因于导航侧TF；物体几何定位是否准确仍需对应深度/人工位置验证。

## 我方新增时序问题

对mux现有CommandLease作只读时钟重放，使用两轮实际sim15s之后记录，排除启动加载停顿。稳定RTF .253286/.234155；按5Hz仿真周期提供恒定新鲜理想提案，租约在0.28墙钟秒锁定SELECTED_SOURCE_TIMEOUT；RTF1对照不锁定。该重放没有运行ROS mux进程或模型推理，结果证明时钟契约的确定性冲突，不冒充端到端故障复现。

必须由集成侧协调模型计算周期和传输/看门狗时钟，保留旧命令时间戳及断流保护；不能只把推理改为墙钟5Hz而忽略策略仿真控制步长变化，也不能简单调大mux超时。本轮保留生产实现，列为待修复，不交给队友重训代替。

## 证据

`data/cloud_warehouse/jetbot_integration_20261207/recheck_01`：RECHECK_PPO_SCAN.json、RECHECK_VISION_IMAGE.json、recheck_modules.py、VISION_ROI_REPETITION.json、PPO_TIMING_POST_STARTUP.json。

`tools/recheck_ppo_timing.py`可重放两轮静止运行的时钟，需--case CASE_DIR（可重复）与--output NEW_FILE。初次含启动时钟的探索结果PPO_TIMING_REPLAY.json保留，最终以POST_STARTUP版本为准。

对外反馈以TEAM_MODULE_FEEDBACK_20261207.md的“复核后可转交的结论”为准。未向队友发消息、未修改其分支、未提交到main或推送GitHub。PPO脚本导入及此前库路径问题已在集成分支修复，不应让队友重复修改。
