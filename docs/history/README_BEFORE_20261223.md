> 这是12月23日整理前的README存档。事实与日期保留，仓库内链接已按存档位置修正；当前状态见[最新说明](../PROJECT_STATUS_20261223.md)。

# isaacsim-jetbot-nav

2026-12-16：[新视觉集成与跨视角建图](../../docs/VISION_INTEGRATION_20261216.md)。九类候选已在有头原生回看路线运行；68帧精确估计TF数据、表面区域关联、地图保存/加载及隔离ROS节点重放已验证。地图仍为实验区域假设，尚未接入导航任务管理器或完成单纸箱级身份验收。PPO保持原状态。

2026-12-10：[近两周进展与未完成项](../../docs/PROGRESS_20261126_20261210.md) · [PPO候选云端验收](../../docs/PPO_NATIVE_VALIDATION_20261210.md) · [候选源码、权重和实验数据](../../experiments/ppo_native_20261210/README.md)。PPO实际输入与控制链路已通、七类ROS保护通过；短程末段朝向及动态A绕障未通过。视觉跨视角关联和可靠语义地图仍在联调，默认冻结部署未替换。下方各日期为历史记录。


最新：[PPO时序适配与视觉实际单目标试验](../../docs/JETBOT_INTEGRATION_CONTINUATION_20261207.md)。传输保护已验证；PPO扫描契约仍待适配，视觉行驶因目标过期取消，尚未完整到达。

2026-12-07追加：[导航接近点修复与实时预览](../../docs/JETBOT_VISUAL_APPROACH_FOLLOWUP_20261207.md)已通过；[视觉/PPO/导航问题划分和反馈](../../docs/TEAM_MODULE_FEEDBACK_20261207.md)。视觉目标尚未运动到达，PPO扫描适配仍待队友处理。

2026-12-07：[PR9完整视觉权重与PR10 PPO集成验证](../../docs/JETBOT_VISION_PPO_INTEGRATION_20261207.md)。真实视觉识别、对象地图与中文目标预览已运行；当前目标接近点不安全，PPO扫描契约不匹配，二者尚未通过联合运动验收。Go2步态未改。以下11月26日内容为此前范围。

2026-11-26 集成分支已合并当前导航代码、[PR #8 随机场景](https://github.com/qw-ren/isaacsim-jetbot-nav/pull/8)和[PR #9 视觉模块](https://github.com/qw-ren/isaacsim-jetbot-nav/pull/9)。[集成说明与启动边界](../../docs/JETBOT_TEAM_INTEGRATION_20261126.md)汇总目录、接口及验证结果；本次是源码合并，尚未验收随机场景与视觉语义导航的完整联合运行。

[二维视觉地图适配](../../docs/JETBOT_VISUAL_MAP_20261126.md)已完成接口检查，八类别检测权重已随 PR9 提供，当前集成推理待验收。导航对象地图使用 `/semantic/objects/visual_map`，与视觉模块自身的 `/semantic/objects/map_2d` 缓存分开。冻结定位、控制和安全参数保留。

[对象级中文模型与位姿绑定](../../docs/JETBOT_OBJECT_GROUNDING_FINETUNE_20261119.md) · [单次托盘目标实际仿真导航成功](../../docs/JETBOT_OBJECT_GROUNDING_NAV_20261119.md) · [此前语义导航结果与视频](../../docs/JETBOT_SEMANTIC_PROGRESS_RELEASE_20261112.md)。学习后端默认只预览，单次成功不代表任意语言或场景均可导航。

阿童木机器人课题：JetBot仓储导航、视觉与激光融合、学习型局部避障。导航/系统集成负责人任权伟。

2026-11-12独立语义开发：[USD对象真值、中文查询、安全接近点与Nav2闭环](../../docs/JETBOT_SEMANTIC_ORACLE_20261112.md)。使用明确标注的对象oracle替代尚未完成的视觉输出；机器人定位仍为FAST-LIVO2+AMCL，冻结导航参数不变。实现及逐次验收见链接，不把旧人工地点目录当作视觉语义地图。

同日扩展：[最远对象、货架排号与“旁边的纸箱”关系查询](../../docs/JETBOT_SEMANTIC_RELATIONAL_20261112.md)，保留歧义澄清、参照失效取消及原始逐轮证据。

2026-11-01研发基线v2：[0.40m规划半径、参数与复现](../../docs/JETBOT_NAV_PARAMETERS_20261101.md) · [冻结清单](../../experiments/jetbot_soft040_20261101/FROZEN_PROFILE.json) · [全部验收与异常](../../docs/JETBOT_SOFT040_VALIDATION_20261101.md) · [视觉/PPO接口](../../docs/JETBOT_SCALED_MODULE_HANDOFF_20261029.md)。固定用例回归通过，真实停车约3.6–5.5cm、角度约2.7–3.0°，尚未达到3cm/1–2°；启动与后端收尾异常保留。仅用于仿真研发对接。

2026-10-30旧0.65m基线保留：[v1参数与复现](../../docs/JETBOT_NAV_PARAMETERS_20261030.md) · [精度定义](../../docs/JETBOT_ACCURACY_DEFINITIONS_20261030.md) · [v1回归记录](../../experiments/jetbot_nav_freeze_20261030/README.md)。复现历史版本请使用对应Release标签。视觉/PPO模型及场景生成由同学负责，导航只提供接口。

## 当前可复现成果（2026-10-25）

JetBot已接通原生传感器、FAST-LIVO估计里程计、AMCL、Nav2和受保护速度控制。原尺寸版本完成货架双通道与途中A/B障碍；新增3倍放大版本完成43.66m同类通道任务，直行实测约0.797m/s。PPO与视觉只留接口，未实现同学负责的模型/训练。语义导航目前只有人工地点名称到已有Nav2任务，完整视觉语义层仍为后续工作。

- [导航源码与运行说明](../../isaac_sim/jetbot_fastlivo/README.md)
- [3倍JetBot、速度实测及新录像](../../docs/JETBOT_SCALED_20261025.md)
- [原尺寸录像、时序与精度记录](../../docs/JETBOT_VIDEO_PRECISION_20261025.md)
- [给PPO和视觉同学的接口](../../docs/MODULE_INTERFACES.md) · [接口实测边界](../../docs/MODULE_INTERFACE_VALIDATION_20261025.md)
- [外部资源、固定后端和备份边界](../../assets/jetbot_resources.md)

视频在[2026-10-25 Release](https://github.com/qw-ren/isaacsim-jetbot-nav/releases/tag/jetbot-warehouse-20261025)提供，不进Git大文件；源码通过feature分支PR审阅后合入main。当前代码基于Isaac Sim4.5及现有云端依赖，不要求重装镜像。

![3倍JetBot货架通道观察画面](../../experiments/jetbot_scaled_20261025/scaled_3x_observer.png)

下方为团队课题最初规划与分工，2026-10-16节点属于历史目标，不覆盖上述实测范围。

模型交付与二维语义观测：见 [交付说明](../../docs/model_delivery_20261126.md)，包括八类权重、SHA256、类别顺序、推理版本及2026-11-27实测观测。远距离目标识别尚未通过验收。

阿童木机器人课题：**基于 Isaac Sim 的 JetBot 视觉-激光融合导航与学习型局部避障**（暂定）。

先跑通 Isaac Sim + JetBot + ROS 2 + SLAM/Nav2 的目标点导航 baseline，再推进 PPO 局部避障及与传统局部规划器的对比，逐步接入视觉与激光感知融合。当前仓库为项目骨架，尚未实现各模块 Demo。

## 四个模块

| 模块 | 主要工作 | 最小 Demo |
| --- | --- | --- |
| 仿真 | Isaac Sim 场景、JetBot、相机与激光雷达、ROS 2 桥接 | 机器人在简单场景中运动并输出传感器数据 |
| 视觉感知 | 接入现成检测模型，探索视觉与激光融合 | 对一帧或视频完成目标检测并展示结果 |
| 强化学习局部避障 | 搭建训练环境、观测/动作/奖励，采用 PPO | 简单障碍场景下跑通环境交互和一次训练/推理流程 |
| 导航与系统集成 | ROS 2 接口、TF、SLAM、Nav2 与模块集成 | 简单场景中跑通建图或已知地图目标点导航 |

## 当前里程碑：2026 年 10 月 16 日前

四个模块**各至少跑通一个最小 Demo**，记录环境版本、运行步骤、截图/短视频及已知问题。阶段汇报展示可复现结果、接口约定与下一阶段计划；此阶段不要求完成完整融合系统或收敛的 PPO 策略。

## 目录

```text
docs/           项目说明、接口约定与阶段汇报
isaac_sim/      仿真脚本、传感器与场景配置
ros2_ws/src/    ROS 2 包、launch 与导航配置
perception/     视觉感知与融合
rl/             强化学习环境、训练与推理代码
experiments/    实验配置、评估脚本与小型结果摘要
assets/         必要的小型资源与资源下载说明
```

## 后续方向

完善 baseline；评估 PPO 与传统局部规划器的成功率、碰撞率、到达时间等指标；接入视觉-激光融合。**语义目标导航与简单自然语言导航仅作为按进度开展的后续扩展，不是当前必做承诺。**

协作方式见 [CONTRIBUTING.md](../../CONTRIBUTING.md)。大模型、数据集、训练产物和大型场景资源通过外部存储共享，在仓库中记录获取方式。

## 2026-10-29 导航交付

[JetBot A/B连续四倍速视频、实验图表/数据与汇报素材](../../docs/JETBOT_RELEASE_20261029.md) · [3倍模型视觉/PPO接口更新](../../docs/JETBOT_SCALED_MODULE_HANDOFF_20261029.md) · [LIO/LIVO同输入对比](../../docs/JETBOT_LIO_LIVO_COMPARISON_20261029.md)。
