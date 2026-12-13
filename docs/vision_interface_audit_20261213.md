# 视觉与团队 PR 接口核对（2026-12-13）

范围：只读检查团队 GitHub PR #6、#7、#8、#10 及 `integration/jetbot-pr8-pr9-20261126`，对照本视觉分支代码和已交付云端实验。没有修改其他人的分支。以下“对齐”只说明消息、坐标和代码接口；不等同联合仿真或目标导航验收。

| 对接方 | 核对结果 | 仍需处理 |
| --- | --- | --- |
| PR #6 导航与传感器 | `jetbot_planar.launch.py` 订阅 `/jetbot/image_raw`、`/jetbot/depth/image_rect_raw`、`/jetbot/camera_info`、`/jetbot/scan`；使用 `jetbot/camera_optical`、`chassis`、`map`。与 PR #6 的 `sensor_bridge.py` 和 `docs/MODULE_INTERFACES.md` 一致。RGB-D 同采集头、32FC1 米制光轴 Z、采集时刻 TF 均在视觉节点检查。 | 启动 case 必须开 `extensions.depth=true`，视觉和导航同用 `ROS_DOMAIN_ID=51`，并提供实际估计 TF。不能拿单图测试代替线上链路。 |
| PR #7 真值语义导航 | 它的 `/semantic/objects/observations` v1 要求位置、四元数和三维尺寸，类别只到八类；视觉发布 `/perception/objects_2d` 的可见表面平面点。两者不能直接互换。 | 不向三维盒协议虚填尺寸、中心或叉车类别。 |
| 现有集成分支 | `vision_mapper.py` 已订阅视觉 `/perception/objects_2d`，发布独立的 `/semantic/objects/visual_map`；`manager.py` 只接受 `jetbot.visual_object_map`。同类 0.45 米关联、45 仿真秒/90 墙钟秒记忆在 `planar_objects.py` 中。与本视觉观测的基本协议对齐；用本分支新版 `PlanarObjectStore` 跑集成分支的 8 项 `test_visual_map.py` 全部通过。 | 集成分支基于视觉旧提交 `a3bbe94`，需要同步本 PR 最新提交并重跑 ROS/Isaac 联调。`/semantic/objects/map_2d` 是视觉自己的五秒缓存，不能接到集成任务管理器。任务管理器默认目标预览，不代表已导航到视觉指定实例。 |
| 九类候选权重与集成配置 | 本视觉云端候选 YAML 的九类顺序及权重已校验；原八类默认权重未替换。 | 集成分支 `make_visual_map_config.py` 读取默认八类 `perception/configs/perception.yaml` 后只覆盖权重路径，所以换九类权重时仍把 `forklift` 排除在检测白名单外；`planar_objects.py` 的静态地图允许类中也没有 `forklift`。需由集成维护者明确是否支持叉车，并同步类别策略、配置、测试与证据。 |
| PR #8 随机场景 | 场景生成器可独立运行，但其 ROS 图发布 `/rgb /scan /odom /cmd_vel`，不是 PR #6 的 `/jetbot/...` 感知/控制链。 | 若把随机布局用于导航实验，需独立核对机器人尺度、出生点、地图 SHA、TF、传感器桥及控制所有权；不能直接并行启动两套机器人。 |
| PR #10 PPO | PPO 只发布 `/jetbot/policy_proposal` 的 `TwistStamped`，不占用视觉输出或速度门话题；其 base 是旧集成分支。 | PPO 文档明确指出实际 Hesai 1440 格扫描可能有未知扇区而输出零提案，尚无真实 ROS/Isaac 端到端验收。不能把视觉货架路线成功视为 PPO 联合通过。 |

## 源码与运行证据

- PR #6：`docs/JETBOT_SCALED_MODULE_HANDOFF_20261029.md`、`docs/MODULE_INTERFACES.md`、`isaac_sim/jetbot_fastlivo/sensor_bridge.py`。
- PR #7：`ros2_ws/src/jetbot_semantic_nav/config/object_observation.schema.json`、`jetbot_semantic_nav/mapper.py`、`manager.py`。
- 集成分支：`docs/JETBOT_TEAM_INTEGRATION_20261126.md`、`docs/JETBOT_VISUAL_MAP_20261126.md`、`jetbot_semantic_nav/vision_mapper.py`、`planar_objects.py`、`tools/make_visual_map_config.py`。
- PR #8：`docs/warehouse_random_scene.md`、`isaac_sim/warehouse/integration/jetbot_integration.py`。
- PR #10：`rl/README_ISAAC_PPO_DEPLOYMENT.md`、`rl/deploy_ppo_policy.py`。
- 本视觉分支：`ros2_ws/src/atongmu_perception_ros/launch/jetbot_planar.launch.py`、`perception_node.py`、`perception/atongmu_perception/planar_map.py`；云端运行证据见 `experiments/vision_quality_data_20261208/aisle_validation_20261211/stack_smoke_20261213/`。

视觉与 Nav2 并行的云端短路线已通过 2/2 任务、41 帧 RGB-D 与 10/10 证据检查，但未启动集成分支 `VisionMapper` 和语义目标选择器；因此**指定箱子跨视角、遮挡恢复、可见接近点和到达事件还不符合最终验收要求**。本地 89 项视觉测试及上述 8 项跨模块纯 Python 测试通过，不涵盖 ROS 实时链路。
