# 当前模块接口（2026-12-23）

依据本次真实CASE和当前代码；10月“仅预留接口”、旧1倍模型速度及12月10日148D候选属于历史，不能覆盖本页。

## 几何、定位与传感器

- 三倍JetBot，轮半径约.1008658983m、轮距.2802m，原关节上限12.5600003rad/s未改；线速度上限.8m/s、角速度上限.6rad/s，实际动作仍受轮速耦合和保护约束。
- 本次CASE执行保护`footprint_radius_m=.34`、`scan_clearance_m=.40`；Nav2规划与局部代价图`robot_radius=.40`。三个字段语义不同，不改成同一个半径。
- `/jetbot/image_raw` / depth / camera_info来自算法相机320×240；深度为光轴Z米值、无效为NaN。按采集stamp与真实光学TF回投。观察者录像镜头独立，不进入视觉或定位算法。
- `/jetbot/scan`是车体系原始1440束LaserScan；未知扇区不能填成最大量程。具体量程、过滤和时序以每CASE的SENSOR_CONTRACT为准。
- `/jetbot/odom`来自FAST-LIVO估计适配器，AMCL拥有map→odom，估计适配器拥有odom→chassis；不读PhysX真值，不重复发布这些TF。
- 原生IMU使用加速度/角速度，姿态字段无效不表示没有使用IMU；当前没有额外人为噪声注入。

## 视觉与语义导航

当前感知输出实际消费路径、地图schema与部署参数见[视觉集成](VISION_INTEGRATION_20261216.md)和ROS包。不要根据旧文档中的建议topic直接假设已有消费者。

`surface_region`后端将实际RGB-D观测关联到map区域，经至少三次有效观测确认后通过`/semantic/objects/visual_map`向任务管理器输出语义区域；独立实验surface_map不能直接冒充已合格导航对象图。持久模式保存原观测时间和会话，发布心跳不伪造新观测，加载校验地图绑定和规划图SHA。

目标是箱堆/表面区域，批准的导航目标是安全观察点；不是单纸箱永久ID。中文模型负责有限意图/槽位，任务管理器负责对象选择、接近点、当前代价图、原生完整路径与预览确认。不支持的类别/歧义/货架排号拒绝执行。

## PPO / DWB与控制

当前V67交付检查点SHA：`45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d`，契约`jetbot.ppo.local_v65.314`，314维、5Hz推理。版本名称与契约字符串按原包保留，不凭文件名改成148维或重新编码。原始部署文件按runtime identity校验，不修改冻结文件。

- Nav2继续发布全局`/plan`（map系）；策略用匹配stamp的估计TF转为车体系局部目标。
- PPO仅发布`/jetbot/policy_proposal`，TwistStamped、frame_id=chassis、物理m/s和rad/s，保留动作原计算stamp。
- DWB提案`/jetbot/nav2_proposal`；mux唯一输出`/jetbot/nav_cmd_vel`；速度门唯一输出`/jetbot/cmd_vel`。
- 每CASE启动时冻结控制源。PPO消失不自动切DWB，保护失败不自动rearm；不延长watchdog或填补未知回波来通过测试。
- 显式`navigation.ppo_candidate`可由监督器托管原始候选wrapper；候选至少三次推理且状态新鲜后才尝试使能。未配置该项的旧外部提案接法保留。
- 加速度/角速度、scan、估计位姿、目标与路径进入当前链路；当前没有证明图像语义特征输入PPO带来稳定收益。

完整本次参数、传感器与相机标定快照在[演示当前契约](../experiments/demo_showcase_20261221/materials_showcase/current_contract/)。配置摘要不能取代运行CASE或原始契约。
