# 当前项目状态与复现边界（2026-12-23）

本页替代README中按日期累加的“最新”描述。旧日期文档仍是对应时刻的证据，不改写历史失败。代码与实验配置经分支PR合入main；视频、候选权重与完整原始归档在[本次Release](https://github.com/qw-ren/isaacsim-jetbot-nav/releases/tag/jetbot-demo-20261223)。

## 当前已完成

- Go2实际工程迁至Isaac Sim4.5仓储，运动、ROS2与独立重启复测完成；后续主线迁至3倍JetBot。
- JetBot原生RGB/Depth/LiDAR/IMU/clock，经FAST-LIVO2估计和AMCL全局定位，Nav2全局规划，DWB或PPO提案，经mux、速度门与执行器保护。
- 约67m两通道巡场返回原点，29个多次观测确认语义区域；地图保存后新会话加载，有限中文查询、当前代价图/完整路径检查和实际导航到达。
- 12月23日新语义CASE `demo_semantic_phrases_20261222_02`：4条实际路径预览、4项边界拒绝、1次最远箱堆执行成功，初始路径26.219m、Nav2=4、估计到点误差.033761m。
- 原始V67 PPO / 314D已真实接入，短程和静态绕箱通过。12月23日`ppo_native_VideoRaw_20261223_01`到达误差.041204m；保留原模型/编码/门控。
- 同日`ppo_native_VideoBDWB_20261223_01`实际封路、撤回换通道后到达，Nav2=4、估计误差.040097m。触发30.15s，首替代全局路径30.55s，.40s只是路径发布时差。
- 种子生成、同条件核验、原始连续扫描与估计反馈采集、隔离保护测试、历史定位对照和完整证据归档。

## 未完成与不能扩大解释的部分

1. 几何地图仍为先验；巡场新增视觉语义层，不是未知环境从零SLAM占据图建图。
2. 箱堆/表面区域不是独立纸箱身份；只巡过两通道，不声称全仓覆盖、可靠自动删除搬走目标或跨地图迁移。
3. 语言为有限支持表达，实际运动绑定已检查的预览；不支持任意自由语言/未建立货架排号。
4. 原始PPO动态A出现预测净距保护停车，B曾在事件前缺测停车，C无当前版本完整通过证明。只减速预检变体曾通过动态A，必须单独命名，不冒充原始策略。
5. 12月21日静态PPO/DWB均成功；12月23日DWB同类复验末段status6，误差.150417m。采样20→13试验位置误差.034549m但朝向仍超要求，仍status6。不改阈值把它记成到达。
6. 种子3001同布局/路线：DWB到达、PPO blind_hold止损。种子1001初始终点落占用区，配置无效，不归因算法，不混算成功率。
7. 定位11.23/1.49/3.98cm XY RMSE来自10月29日单条同输入离线重放；真值只评分，不是当前每次在线性能或真机保证。

## 仓库包含什么

- `isaac_sim/jetbot_fastlivo`：当前公共运行实现；区域地图与PPO托管显式配置启用，保留旧默认控制路径。
- `ros2_ws/src/jetbot_semantic_nav`、`tools/surface_object_map.py`：区域关联、持久存取、任务与安全观察点逻辑。
- `experiments/ppo_native_20261221/received`：原始V67源码/契约，按SHA保留字节，checkpoint经Release恢复。
- `experiments/ppo_native_20261221`：候选适配、预检独立变体、配置、通过与失败结果。
- `experiments/demo_showcase_20261221`：演示脚本、图表、CSV、源清单与离线入口；影片经Release恢复。
- `experiments/release_20261223/RELEASE_ASSETS.json`：发布附件的大小和SHA。

本次还从已结束CASE的源码快照回收：静态障碍`present_at_start`、受托管PPO候选进程、候选预热后使能、mux时序记录及观察者频率参数。PPO托管和预热只在显式`ppo_candidate`配置启用，旧外部提案用法保留。区域地图代码与默认部署分开。未调整速度门/看门狗/模型字节；不是将全部云机器镜像纳入Git。

## 现有云环境复现

需要已有Isaac4.5镜像、ROS2 Humble、FAST-LIVO二进制依赖、原场景资产、规划/定位先验及视觉/中文模型环境。资源见[既有说明](../assets/jetbot_resources.md)。不要在笔记本执行云端启动命令，也不要覆盖稳定`/home/admin/jetbot-warehouse/code`。

1. 在独立目录检出本版，按README下载Release，并恢复V67权重/影片。确认候选SHA与现有环境；不要混用旧148D推理节点和314D权重。
2. 在云桌面admin终端source既有ROS/仿真环境；把`isaac_sim/jetbot_fastlivo/`复制到新的运行目录，并将`ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav`放到运行目录旁，使管理器复制到每个CASE。
3. 用`tools/prepare_demo_profile.py`生成新覆盖配置。源码内保存的历史配置含原云端绝对路径；新工作区必须显式核对外部依赖、先验和存档地图路径。PPO候选entry/checkpoint应指向本次检出的原始交付和适配wrapper。
4. 使用该新运行目录的`manage_jetbot.sh status`先确认无已有仿真。再以新的唯一CASE ID执行`start UNIQUE_ID SIM_SECONDS nav2 stationary 覆盖配置`。语义任务使用`operator`模式，唯一任务管理器拥有目标，不与固定路线同时启动。
5. 不手动另起同源控制器、TF或仿真；结束由管理器请求正常停止，检查RUNNER/NAVIGATION/GATE结果。故障锁停不自动清除，不重用CASE ID。

`prepare_demo_profile.py`只生成配置，不运行机器人。保存语义地图重载还需要Release原始CASE中的`surface_region_map`以及已有视觉/语言运行依赖；见[持久化说明](PERSISTENT_SEMANTIC_MAP_20261216.md)。不把仅复制仓库当作已复现完整云端运行。

## 发布验证

发布记录与本地组件检查见[发布检查](../experiments/release_20261223/VALIDATION.json)。已有云端原生案例证明具体功能；此次整理后的全部配置组合没有被宣称重新逐一做过整套云端验收。媒体逐帧解码、原始归档逐项SHA和候选模型身份均有独立记录。
