# JetBot 仓储语义导航与学习型局部避障

天津大学 × 阿童木机器人课程项目。基于 Isaac Sim 4.5 / ROS 2 的仿真系统：FAST-LIVO2 + AMCL 估计定位、Nav2 全局规划、DWB / PPO 局部控制，以及 RGB-D 语义区域地图的构建、保存、重载和中文目标导航。任权伟负责导航与整体集成，场景、视觉模型及PPO训练由对应队友提供。

**当前状态：2026-12-23。** 语义导航闭环已实际通过；原始PPO有静态绕箱成功记录，DWB有动态封路换通道成功记录。PPO复杂缺测和B/C完整通过仍未完成，DWB部分末段收敛不稳定。这里只描述仿真范围，不声明真机部署或算法总体优越性。

## 先看什么

- [当前成果、边界与复现入口](docs/PROJECT_STATUS_20261223.md)
- [结课演示与素材索引](docs/DEMO_SHOWCASE_20261223.md)
- [本次Release：视频、PPO原始交付与完整实验证据](https://github.com/qw-ren/isaacsim-jetbot-nav/releases/tag/jetbot-demo-20261223)
- [源码中的离线素材入口](experiments/demo_showcase_20261221/展示入口.html)：下载Release媒体后在本地浏览器打开；GitHub页面本身不执行HTML。
- [最新接口与参数](docs/CURRENT_INTERFACES_20261223.md) · [实验覆盖表与数据](experiments/demo_showcase_20261221/materials_showcase/experiment_matrix/EXPERIMENT_COVERAGE.json)

## 已验收的主要功能

|功能|证据与范围|
|---|---|
|仓储仿真与ROS2接口|3倍JetBot，RGB/Depth/LiDAR/IMU/odom/TF/clock和受保护速度执行|
|估计定位与经典导航|FAST-LIVO2 + AMCL；Nav2全局规划与DWB，导航不输入PhysX真值|
|语义区域建图|约67m双通道巡场并返回起点；29个多次观测确认的箱堆/表面区域|
|保存地图后的语言导航|新会话加载存档，“去离我最远的那堆箱子”约26.22m规划并到达；估计到点误差3.38cm|
|PPO局部控制|V67 / 314D原始候选已接入proposal→mux→速度门；12月23日静态绕箱到达，估计误差4.12cm|
|动态B封路重规划|12月23日DWB遇封路后撤回换通道到达，估计误差4.01cm；同CASE路径与原生跟随录像|
|种子场景与比较|确定性布局、同条件检查、静态PPO/DWB配对及种子3001实验；成功和未通过分别保留|

这些是具体用例，不是总体成功率。几何底图来自已有场景先验，巡场新增的是视觉语义层；不称为本轮从零SLAM建图。29区域不等于29个独立物体。到点误差是估计机器人位置到安全观察点的距离，不是物体定位真值精度。

## 下载媒体和候选权重

遵循[协作约定](CONTRIBUTING.md)，新视频、checkpoint与完整原始归档放在Release，源码、配置、图表、CSV和SHA清单放Git。仓库不是完整云镜像，也不包含所有Isaac资产与本地依赖。

```bash
# 在本地仓库根目录；不启动ROS或仿真
mkdir -p /tmp/jetbot-release-assets
gh release download jetbot-demo-20261223 --repo qw-ren/isaacsim-jetbot-nav \
  --pattern DEMO_MATERIALS_20261223_v3_COMPLETE.zip \
  --pattern PPO_HANDOFF_20261221.zip --dir /tmp/jetbot-release-assets
python3 tools/restore_release_assets.py \
  --demo-zip /tmp/jetbot-release-assets/DEMO_MATERIALS_20261223_v3_COMPLETE.zip \
  --ppo-zip /tmp/jetbot-release-assets/PPO_HANDOFF_20261221.zip
```

恢复器先校验整个ZIP的SHA和大小，仅恢复影片与准确的V67权重，已有不同文件会拒绝覆盖；不会用素材包中的旧脚本覆盖当前源码。之后打开 `experiments/demo_showcase_20261221/展示入口.html`。也可直接解压完整素材ZIP，打开其中 `DEMO_MATERIALS/展示入口.html`，无需运行Python。

[Release资产SHA清单](experiments/release_20261223/RELEASE_ASSETS.json)列出约51MB素材包、原始PPO交付和包括失败用例的精选完整CASE归档。推荐总片为 `materials_showcase/reel_native/WAREHOUSE_DEMO_REEL.mp4`，约2分17秒、H.264、无声、带来源章节。

## 运行与开发

云端沿用现有Isaac 4.5 / ROS 2 Humble / FAST-LIVO环境，通过[现有管理器](isaac_sim/jetbot_fastlivo/manage_jetbot.sh)运行；启动前先检查当前实例，不重复启动仿真、TF或控制源。具体目录、外部资源、隔离部署和已通过配置见[当前状态与复现](docs/PROJECT_STATUS_20261223.md)。不要仅克隆仓库就覆盖实际云端工程，也不需要重装Isaac/CUDA/PyTorch。

- [运行实现](isaac_sim/jetbot_fastlivo/README.md)
- [持久语义地图](docs/PERSISTENT_SEMANTIC_MAP_20261216.md) · [区域导航闭环](docs/SEMANTIC_REGION_CLOSED_LOOP_20261216.md)
- [V67候选集成与实际验收](experiments/ppo_native_20261221/README.md)
- [视觉模块](perception/README.md) · [场景模块](isaac_sim/warehouse/README.md)

离线组件检查，不驱动机器人：

```bash
/usr/bin/python3 tools/validate_team_merge.py --output /tmp/jetbot-component-check-UNIQUE
PYTHONPATH=perception:ros2_ws/src/jetbot_semantic_nav:tools \
  /usr/bin/python3 -m pytest -q tools/tests
```

需要已有NumPy/Pillow等测试依赖。Torch模型检查在已有Torch环境执行，不因本地测试缺依赖而重装云环境；ROS保护与原生仿真记录不等于这些离线单测。

## 能力边界

- 语义对象按箱堆/表面区域关联，不保证独立纸箱的永久身份、全仓覆盖或自动删除搬走的目标。
- 语言为有限类别与最近/最远表达，实际执行受预览确认约束，不是任意开放语言任务。
- 原始PPO动态A出现保护停车，B曾在触发封路前缺测停车，C没有当前版本完整通过证明；附加预检版PPO必须独立标记。
- 12月23日静态DWB复验末段未到达，采样调整也未完整通过；不能以历史成功替代。
- 单条LIO/LIVO离线对比不能代替多场景统计或真机精度；无故障门控也不等于零碰撞计数证据。

## 历史记录与团队协作

[此前README与阶段计划](docs/history/README_BEFORE_20261223.md)保留10月起的历史范围。日期文档中的“未接入/未录像/未推送”只描述当时，当前状态以本页及12月23日说明为准。主分支通过PR合并；不直接push main，不在大体积原Go2工作树中执行全量暂存。
