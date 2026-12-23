# 启动前静态资产配对（2026-12-21）

同一仓储先验、FAST-LIVO/AMCL 估计反馈、Nav2 全局规划、3× JetBot、0.8 m/s 限速、原安全门。纸箱沿用 Isaac 4.5 的 SM_CardBoxA_01_467.usd，中心 (2.5,6)，尺寸约 (0.7,0.5,0.5)m；目标 (4.5,6,0)。

present_at_start 在 DynamicFixture 初始化时放置，控制器启用前已存在，事件记录 present_at_start=true。此物体不画入先验；比较的是实时感知静态障碍下的局部绕行，不是已知静态地图全局规划。仿真 world.reset 后初始化已有约0.03秒，不声称资产在时间戳严格0秒出现。

PPO 是原 V67 加已验证的保守速度预检，不称纯 PPO；预检仅降低线速度，未知束、原 stamp、全部门控不变。对照 DWB 配置仅 control_source 和 PPO 入口不同。两轮串行、有头、无正式录像。原模型与六个锁定源码不变。

任务：ppo_native_StaticPPO_20261221_01、ppo_native_StaticDWB_20261221_01。run_static_pair.py 为实际调度，不可原样重跑这些ID。首次调度替换未生效、旧CASE存在检查拒绝启动，未覆盖旧任务；修正为新ID后才运行。

已完成预检版 PPO 与 DWB，两者均原生 status=4、gate fault=null，估计终点误差分别 0.0408087862m、0.0417850827m。随后原始 PPO（StaticRaw）也已完成通过，用以区分附加速度预检的影响。单次配对不代表统计优越性；估计终点误差不等于真值定位精度。


最终三轮均 status=4、gate fault=null、正常停止并输出零：

|方案|估计终点误差|估计轨迹累计长度|使能至结束仿真时间|
|---|---:|---:|---:|
|原始 V67 PPO|0.03678m|6.3695m|18.54s|
|DWB|0.04179m|7.2057m|37.28s|
|V67 PPO＋速度预检|0.04081m|6.1706m|16.12s|

轨迹长度基于估计位置所有反馈采样累加，包含末段抖动；时间含末段朝向收敛，不是单独绕障耗时。PPO速度有频繁低速/高速切换，展示流畅度仍有不足。没有额外碰撞计数器，不能把门控无fault替换成碰撞统计结论；这些是单次功能演示，未比较统计成功率。

三轮资产逐项相同，先验栅格 SHA 一致，事件均在 sim≈0.03、门控记录尚未存在时放置。IDENTITY_CHECK.json、analysis/STATIC_PAIR.{png,svg,json} 和 results/ 保存小体积证据。完整576文件原始数据本机 data/cloud_warehouse/ppo_review_20261221/STATIC_PAIR_01.tgz，34310705字节、SHA256 ad00afa10f0a4b3c3b2a8c8bf16d854892c9d0537e7ef035cdb4ff00f128796a。全部核验，三轮自有实验进程均已退出，未操作云电源。
