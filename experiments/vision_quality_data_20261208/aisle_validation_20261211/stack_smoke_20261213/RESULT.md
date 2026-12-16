# 2026-12-13 云端视觉栈短路线复验

云端 case：`/home/admin/jetbot-warehouse/artifacts/warehouse_visual_stack_20261213_01`。在已部署的视觉代码及二维对象地图跳变保护下，机器人沿货架入口至 `(-8,7)`，再返回 `(0,7)`。两项 Nav2 任务均成功，估计到点误差分别为 0.034、0.044 米；采集轨迹 18.3048 米，保存 41 组原始 RGB-D、检测图和逐帧记录，154 个扫描、648 个平面观测包，采集进程退出码 0。

`case01/ACCEPTANCE.json` 的 10 项导航与证据完整性检查全部通过。`TOPIC_PROBE.json` 记录到 15 条带框图像与 15 条检测诊断，并找到采集头匹配的一对：`jetbot/camera_optical`、320×240。41 帧检测记录全部含 `detection_id`、`track_confirmed`、`localization_method`、`n_points`、`depth_iqr_m`、`quality_flags` 等字段；这些是诊断而非准确率真值。

扫描采集记录 400 次 TF 查询失败尝试、14 个扫描队列超时、0 个容量淘汰和停止时 1 个待处理；查询失败尝试会重复计算，不能解释为 400 帧丢失。速度门无 fault。仿真、视觉和探针任务在实验结束后停止。

云端视觉核心库、ROS 节点及对应测试文件已同步为本地版本；运行目录测试 **75 通过、0 失败**，本地完整测试 **89 通过、0 失败**。更新前的包与节点已备份于 `/home/admin/datasets/vision_code_candidate_20261213/deployed_package_before` 和 `deployed_node_before.py`。实验权重仍为隔离九类候选，未替换原八类正式权重。

原始证据压缩包 `evidence.tar.gz` 的 SHA256 为 `8f24ebb668fc53eda1c1bdb3e2562d95e46640f1b5a5dbb97f6f0bf31bf982be`；下载、提取后已核验 41 帧和诊断字段。

本次验证的是固定路点导航、视觉输出及对象地图保护的链路。转向后指定箱子的实例身份、遮挡恢复、接近点可见性尚未在此任务中得到验证。
