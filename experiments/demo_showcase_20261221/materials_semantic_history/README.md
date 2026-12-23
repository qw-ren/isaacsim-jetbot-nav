# 存档语义地图到导航：历史成功闭环

`generated/PERSISTENT_SEMANTIC_NAV_HISTORY_4X.mp4`：1600×900、H.264、4倍仿真时间，约20.1秒含3秒结尾卡。来源是12月21日原生通过的 `demo_region_reload_20261221_01 / demo_far_execute01`，不是12月22日多措辞重试结果，也不是第三人称实录。

本次历史CASE关闭视觉检测与建图更新，加载既有RGB-D语义区域图，实际中文“到最远的箱子”选0029区域，同CASE预览确认后原生Nav2/DWB成功到达。规划路径26.2194667m、status4、估计接近目标误差.0434863m；这是估计定位收敛，不是箱体测量精度。

画面只在真实SELECTED事件后展示当时已可用的候选路径，执行阶段重新检查的路径在本轮SELECTED后切换；成功状态只在真实SUCCEEDED时刻后出现。左图是局部裁剪，地图总计29区域，不等于独立箱子计数。底图是既有先验，不是新SLAM几何建图。没有读取真值轨迹或外部物体标签。

笔记本重建：`/usr/bin/python3 render_history.py`。`generated/SOURCE_MANIFEST.json`、`TIMELINE_AUDIT.jsonl`、`VERIFICATION.json`记录来源和时间一致性。
