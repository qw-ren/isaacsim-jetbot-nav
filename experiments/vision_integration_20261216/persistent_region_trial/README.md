# 持久化语义地图实际闭环证据

巡场02设计约67m、5段Nav2均成功并返回原点；随后关闭视觉检测，新会话03从存档地图查询最远箱堆，完成约26.22m规划路径并成功到达。不是每次导航前重扫场。

`summary/SURVEY_DETAIL.png`为巡场覆盖细节，`far_summary/SURVEY_DETAIL.png`为保存地图查询和实际估计导航轨迹，红圈为语义区域、红叉为安全接近点。完整图也在同目录。底图为已有先验地图，蓝线为估计反馈/TF，不是真值或新SLAM地图。

`FINAL_SUMMARY.json`记录182数组、ID/锚点/观测保留和重载0新帧的核验。29为得到连续观测支持的箱体区域假设，不是独立箱堆真值计数。区域暂态/重复仍存在。

保留失败：巡场01因SCAN_TIMEOUT中断；重载02最近目标接近点被拒绝，未执行。03选择安全可达的远端目标，未降低门控。扫描长时间交付余量、近目标接近点和全仓覆盖仍待推进。

原始1637文件manifest与141MB归档已在原工程data/cloud_warehouse/vision_map_20261216/persistent_region_trial逐项校验；此目录只选关键JSON、图和脚本，未放完整原始RGB-D。脚本带固定历史CASE，勿原样重复启动。详细报告docs/PERSISTENT_SEMANTIC_MAP_20261216.md。
