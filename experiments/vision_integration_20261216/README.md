# 2026-12-16 新视觉集成与表面区域关联

本目录是关键摘要和配对图，不是完整云镜像。原始数据及源代码归档保存在本地`data/cloud_warehouse/vision_map_20261216`，云端副本在`/home/admin/jetbot-warehouse/vision_map_20261216_01`，校验信息见PROVENANCE.json。

- 新视觉版本8584d64、九类合成增强候选e076a11e…，仍是实验候选，未替换八类默认权重。
- 有头原生采集03两个逐目标任务成功，68帧同步RGB-D与采集时刻估计TF全部导出，无真值输入。
- 表面区域地图14个假设，7个至少3次观测；图像track变化和暂时离开视野后，初始两处箱体区域仍关联回原地图ID。不能把14个假设当14个已核实物体。
- ROS隔离重放首版67/68，暴露RGB-D待齐队列被后帧越过的问题；修正后故意延迟首帧深度，68/68、0错误，ID/类别/观测次数一致，28组点云/外观数组逐值完全一致。
- 地图可以保存/加载，发布独立`/semantic/objects/surface_map`，固定`navigation_input=false`，没有发布速度或TF。**未接入任务管理器执行，未完成单纸箱级身份验收。**
- 关联方法是深度连通表面、HSV外观辅助和三维重叠，不是完整ConceptGraphs，也没有实例分割或CLIP。一个检测框可能包含多个箱子，当前身份粒度只能称检测表面区域假设。

NATIVE_ASSOCIATION_REVIEW.png和NATIVE_SURFACE_MAP.png是本轮实际数据。HISTORICAL_NINE_REVIEW.png来自旧09重推，位姿含显式插值，不能和本轮精确采集TF混为一组。
