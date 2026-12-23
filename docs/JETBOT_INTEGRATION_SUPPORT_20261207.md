# 等待视觉/PPO修改期间的集成工作

用户已自行转发v3反馈。本轮先完成不依赖新权重的离线数据、地图存储、坐标与可见性诊断；没有再次发送消息、推送GitHub或启动仿真。

## 实际完成

1. `tools/semantic_mapping_io.py`增加离线RGB-D读取器：检查导出文件摘要、时间顺序、320×240图像/深度/内参对应关系、光学Z深度单位和刚体变换；拒绝真值来源、相对坐标冒充map及缺少校验的文件。09已有43帧逐帧读取检查通过。
2. 支持布尔实例mask回投到map中的观测表面点云，保留无效深度，不补成自由空间。不生成mask，也不把矩形框当实例mask；当前没有在实际实例上运行点云融合。
3. 增加相对首帧算法坐标与map之间的桥接。09真实估计位姿43帧转换再恢复，最大矩阵元素差1.7763568394002505e-15。这是数值坐标闭环，不是定位或语义物体精度。结果在`semantic_io_validation_01/pose_bridge.npz`和`RESULT.json`。
4. 增加实验物体地图归档保存/加载接口，保留ID、表面点云、特征模型、归一化特征、观测时间与坐标来源，检查数组摘要。仅用明确标记的合成fixture验证坐标恢复、ID保存、重复ID/错误来源/篡改拒绝。**没有从实际录制生成可靠物体地图，也没有跨视角关联验收**。归档固定`navigation_input=false`、`validated_physical_identity=false`，不能直接给Nav2使用。
5. 修复导出器对稀疏probe文件的过度依赖：后续若已记录完整采集时刻TF，缺少probe也能导出；没有完整TF时仍要求时间包围、禁止外推。记录来源为truth的变换被拒绝。
6. 修复原管理器的tmux环境继承缺口：启动壳与`__run`子进程都显式设置已有USD运行路径，子进程在ROS环境初始化后再次设置。云端以清空PYTHONPATH/LD_LIBRARY_PATH的admin环境做只导入探针，输出USD_RUNTIME_PROBE_OK。`bash -n`通过。未启动仿真，未覆盖云端稳定管理器；完整启动复测仍待下一轮。

## 新增可见性证据

`tools/audit_target_visibility.py`使用历史选定目标附近的一条**估计三维表面点**，配合43帧估计位姿、真实光学外参和同期深度，投影到原始图像。结果`visibility_09_01/VISIBILITY.json`与`VISIBILITY.png`：31帧在画面内且投影邻域深度一致，12帧在画面外。

尤其在最后附近观测12.69sim之后，13.29–18.69sim连续10个采样帧，该点仍在图像内，深度残差约0.025–0.059m；之后才多次从图像上边界离开。此证据不支持“最初丢失完全因为已经出视野”的解释，有助于把检测/短期跟踪变化与后续边缘可见性分开。

限制：这是历史可见表面点，不是完整对象或物体中心；深度一致不证明类别/实例一致，单点出画面不等于整个箱子不可见。位姿来自旧稀疏日志插值，转向时存在前述约0.114m变换一致性差，不能当成精确遮挡真值。邻域深度0.2m容差只是诊断参数，不是导航放行或模型合格门槛。不能由此宣称已经证明所有漏检原因。

## 接口用法

笔记本在集成worktree执行，只读历史录制，不发布ROS/速度：

```bash
/usr/bin/python3 -m unittest discover -s tools/tests -v
/usr/bin/python3 tools/audit_target_visibility.py \
  --dataset /home/liswnux/isaac-go2-ros2/data/cloud_warehouse/jetbot_integration_20261207/conceptgraphs_input_01 \
  --task /home/liswnux/isaac-go2-ros2/data/cloud_warehouse/jetbot_integration_20261207/crossview_evidence_09/artifacts/crossview_20261207_09/semantic_tasks/box_trial_execute_09.json \
  --output /tmp/visibility_NEW_UNIQUE
```

API中`algorithm_pose_sequence(dataset)`返回算法相对相机位姿和`T_map_algorithm`；后者必须保留，在算法结果持久化时使用一次。不能对已在map的对象再次应用该变换。

`save_object_archive(new_directory, objects, T_map_algorithm, provenance)`中的每个对象需有上游算法给定的`object_id`、`class_name`、真实mask回投的`surface_points`、`visual_feature`和`observation_stamps`。provenance需声明algorithm、source_dataset、feature_model、uses_robot_truth=false和uses_usd_object_labels=false。这个API不负责猜ID或将不同算法产生的ID合并。

## 验证与后续

14项离线测试通过，覆盖位姿插值/精确TF来源、光学轴、投影、坐标恢复、真实文件摘要检查、地图存取和拒绝错误输入；地图归档测试是合成fixture，不计为实际建图实验。43帧真实录制读取与坐标闭环是独立数据验证。本轮未改视觉/PPO权重、导航足迹、TTL、置信度或速度门参数；原始暂存区不动。

后续拿到新输出后，先将mask/特征接入此离线链路，对比旧/新输入的重复建点、错合并和重新观测情况，再采集巡检数据做地图保存—加载—语义查询—导航。仍缺分割/外观特征前端与ConceptGraphs隔离依赖，完整算法尚未运行。末段朝向暂缓。
