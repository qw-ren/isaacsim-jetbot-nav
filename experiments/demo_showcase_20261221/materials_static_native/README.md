# 12月23日原生第三人称静态障碍录像

`ppo/OBSERVER_NATIVE_4X.mp4`：原始V67 PPO，本次真实运行成功、status4、估计到点误差4.12cm，安全门无fault，正常结束发零。4倍速/4.1秒/1280×720，原图640×360，2.5Hz仿真采样，仅保持已完成图像、放大与字幕；不对运动进行插帧或替换。

`original_pair/ORIGINAL_NATIVE_PAIR.{png,svg,json}`：同一次原始配对的完整结论。六项一致性核验通过。原始DWB绕过纸箱后停在目标附近15.04cm，末段持续微小角速度，原生status6/Failed to make progress，安全门无fault并正常发零。不能删去失败、以历史成功顶替或把失败停止时间当到达耗时。

`encode_native.py`默认只生成原生通过案例的成功录像，拒绝未到达。`summarize_pair.py`同时保留通过与失败；只读估计反馈和原门控，不读真值，不发布ROS消息。

独立复验DWBGrid13仅改vtheta_samples=13，其余原参数/目标精度/门控不动。若通过也必须标记DWB采样调整版，不混同原始配对基线。

## 独立采样复验结果

DWBGrid13于12月23日完整结束：status6，估计位置误差0.034549m、末段yaw约-0.075899rad（目标0，原要求0.05rad），仍Failed to make progress。门控无fault、结束发零。单次位置接近不等于任务通过；未为它生成成功录像。停止追加调参，保留DWB_GRID13_RESULT.json和完整原始归档。
