# B 类行进中封路：重规划展示素材

`generated/DWB_B_REPLAN_HISTORY_4X.mp4` 是原生 DWB 历史成功用例 `ppo_native_Bdwb_20261221_01` 的时间回绘，1600×900、H.264、15 fps、4倍仿真时间，含3秒事后结果卡，总长26.53秒。不是第三人称实录，也不代表PPO通过B。

- 原资产纸箱封路：sim 29.05秒，估计位置触发，不使用机器人真值、不改写地图、不传送机器人。
- 首条进入替代通道的已记录全局路径：sim 30.15秒。1.10秒是该路径发布时间与资产插入事件之差，不是端到端避障反应时延。
- DWB完成：原生 status=4，估计终点误差0.04858436m，门控无fault。
- 每帧只显示该时刻已经发布的规划路径与已发生的估计轨迹。最终结果没有精确终端事件stamp，因此仅在事后汇总卡显示成功，不提前显示。
- 原始数据仍保存在本机 data/cloud_warehouse/ppo_review_20261221/DWB_B_01；不是本轮新增实验。

重建（笔记本）：

```bash
/usr/bin/python3 render_replan.py
```

`SOURCE_MANIFEST.json`记录原始数据SHA；`TIMELINE_AUDIT.jsonl`记录逐帧所用路径/反馈时刻；`VERIFICATION.json`记录全部398帧解码及无未来数据检查。四阶段PNG可直接用于PPT。
