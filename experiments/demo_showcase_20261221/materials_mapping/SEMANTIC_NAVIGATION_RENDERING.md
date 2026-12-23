# 新语义导航录像合成入口

12月23日已用新 CASE `demo_semantic_phrases_20261222_02` 完成合成：`native02/SEMANTIC_NAVIGATION_4X.mp4`，17.75秒、1600×900、H.264；213帧全帧解码通过。真实观察者原图640×360，右侧原比例展示。不是此前历史轨迹影片的替代来源。

在笔记本工作树运行：

```bash
/usr/bin/python3 experiments/demo_showcase_20261221/materials_mapping/render_semantic_navigation.py \
  --case /完整的新CASE解压路径/demo_semantic_phrases_20261222_02 \
  --survey-map /已保存语义地图路径/survey_map \
  --task-id execute_far_heap \
  --preview-id preview_far_heap \
  --output /tmp/semantic-navigation-showcase-new
```

输出目录必须不存在。脚本只读取本地文件，不连接 ROS、不发消息或速度、不修改原始录像。

输入 CASE 需要包含 `semantic_tasks.jsonl`、`semantic_tasks/{execute_far_heap,preview_far_heap}.json`、`localization_probe.jsonl`、`map/{map.pgm,map.yaml}`、`CASE.json`、`observer_video/frames.csv` 及其原始 JPEG。保存地图需要包含 `NAVIGATION_REGIONS.json`。

视频仍为 1600×900、12 fps、4 倍仿真时间，左侧展示绑定后的先验地图、已保存箱堆区域、本次真实初始规划、目标箱堆及其安全观察点、当前已发生估计轨迹；右侧是原始跟随观察者画面，保持原图宽高比。目标、规划及路径长度只在真实 `SELECTED` 事件后展示，成功状态和最终误差只在真实 `SUCCEEDED` 事件后展示。

剪辑仅使用该任务真实 `NAVIGATING` 到 `SUCCEEDED`，前后各最多保留 0.5 仿真秒。要求结果 `passed=true`、原生 action 状态为 4、任务事件顺序与结果一致，预览和执行选中相同区域、执行绑定同一预览、保存地图与 CASE 规划栅格 SHA 一致。原始录像须覆盖真实运动段，结束停车时最多允许缺少一个2.5Hz观察采样间隔（0.4仿真秒），该区间保持已完成末帧并明确标注，成功状态只由真实事件确认。本次末帧86.470s、成功86.750s，相差0.280仿真秒；没有补造图像。缺失或失败时打印明确错误并退出，不生成“成功”视频，不从其他 CASE 拼接。

`frames.csv` 的 `requested_sim_s` 不是精确图像采集时间，`completed_sim_s` 也只说明文件完成可用。每个动画时刻只选择已完成图像中请求时间最新的一张，防止异步乱序完成引起画面倒退；画面显示请求时间、完成可用时间和已可用年龄。不得据此宣称 RGB、TF 或传感器严格同步。轨迹同时要求日志记录和 `map -> chassis` TF 的 stamp 不晚于动画当前时刻。

输出视频、4阶段 PNG、逐帧时间审计、源文件 SHA、校验结果与素材 manifest。原始 JPEG 不覆盖、不重新保存；原始录像需要作为单独来源证据保留。
