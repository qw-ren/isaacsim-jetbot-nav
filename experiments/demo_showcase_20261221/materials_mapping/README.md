# 巡场构建语义地图：可用于路演的历史实验可视化

这段素材由 **2026-12-16 已完成的 `region_survey_20261216_02` 原始实验记录按时间重绘**，不是 12 月 22 日的实时屏幕录像。左侧底图是既有几何先验，机器人巡场累积的是 RGB-D 语义层；不能称为本轮新建了占据栅格 SLAM 地图。

## 素材

| 文件 | 内容 |
|---|---|
| `generated/SEMANTIC_MAPPING_HISTORY_4X.mp4` | 1600×900，H.264，12 fps，39.33 秒，约 4 倍仿真时间；适合在 PPT 插入视频 |
| `generated/STAGE_01.png` | 仿真 18.82 秒，5 个确认区域，28 帧已采集 |
| `generated/STAGE_02.png` | 仿真 65.89 秒，12 个确认区域，113 帧已采集 |
| `generated/STAGE_03.png` | 仿真 112.96 秒，22 个确认区域，198 帧已采集 |
| `generated/STAGE_04.png` | 仿真 160.03 秒，29 个确认区域，281 帧已采集 |
| `generated/TIMELINE_AUDIT.jsonl` | 视频全部 472 帧对应的原始 RGB 文件、采集 stamp、当时可用轨迹、当时已确认区域 ID |
| `generated/SOURCE_MANIFEST.json` | 使用到的原始记录和全部 281 张 RGB 的相对路径、字节数、SHA-256 |
| `generated/VERIFICATION.json` | 编码、尺寸、逐帧解码检查和素材含义 |
| `generated/MANIFEST.json` | 生成素材的字节数、SHA-256 |

地图上橙色点是同类箱堆的可查询表面区域，**29 不代表 29 个独立纸箱**。此次巡场覆盖北侧双通道及其连接路线，不能称为全仓所有目标均已覆盖。右图保留原始检测结果，包括当时模型的误检、边缘框和低置信度框，没有借助 USD 真值重新修正检测。相机在转向中出现地板或墙面是原始数据本身。

## 时间与数据约束

- 原始采集数据位于 `data/cloud_warehouse/vision_map_20261216/persistent_region_trial/extracted/`：`persistent02/{survey_map,frames}` 与 `cases/survey02`。
- 左侧轨迹只读取 `localization_probe.jsonl` 中估计的 `map -> chassis`。每个点的探针记录 stamp 和 TF stamp 都不得超过动画当前时刻；不读 `truth_trajectory.jsonl`。
- 语义锚点是在线地图实际保存的冻结锚点。脚本验证其保存的观察位置等于该区域第三次真实观测相机位置，并核对每条观测在 `ASSOCIATIONS.jsonl` 中的实际记录。
- 区域只在第三次观测及其 RGB-D 数据可用后显示。区域未确认前，不显示该区域。脚本不读取最终融合点云或最终几何数组，不把未来点云提前画进地图。
- 右侧只显示当前时刻之前已可用的一帧实际 RGB，并使用该帧记录的检测框。采用保持上一帧的方式，不生成中间画面、不合成额外检测。
- 当前画面计数只按当前时间累计；没有把最终区域数提前写进动画。语义层和轨迹均不是物体位置真值或定位精度评估。
- 保存地图后重新加载并执行语义导航的证据由其他素材提供。本片结束于巡场语义层累积完成，不伪造地图重载或导航的画面。

## 离线复现

在笔记本的项目工作树中运行，使用现有系统 Python，无需安装软件，不连接 ROS、不发布任何消息、不驱动机器人：

```bash
/usr/bin/python3 experiments/demo_showcase_20261221/materials_mapping/render_mapping.py \
  --output /tmp/semantic-mapping-showcase-rebuild
```

输出目录必须不存在，以避免覆盖已有成果。数据根目录改变时使用 `--data-root` 指向包含 `persistent02` 和 `cases` 的解压目录。依赖为现有 OpenCV、NumPy、Pillow、PyYAML 和系统 Noto CJK 字体。优先使用现有 H.264 编码器，只有编码器不可用时才尝试已有 `mp4v`，不安装任何依赖。

讲解建议：“机器人先在已有几何地图上巡场，把多次 RGB-D 观察关联成稳定的箱堆区域。语义地图可以保存；后续加载地图，就能根据自然语言选择目标区域并规划到安全观察点。”
