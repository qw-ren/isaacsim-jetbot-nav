# 仓储视觉改进记录（2026-12-07）

## 样例复核

反馈包 `TEAM_MODULE_FEEDBACK_20261207_v3(1)/vision` 的 09 同步图像与
`CROSSVIEW_09_INDEPENDENT_IMAGE_RECHECK.json` 表明：3.09、12.69、13.29、
13.89、25.89 仿真秒这五帧，用相同权重单独读取 PNG 的检测结果与在线结果逐字段
一致。12.69 秒原箱子局部框之外出现更宽的 `box` 框，随后外观和类别变化；
13.29 秒叉车部件出现 `barrier` 框，13.89 秒车轮附近出现 `pallet` 框。
这说明上述框和类别问题可在图像检测层复现；五帧不是总体误检率评测。

当前权重 SHA256 为
`367994e796f76c875eebccb018141e71af8c04b1dcbe25a26f8d428abf134a3d`，
类别顺序为 `shelf, wall, box, pallet, barrier, cart, sign, person`。
当前配置使用 CPU、`imgsz=640`、`conf=0.35`、`iou=0.5`；原始相机是
320×240，`imgsz` 是网络输入尺寸，不是采集尺寸。训练配置仍是 640×480 的
primitive 合成场景，镜头环绕目标，和当前仓储低位广角相机不同。
本地 `datasets/atongmu_obstacles/data.yaml` 只有 `box/cylinder/cone` 三类，
不能用于该八类权重的直接续训。

## 类别与训练样本

现有类别表把 `box` 定义为纸箱，`pallet` 定义为扁平托盘，`barrier` 定义为
挡板，`cart` 定义为推车。叉车没有独立类别。按这一定义，叉车车轮、车体和叉齿
不应标为 `box/pallet/barrier`；若业务需要识别叉车，应先与场景组确定新类别及
八类协议如何演进，再训练。货架上只露出边缘的真实纸箱是否标注，需要统一规则；
建议保留可辨识的局部框并记录可见比例，同时将无法辨识的局部图案标为忽略区。

下一批数据应来自当前 320×240 原始 RGB 图，保留采集 stamp、相机视角、光照和
遮挡信息；覆盖叉车各部件困难负例、货架箱体局部、转向连续帧以及无目标通道。
逐帧人工核对标签，按采集路线或场景划分训练/验证/测试，防止相邻帧泄漏。
用独立测试路线分别统计各类精确率、召回率、漏检和误分类，并单列截断/遮挡
子集；不要用五帧复现结果代替指标。收到这批带标注数据前，没有可信的新权重。

## 当前输出范围

现有权重为检测模型，只提供原图像素坐标 bbox，不提供实例 mask 或外观特征。
物体级建图如需 mask，集成侧可由独立分割器生成，按同帧 `detection_id` 关联；
mask 必须对应 320×240 原图，不能把 bbox 填充当成实例 mask。
`track_id` 只表示短期图像跟踪，未确认时为 `null`，不承担跨视角永久身份。

逐帧 `diagnostics` 使用 `atongmu.association_evidence` v1，保留
`navigation_input=false`、真实 `camera_frame_id`、原图 `image_size`，每项包含
`detection_id`、类别/置信度、bbox、stamp、确认后的 track ID、定位方法、
有效点数、定位结果及状态。新增 `quality_flags` 标记边界截断、深度不可用或
不足、地面假设和无法定位；`depth_iqr_m` 是框内有效深度的四分位距，
只能反映深度离散，不能当定位误差或正确实例证明。`objects_2d` 的导航输入
仍仅含成功定位且已确认的轨迹；检测诊断不可直接驱动导航。

## 复现与验收

在具备 Ultralytics、PyTorch 和 OpenCV 的环境，按现有配置逐张运行原图：

```bash
python perception/scripts/demo_detect.py \
  --source /path/to/vision/synchronized_frames/0001.png \
  --weights perception/weights/obstacles_best.pt --device cpu --imgsz 640 --conf 0.35 \
  --out /path/to/output/0001 --no-show
```

对 09 的五张指定原图重复执行并保留原图、标注图、`summary.json`、权重 SHA
及类别表；部署验收还需在真实相机链路录制同帧 RGB、深度、诊断消息和采集 TF。
本机没有 Ultralytics、PyTorch 或 OpenCV，未在本机重新推理或训练。
旧云主机上的隔离 ROS/Isaac 实测、同帧输出和遗留问题见
[云端视觉实测记录](../experiments/cloud_vision_20261207_01/RESULT.md)。
