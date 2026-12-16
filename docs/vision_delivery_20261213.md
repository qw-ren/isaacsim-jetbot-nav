# 仓库视觉成果交付与导航对接（2026-12-13）

本页从仓库根目录执行命令。九类模型属于实验候选；正式八类模型仍是 `perception/weights/obstacles_best.pt`。已完成的是仓库货架通道中的 Nav2 路线、RGB-D 感知发布、二维对象图和证据采集；指定箱子跨视角身份及到达判定尚未闭环。

## 交付文件

| 内容 | 仓库路径 | 用途 |
| --- | --- | --- |
| 正式八类模型 | `perception/weights/obstacles_best.pt`、同名 manifest | 现有部署默认值 |
| 九类人工数据候选 | `perception/weights/warehouse9_candidate_last.pt`、同名 manifest | 对照实验 |
| 九类合成增强候选 | `perception/weights/warehouse9_synth_candidate_last.pt`、同名 manifest | 仓库路线实验所用模型 |
| 人工确认数据 | `experiments/vision_quality_data_20261208/human_review_export_20261209_v2.tar.gz` | 182 帧人工标注，137 帧训练池、45 帧反馈路线 |
| 新路线抽查 | `experiments/vision_quality_data_20261208/aisle_validation_20261211/reviewed_20_frames_20261211_v2.tar.gz` | 20 帧、108 框修订版；原始完整 JSON 也在同目录 |
| 长路线证据 | `experiments/vision_quality_data_20261208/aisle_validation_20261211/evidence.tar.gz` | 云端 55.23 米运行原始证据 |
| 短路线证据 | `experiments/vision_quality_data_20261208/aisle_validation_20261211/stack_smoke_20261213/evidence.tar.gz` | 云端 18.30 米运行原始证据 |
| 实验代码与报告 | `experiments/vision_quality_data_20261208/` | 标注导出、评测、路线审计、抽查与跨视角诊断 |
| 云端启动副本 | `deployment/warehouse9_cloud/` | 本次云端配置和启动命令快照；含绝对路径，迁移时需调整 |

权重 SHA256（类别顺序见 manifest）：

| 模型 | SHA256 |
| --- | --- |
| 正式八类 | `367994e796f76c875eebccb018141e71af8c04b1dcbe25a26f8d428abf134a3d` |
| 九类人工候选 | `c3cfa02471c4aac2172be474481de06464f83f31d0f1f2ff309aa7eda4cd72b6` |
| 九类合成增强候选 | `e076a11e921f7b9a5286a29718019c4858dcaa44c5fe1de36f5dcd7c84d7bce1` |

九类 ID 0–8 依次为 `shelf, wall, box, pallet, barrier, cart, sign, person, forklift`。修改权重时必须同时使用相同类别顺序；加载器会核对 manifest 与实际权重 SHA256。

```bash
python3 - <<'PY'
import hashlib, json
from pathlib import Path
for p in Path('perception/weights').glob('*.pt'):
    m = json.loads(p.with_suffix('.manifest.json').read_text(encoding='utf-8'))
    assert hashlib.sha256(p.read_bytes()).hexdigest() == m['sha256'], p
    assert p.stat().st_size == m['size_bytes'], p
    print(p, m['status'] if 'status' in m else 'existing deployment', m['classes'])
PY
tar -xzf experiments/vision_quality_data_20261208/human_review_export_20261209_v2.tar.gz -C /tmp
tar -xzf experiments/vision_quality_data_20261208/aisle_validation_20261211/reviewed_20_frames_20261211_v2.tar.gz -C /tmp
python3 perception/tests/run_all.py
```

抽查中 `rgb_00082.png` 的新增大框已按用户确认由 `box` 改为 `wall`，修订记录位于 `reviewed_20261211_v2/CORRECTION.json`（压缩包内）。20 帧为模型辅助复核，不能把其匹配率视作独立泛化准确率；另有 84 帧未复核。候选模型的训练、反馈路线近重复、货架召回变化和未覆盖类别见 `experiments/vision_quality_data_20261208/RESULT.md` 与 `aisle_validation_20261211/reviewed_20261211_v2/RESULT.md`。

## 单图推理与 ROS 运行

按 `perception/requirements.txt` 安装兼容的 Python、PyTorch、Ultralytics 依赖；云端已验证的推理环境为 Ultralytics 8.4.211、Torch 2.8.0+cu128。单图九类候选示例：

```bash
python3 perception/scripts/demo_detect.py \
  --source /absolute/path/to/rgb.png \
  --config deployment/warehouse9_cloud/perception_ros_candidate.yaml \
  --weights perception/weights/warehouse9_synth_candidate_last.pt \
  --device cpu --no-show
```

ROS2 Humble + Isaac Sim 仓库导航须具备 PR #6 的地图、FAST-LIVO2/Nav2、同帧 RGB-D、CameraInfo 和采集时刻 TF；底座安装细节见 `docs/planar_perception_handoff.md`。当前云端已有视觉包路径 `/home/admin/atongmu_deploy_20261120/vision/`，运行脚本原样保存在 `deployment/warehouse9_cloud/`；`perception_ros_candidate.yaml` 的 `detector.weights` 指向 `/home/admin/datasets/warehouse9_runs/real_synth120_adamw_fixed20/weights/last.pt`，其 SHA256 与仓库内合成增强候选一致。新服务器需改成仓库权重的绝对路径，并调整启动脚本中的虚拟环境、`ROS_DOMAIN_ID`、stage 和 case 路径。原有 `ros2_ws/src/atongmu_perception_ros/config/perception_ros.yaml` 保持八类默认值。

```bash
source /home/admin/go2-warehouse/nav_stage2/cloud/warehouse_stage2/nav_env.sh
export ROS_DOMAIN_ID=51
export PYTHONPATH=/home/admin/atongmu_deploy_20261120/vision/perception:${PYTHONPATH:-}
source /home/admin/atongmu_deploy_20261120/vision/ros2_ws/install/setup.bash
ros2 launch atongmu_perception_ros jetbot_planar.launch.py \
  config_file:=/home/admin/datasets/stack_smoke_20261213/perception_ros_candidate.yaml
```

该命令对应现有云端部署，不会仅靠本仓库独立启动 Isaac Sim。复用 `deployment/warehouse9_cloud/start_candidate_vision.sh`、`start_capture.sh` 或 `aisle_validation_20261211/{run_trial.py,route.json}` 时，先换新 case 名、stage 路径并核对 `map_sha256` 与路点；脚本会拒绝已有 case。不要覆盖原实验。视觉输出是 `/perception/detections`、`/perception/annotated_image`、`/perception/objects_2d`，短期地图是 `/semantic/objects/map_2d`。`stack_smoke_20261213/TOPIC_PROBE.json` 是实际实时话题探针结果。

## 云端证据与复核

长路线 case：`/home/admin/jetbot-warehouse/artifacts/warehouse_validation_20261211_01`；短路线 case：`/home/admin/jetbot-warehouse/artifacts/warehouse_visual_stack_20261213_01`。证据已放入仓库，云端原始 case 仍可核对。两份证据包 SHA256 分别为 `b44d1c5e2a2547a1dca857379f4f848750bc70356218573d68ed23cf612d8e2a` 与 `8f24ebb668fc53eda1c1bdb3e2562d95e46640f1b5a5dbb97f6f0bf31bf982be`；旧标注包为 `d383a6e894e00cda912b3e6b48a9553d02e6e1970fcaeeded9001be2385bd0a3`，20 帧修订包为 `2d7e54962b665e8e5f1b7d664319a85b8851c676b98ebeb2820b8425d60fe0a5`。可用 `sha256sum <file>` 复核后用 `tar -xzf <file> -C <empty-dir>` 展开。

短路线在货架通道往返，两项 Nav2 任务成功，18.30 米、41 组原始 RGB-D，10/10 证据检查通过；视觉实时探针获得 15 条带框图与 15 条诊断。修复后云端视觉测试 75 通过，本地完整测试 89 通过。详细限制和原始统计见 `aisle_validation_20261211/{RESULT.md,PLANAR_JUMP_GUARD_20261213.md,stack_smoke_20261213/RESULT.md}`。云端部署前备份位于 `/home/admin/datasets/vision_code_candidate_20261213/`。

## 目标导航集成位置与验收边界

视觉代码在本 PR 的 `perception/atongmu_perception/`；ROS 发布节点在 `ros2_ws/src/atongmu_perception_ros/atongmu_perception_ros/perception_node.py`；对象地图节点在同目录 `planar_map_node.py`。导航底座在团队 PR #6 对应的云端 `/home/admin/jetbot-warehouse/code_deploy_20261120`。PR #7 是独立的三维真值语义导航。团队另有 Git 分支 `integration/jetbot-pr8-pr9-20261126`，其中 `ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/vision_mapper.py` 和 `planar_objects.py` 已实现二维视觉消费者与同类 0.45 米空间关联、45 仿真秒/90 墙钟秒记忆；`manager.py` 从 `/semantic/objects/visual_map` 查询并预览接近点。该分支基于本 PR 的旧视觉提交，尚未纳入此次九类候选及跳变修复；当前检查的云端部署路径也未发现它的实际运行版本。具体核对见 `docs/vision_interface_audit_20261213.md`。

已有集成分支的实际链路为 `/perception/objects_2d` → `VisionMapper` → `/semantic/objects/visual_map` → `manager.py`；`/semantic/objects/map_2d` 是本视觉模块自己的五秒缓存，协议不同，不能接到任务管理器。集成配置生成器 `ros2_ws/src/jetbot_semantic_nav/tools/make_visual_map_config.py` 目前读取默认八类 YAML，即使改用九类权重也只筛选前八类；其地图层还不接纳 `forklift`。若任务要求叉车导航，需由集成分支维护者修改类别策略并验证。`object_id`/`track_id` 仍仅是短期跟踪标识；1.5 米跳变保护不产生永久身份。PR #7 的 `/semantic/objects/observations` 是三维盒子协议，不能直接送入本二维观测 JSON。协议与字段见 `docs/planar_perception_handoff.md`。

最终目标验收需在新货架路线选定一个箱子，转弯、短时遮挡和重新出现后证明仍指向同一实例，并检查接近点相机可见性、目标位置和到达事件。当前五帧重推只说明候选改善了部分可见目标的检测，不能证明跨视角身份或已到达；证据在 `experiments/vision_quality_data_20261208/crossview_recheck_20261213/`。
