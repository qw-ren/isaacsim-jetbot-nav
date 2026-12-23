# 结课 Demo 与 PPT 素材（12月23日整理）

优先打开同目录`展示入口.html`，或播放`materials_showcase/reel_native/WAREHOUSE_DEMO_REEL.mp4`（2分17秒，无声，有章节）。12月23日新语义导航与新动态B封路均已取得原生实录；建图和12月21日静态配对明确标注历史回绘。旧素材和失败记录保留。

## 推荐展示顺序

|顺序|素材|时长|展示重点|
|---|---|---:|---|
|1|materials_mapping/generated/SEMANTIC_MAPPING_HISTORY_4X.mp4|39.33秒|巡场时，真实RGB检测＋深度＋估计TF积累可用箱堆区域|
|2|materials_language/LANGUAGE_EQUIVALENCE.png|静态图|14种最近/最远表达选同一区域，4项边界请求拒绝|
|3|materials_mapping/native02/SEMANTIC_NAVIGATION_4X.mp4|17.75秒|12月23日同次真实导航＋原始第三人称画面，保存地图重载并到达|
|4|materials_static/generated/STATIC_PPO_DWB_HISTORY_4X.mp4|12.40秒|同场景、同先验、同限速和安全门，原始PPO与DWB都绕箱到达|
|5|materials_showcase/native_b/DWB_B_NATIVE_REPLAN_4X.mp4|22.50秒|12月23日真实封路＋当时路径＋同次跟随实录，DWB换通道到达|

上述四段视频总长约92秒，全部H.264、1600×900、4倍仿真时间。各视频目录都有4张阶段PNG，PPT可直接使用；语言与种子图还提供SVG。建议加讲解后控制在2–3分钟。地图的几何底图来自既有先验，新增的是视觉语义层；箱堆区域不是独立纸箱身份或真值物体数量。

## 原生功能证据

- 建图：12月16日实际巡场67m、返回原点；281帧RGB-D观测，29个≥3次观测确认区域。影片仅在第三次真实观测之后显示冻结锚点，不读未来点云。
- 语义重载：12月23日新会话“去离我最远的那堆箱子”选0029区域，规划26.219m、SUCCEEDED/status4、估计接近点误差3.38cm，结束停用、安全门无fault。原始观察者217帧，成片使用177张；末帧距成功事件0.280仿真秒，明确标注保持末帧，成功由任务日志确认。估计误差不是物体定位真值精度。12月21日历史片保留在materials_semantic_history。
- 小模型：已有中文预训练编码器＋训练语义槽/意图头；地图区域按可见表面点欧氏距离排序。18句是本批离线检查，不是泛化准确率。12月23日新会话4句真实路径预览通过、4项边界拒绝，再实际执行最远箱堆导航成功。`materials_language/runtime02/RUNTIME_LANGUAGE_RESULTS.png`可用于PPT；本批小样例不代表任意语言泛化。
- 静态A：12月21日原始V67 PPO和DWB均原生status4，估计到点误差3.68/4.18cm、门控无fault。PPO没有附加速度预检。单次配对不能证明统计优越性；时间含末段朝向收敛，路程含估计抖动。
- 动态B：12月23日新实录仅DWB通过，估计到点误差4.01cm。估计触发30.15s，首替代通道路径30.55s，发布时差0.40仿真秒；只是日志中路径发布时差，不是端到端反应时延。新片同CASE、无地图改写/机器人传送/真值触发，末尾1.5秒为明确标注的结果汇总。12月21日历史片仍保留（4.86cm/1.10s），不混合两次指标。

## 种子场景与保留问题

`materials_seed/analysis/SEED_3001_PAIR.png`展示真实合并生成器的种子3001：两方案布局/资产AABB/地图/路线/模型几何和限速核验一致。原始PPO持续blind_hold，未到达；DWB到达，估计误差3.77cm，双方安全门无fault。它可作为能力边界和控制变量实验，不包装成PPO已过A/B/C。

种子1001首组目标落入当前底图占用区域，是本次实验配置错误，已排除性能比较；记录没有删除。`preflight_route.py`已用实际prior验证目标净距和连通区域，4个检查区分原错误与修正路线，不替代Nav2或实时门控。合并种子生成器的基础地图验证不能自动证明与当前实际导航工程组合后仍有效。

12月22日多措辞会话在实际执行前发生里程计桥接采样间隔约0.31s，触发桥接器原有停止输出，随后ODOM_TIMEOUT拒绝使能。不是模型选错目标，没有放宽保护。12月23日640×360/2.5Hz观察者低负载重试已成功，算法传感器及保护时限未修改；不能据单次结果证明显示负载是唯一原因。静态原始PPO录像已到达（4.12cm）；DWB复验绕过纸箱后，末段距目标15.04cm未持续收敛，status6/Failed to make progress，两者门控均无fault且结束发零。原始配对图见materials_static_native/original_pair；不把本轮DWB算作通过。独立DWB采样复验仅改vtheta_samples 20→13，估计位置误差3.45cm、末段yaw约-0.0759rad仍超过0.05rad要求，status6/无进展，安全门正常，已止损。不能只因位置进入范围便算导航成功，也不能据单次变化宣称通用改进。

## 数据、复现和当前边界

各子目录提供可复现Python脚本、来源SHA、逐帧时间审计和全帧解码核验。导航/建图/控制素材不用真值轨迹或USD物体身份标签；新增定位精度附录只在离线评分时使用真值，明确不输入算法、导航或PPO。

- 种子原始完整数据：本机 data/cloud_warehouse/demo_showcase_20261222/ARCHIVE_SEED.tgz，47,599,047字节，SHA256 `6187d2a8209cc51ff93bc34a26885cf7e3652378706211c5ab279fd2bf62afe8`，739文件已逐项校验。
- 其余历史原始数据仍在 data/cloud_warehouse/ppo_review_20261221 与 vision_map_20261216。素材包只包括图、视频、小体积结果、重建脚本和来源清单，不重复打包全部原始传感器数据/模型环境。
- 语义重试完整CASE已取回：ARCHIVE_SEMANTIC_RETRY.tgz，37,459,426字节，SHA256 `b9fc6e3aa26c515b5a6912666d1989973dc7bf78221c9685ff9cc76c4d574cdd`，423文件逐项核验。静态原始配对499文件已取回逐项SHA校验，ARCHIVE_VIDEO_TODAY.tgz 32,744,478字节，SHA256 `bcc2941a17b6a27a42c7be496c402b72a284b613a8cc8fbe6151a4d7d27082b6`。原始PPO第三人称片在materials_static_native/ppo/OBSERVER_NATIVE_4X.mp4（4.1秒）；DWB未通过，本包不为其生成成功录像。PPO复杂种子缺测恢复、PPO的B/C通过仍未解决，C不作为已完成能力展示。
- 原安全门、速度限制、watchdog与模型检查保持；未训练、安装、操作电源或推送GitHub。

## 本轮原生静态录像补充

`materials_static_native/ppo/OBSERVER_NATIVE_4X.mp4`是12月23日新运行的原始PPO绕箱实录，原始640×360放大至1280×720，只增加字幕、按仿真时间4倍速，不修改运动。`materials_static_native/original_pair/ORIGINAL_NATIVE_PAIR.png`和SVG/JSON保留同配置DWB末段未到达结论。此前12月21日两者均成功的历史对比片保留其日期和来源，不能顶替本轮结果。

## 展示时可直接使用的结论

- 已完成：真实RGB-D语义层巡场构建、保存、重载；有限支持措辞的目标选择、路径预览与实际导航闭环；原始PPO在本次静态纸箱用例绕行到达。
- 有成功证据：12月21日DWB静态绕箱；12月23日动态B封路换通道到达，新同次第三人称实录已核验。
- 仍需改进：PPO复杂种子缺测停车、动态B/C未完成证明；DWB末段位置与朝向稳定收敛；语言泛化及语义区域地图的广覆盖维护尚未充分验证。
- 本轮未调整到点阈值、watchdog、安全门或策略权重；没有训练、安装、操作电源或推送GitHub。云端自有实验已退出并停止输出。

## 本轮补齐的路演与PPT材料

- `展示入口.html`：离线浏览入口，视频、PPT原图、数据和讲解提纲均可直接打开，无外部资源。
- `materials_showcase/reel_native/WAREHOUSE_DEMO_REEL.mp4`：推荐总片，137.07秒，1600×900、H.264、15fps、2056帧全解码通过。包含10章节、明确来源日期，无声；不是单次连续运行。`CHAPTERS_AND_VERIFICATION.json`提供章节秒数和源SHA。
- `materials_showcase/boards/`：系统整体链路、三种种子布局、LIO/LIVO同输入对照、六图证据总览，均有PNG/SVG。
- `materials_showcase/experiment_matrix/`：七行按日期/具体用例的实验覆盖表，提供PNG/SVG/CSV/JSON，区分原始PPO与附加预检变体，保留失败，不混算成功率。
- `materials_showcase/localization_sources/`：10月29日历史同输入43.660m路线，FAST-LIO2/LIVO2/关闭图像消融的评分、轨迹与CSV。XY RMSE为11.23/1.49/3.98cm；原生IMU、0.5倍离线重放、单轨迹，不能称本次在线/真机性能，航向各指标也非全部改善。
- `materials_showcase/current_contract/`：本次真实CASE、相机标定、传感器及估计来源、参数摘要；线速度上限.8m/s、角速度.6rad/s、轮距.2802m、轮半径.1008658983m。Nav2规划半径.4m、CASE执行保护footprint .34m、scan_clearance .4m是不同字段，不互相覆盖。
- `materials_showcase/讲解提纲与答辩口径.md`：按总片顺序讲解、8页PPT选图建议，以及地图来源、跨视角区域、语言范围、PPO职责和误差口径的回答。
- 新动态B完整原始证据：ARCHIVE_NATIVE_B.tgz，67,539,085字节，SHA256 `8aa800751260a535a23d11c8e8190dd98956ef4e275b63948eabc256ac80a194`，470文件全部逐项核验；本地解压native_b，原始数据单独保留、不重复塞入展示包。

此次“素材收集完成”指上述展示所需视频、图表、CSV、来源和讲解入口齐全；不代表PPO B/C或所有场景功能已通过。云端自有实验均已停止，保持现有环境和电源状态，未推送GitHub。
