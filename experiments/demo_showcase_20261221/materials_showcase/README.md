# 路演展示补充素材

- `boards/SYSTEM_CLOSED_LOOP.{png,svg}`：当前系统链路与分工边界。
- `boards/SEED_LAYOUT_GALLERY.{png,svg,json}`：真实种子1001/2001/3001布局，区分生成成功与导航通过；3001和实际CASE布局核对。
- `boards/LOCALIZATION_SAME_INPUT.{png,svg}`：历史同输入定位对照；原始评分、CSV和图在`localization_sources/`。此附录显式用真值离线评分，真值不进入算法或导航输入。
- `boards/EVIDENCE_CONTACT_SHEET.{png,svg}`：六张证据总览；各原图在对应素材目录。
- `reel_native/WAREHOUSE_DEMO_REEL.mp4`：有章节、日期与来源标签的无声演示总片；实测原生录像和历史数据回绘明确区分，不冒充一次连续实时运行。
- `reel_native/CHAPTERS_AND_VERIFICATION.json`：准确章节时间、源SHA和完整解码核验。
- `讲解提纲与答辩口径.md`：讲解顺序、PPT选图和常见追问，保留当前局限。
- `render_native_b.py`：新B封路同CASE原生录像合成入口，必须实际到达且安全门正常才生成成功片；没有用历史记录替换失败记录的分支。

生成静态图：`MPLCONFIGDIR=/tmp/jetbot-demo-mpl /usr/bin/python3 materials_showcase/build_boards.py`；输出目录须不存在，不覆盖已发布素材。总片用`build_reel.py --output 新目录`。使用现有Python/图形库，不安装软件或驱动机器人。

图示不构成算法总体性能结论。定位图的单条离线重放、最新静态DWB未收敛、PPO种子缺测停车、未知货架排号拒绝等限制均保留。

`experiment_matrix/EXPERIMENT_COVERAGE.{png,svg,csv,json}`提供按日期/具体用例的覆盖表，原始PPO和附加预检变体分开，不混算总体成功率。`current_contract/`包含本次真实CASE、相机与传感器契约及控制参数摘要；注意执行器保护半径、Nav2规划半径和扫描净距是不同字段。

新动态B实录`native_b/DWB_B_NATIVE_REPLAN_4X.mp4`已成功核验：22.50秒、270帧，status4，估计误差4.01cm。估计触发30.15s，首替代路径30.55s，0.40s只是路径发布时差。旧reel目录保留初版历史B章节版本，主展示选择reel_native版本。
