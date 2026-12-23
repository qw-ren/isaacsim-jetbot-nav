> 当前录像、语义导航与新B实录均已取得最终结果，见[2026-12-23状态](PROJECT_STATUS_20261223.md)。下文按时间保存实验过程，不将其中“运行中”当实时状态。

# 12月23日 Demo 准备：2026-12-21 实时记录

优先级：原生 PPO 短程及 A/B 绕障、同配置 DWB 对照；保留现有语义区域地图保存/重载/查询导航。当前不录正式视频，不训练或放宽保护。短期不可解的问题保留失败证据并收缩演示范围，不用独立训练环境成绩代替原生验收。

## 新模型

收到 PPO_HANDOFF_20261221.zip，包 SHA256 `0a544792d192dbf39bdeb5cfa4d57015b3087e98d754a9a18b6d25d3c291633e`。21 个文件，SHA256SUMS 20 项均通过。本机与云端模型加载校验通过，模型 SHA256 `45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d`，20000步，契约 jetbot.ppo.local_v65.314。必须用配套314维编码，不能只换148维旧节点的权重。身份固定的6个runtime文件未修改。

原包位于 experiments/ppo_native_20261221/received；隔离运行时在云端 /home/admin/jetbot-warehouse/ppo_candidate_20261221_01。稳定 code 目录未覆盖。supervisor只新增受管理 PPO 子进程，PPO→proposal→mux→速度门→执行器链路不变。

## 当前验证

Domain52 无模拟器/无执行器的真实 ROS policy/mux/gate 7/7通过：disconnect、pause_clock、scan_cutoff、unknown_scan、reverse_clock、partial_scan、close_return。使用完整合成扫描及周期性合成缺测，**不是原生场景通过**。首次夹具路径错误导致 mux/gate未启动、超时，已修正夹具路径，保留 transport 首轮失败，第二轮 transport02 完整通过。

有头原生短程 ppo_native_short_20261221_01 已通过完整Nav2 status4，估计XY误差0.0469188m，gate无故障。82对齐快照/0缺TF；不是真值精度。640×360 观察视口，算法相机与传感器不变；BT动作确认超时沿用已验证1000ms，不改安全watchdog和5cm/0.05rad完成条件。

## 语义导航基线（12月16日历史结果）

67m双通道巡场、回原点，5段均Nav2 status4；地图保存后新会话关闭检测器，重新加载地图，以“到最远的箱子”查询安全接近点，26.219m路线status4、估计XY误差0.04078m。目标为箱堆/语义区域，不主张独立纸箱身份。已有路线图、原始RGB-D、CASE、地图与清单。今日尚未重跑。

现有限制：最近箱子曾因接近点无安全解拒绝；地图尚无可靠的移动/删除目标自动维护；扫描墙钟间隔接近既有0.8s门限，录屏前需检查负载。

## 演示方案（待原生结果选定）

1. 同路线/障碍触发/限速/地图/定位/保护配置，分别运行DWB与PPO。先A短程，再B重规划，C明确区分无路保护与局部避障。样本不足时只做配对案例，不宣称统计优越。
2. 单独演示巡场语义建图、保存、重新加载与中文目标导航，不要求PPO与语义任务在这两天内强行共用控制器。
3. 选成功、可复现且视角稳定的短片，整理路线/速度/保护状态/定位来源与语义地图图表。正式录像另行安排。

## A 配对回归与止损

近距离突发纸箱（中心[2.5,6]、估计x>1插入），PPO和DWB均status6，原预测距离门锁停。PPO首拒绝v0.771965/w-0.322179，sim5.33、扫描stamp5.229998685，最近回波1.12304m、1.5s弧线预测中心间距0.0138923m<0.4m；本机独立复算。该新scan与5Hz保持旧动作窗口有关，不能仅判定权重错误。

进一步只把触发改为x>0.25，PPO仍失败：首拒绝v0.710099/w-0.091565，sim4.91，最近回波1.44145m、预测间距0.386001m<0.4m。不是简单的全无效scan/TF失联；候选节点正常推理。提前触发的DWB完整status4成功，估计XY误差0.0429418m、gate无故障。同条件PPO失败，已得到可复现的控制器差异。暂不继续堆B/C，先定位动作与预测门的训练/部署约束差异。退出清理独立入口已在此PPO场景实测exit0；原交付runtime字节和身份保持。

已结束三轮完整原始备份COMPLETED_01.tgz，23323335字节，SHA cff0c6e4bd98244800506c172fba4bcebe72573d687fb211f4468ecb66503aa3，537文件本机逐项校验通过。范围包含真值评估日志，明确不用于策略输入。简图analysis/NEAR_A_PAIRED.png，失败配对诊断用，不能冒称绕障演示。

## 本轮收尾

5轮原生任务已结束，检查无tmux会话、run_sim/supervise/candidate/recorder/fastlivo残留，未操作电源。第二组全量原始归档COMPLETED_02.tgz，19358452字节，SHA a3f418362e663d35de9a6dd07dd079bdf38c3ce3d9fe34626f906e1872d5401f，371文件逐项验证。共两档908文件已本机核验。第二组正确记录CASE中的selected_control_source；原始模拟器truth仅评估、recorder无truth订阅。

下一步只围绕PPO输出与现有1.5s预测门适配做有界排查：确认训练是否使用同一轨迹预测约束，评估proposal侧更保守的速度预检是否能让模型继续选方向、同时保留原门。若采用预检需独立命名“PPO+速度预检”，不能冒充原始PPO，也不能修改原计算stamp/放宽watchdog/自动rearm。尚未实现或验证该预检。短期不补训，不继续堆B/C样本；语义Demo复用已成功持久地图链路，正式录像仍未开始。

精选素材：analysis/early/Aearly_PAIRED.png 是同条件DWB绕过、PPO停下的实际轨迹/速度；此前语义survey/far_summary图可用于语义部分汇报。未以单次配对宣称统计优越。

## 继续：保守速度预检适配（闭环待验）

新分支实验PPO+速度预检，不覆盖原始候选。只降低线速度、保持模型角速度；若无余量输出物理0。保留原计算stamp和5Hz推理节奏，每个20wall-Hz heartbeat用最新原始scan预检。0.50m/1.8s预检包含原0.40m/1.5s安全门的全部采样，不修改原门、不rearm、不填未知。此是有额外保守余量的工程预检，仍不能保证不同DDS进程到达顺序下不触发原门。

6离线测试含100随机扫描通过。两张原生首拒绝扫描原样重放，原动作[v,w]=[.771965,-.322179]降至[.347384,-.322179]，预检间距.515896m；[.710099,-.091565]降至[.497069,-.091565]，预检间距.554057m。没有更改输入数据/角速度。

Domain52带预检真实ROS7/7保护回归通过。继承旧夹具的scope文字仍有V2，实际进程加载的是314D V67并在status记录契约；不要用该旧文案当模型版本。

云端ppo_native_Apreview_20261221_01已开始有头闭环，纸箱/位置触发/地图/全局规划/定位/速度门与提前A基线相同；只替换入口为deploy_with_preview.py。最终是否绕过待取，不提前称通过。源码和局部证据experiments/ppo_native_20261221/speed_preview。

## 继续本轮最终结果

PPO+预检：Apreview01在刚使能阶段mux超时而未驶入障碍，提案录制仍持续，原因不能认定为推理耗时；没有reset旧故障。增加PPO至少3次推理后才使能和只读mux时序日志，Apreview02完整Nav2 status4，估计到点误差0.0371753m，gate无故障。成功案例mux1518次提案回调最大墙钟间隔0.167219s、tick间隔0.0674705s，未触发fault；不能据此宣称偶发时序已根治。原始PPO/DWB/预检三曲线图speed_preview/analysis/A_THREE_VARIANTS.png；单例不作统计排名。

Bpreview01尚未触发封路就长期缺测停车，正常stop止损，详见speed_preview/RUNTIME_FINDINGS.md和B_INPUT_DIAGNOSTIC.json。原包Visibility的恢复仍需协同排查，预检在该阶段未拦截。未继续C/补训/调整保护。

语义demo_region_reload_20261221_01实时复验成功：新会话关闭检测器/地图更新，加载12月16日存档，“到最远的箱子”选择旧箱堆区域0029，安全接近点[-12.7974,21.7808,.64548]，规划长度26.2194667m，SUCCEEDED/status4，最终估计XY误差0.0434863m；结束时yaw误差.050274rad为停机后快照，不据此修改原.05rad完成条件。最终DISARMED输出0、无fault。0新地图帧/0errors，182保存数组逐值一致。数据/源码/存档地图已取回SEMANTIC_EVIDENCE.tgz，12396758字节SHA5d131799feb0fb1a3a1d73897934acd4a9e865f9c8e1880c591d921a7a2a1693，197文件逐项核验。

本轮归档时已确认无tmux和自有sim/supervise/FAST-LIVO/PPO/recorder/语义节点残留；没有操作电源。未正式录像、未push。演示范围与镜头方案docs/DEMO_READINESS_20261221.md。

## 再继续：B的DWB完整封路绕行、最近箱子可达观察点通过

B原生DWB case ppo_native_Bdwb_20261221_01完整status4，估计误差0.04858436m，gate无fault。真实触发B资产，原路径在x约-8.1通道，封路后退回南端，经x约-12的西侧通道和北端回到目标。不是只在空旷场地绕方块。图analysis_B/DWB_B_REPLAN.png及SVG/JSON保留原plan、replan、估计轨迹和资产AABB。PPO B此前未触发事件，不能把这次说成PPO也处理了封路。完整档49623436字节SHA524a580a712b298fbb8b7543f8e98897130a8a5c0a15bc3bbf0c7ec5273569a7，257文件本机核验。

PPO侧B并非仅朝向问题：原point_features/pose_from_tf复算239对齐帧，后半102/102方向误差<20度仍零线速度。已打包TEAM_PPO_NATIVE_FEEDBACK_20261221.zip，37596946字节SHA2cac9898b9d79257d9071fba62c3ada65829106a4dbc12fe3f68e0e5abb532c8，10个清单条目从ZIP解读核验；含实际B与A预检归档、当前源码、模型、TF/path/scan与诊断/对比图。未发送消息。

导航侧新增可选approach_observer_fallback（默认false），只在普通候选全失败后追加旧观察射线上的4个后退候选，不越过旧观察点、不改变成功普通候选优先级；仍使用原costmap<=20、对象净距、原生plan/整路径检查，原预算不延长。54语义组件检查通过。

新独立运行时demo_semantic_near_20261221_01/runtime，case demo_region_near_20261221_01用同旧地图、“到最近的箱子”选区域0083，原8普通候选全拒，4后退候选中3个通过原生path检查。目标[-5.07294,7.32781,.62787]，路径5.279927m，原生SUCCEEDED/status4，估计误差.0266699m，无gate fault，最后停车。此是安全观察点：距所选可见表面4.90563m，不能宣称贴近箱体或该误差就是箱体测量精度。图analysis_near/NEAREST_BOX_VIEWPOINT.png及SVG/JSON。

0新增地图帧，182数组保留。最近完整档10967191字节SHAbe8ae02eafb4c31dc5cf63d9ed1e9476bb65626f0394288734b33db42d6edb50，197文件逐项核验。CASE scope和停止原因复制了far模板旧文字，保留原CASE并附PROVENANCE_NOTE解释实际请求为near，不改传感器/任务数值。

归档时确认无tmux及自有仿真/FAST-LIVO/PPO/录制/语义进程残留，未操作电源/录像/push。可展示范围：A的PPO+预检与DWB、B的DWB封路重规划、保存地图后的最近/最远箱堆观察点导航。PPO持续缺测恢复与C仍未验收。


## 静态资产补充配对（12月21日本轮实时）

按用户建议补充运动前已存在、未写入先验的静态纸箱。原始 V67 PPO、PPO＋保守速度预检、DWB 三轮均成功绕行、原生status4、gate无fault；估计终点误差分别3.68/4.08/4.18cm。同一资产、实际AABB、先验栅格SHA逐项核验一致，限速0.8m/s，估计定位，不用真值输入。原始PPO使能至结束18.54仿真秒、估计轨迹6.37m；DWB37.28秒、7.21m。时间包含到点朝向收敛、轨迹长度含反馈抖动，仅单次功能对照，不宣称统计优越性或碰撞计数结论。PPO速度切换仍明显。静态成功不能推翻此前动态A保护停车和B触发前缺测停车结论。

图表及小体积证据：experiments/ppo_native_20261221/static_comparison；完整原始数据STATIC_PAIR_01.tgz已取回，34,310,705字节，SHA ad00afa10f0a4b3c3b2a8c8bf16d854892c9d0537e7ef035cdb4ff00f128796a，576文件逐项校验。三轮均正常停止，未正式录像、推送、改模型或放松门控。可选Demo增加原始PPO/DWB静态绕箱对比，与动态和语义演示分开。
