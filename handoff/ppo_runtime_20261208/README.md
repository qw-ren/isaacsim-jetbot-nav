# PPO真实传感器适配：本地源码补交（2026-12-08）

本次只补缺少的源码、编码事实、CASE与只读检查；v3已经给出的20帧样例/旧反馈不再复制。分支`handoff/ppo-runtime-20261208`，源码基线`ade652f`。这是一条交接分支，不合并main，不修改checkpoint、安全门、Nav2或视觉分支。

## 版本与实际运行范围

- 主工作树`integration/jetbot-vision-ppo-20261207`还有视觉诊断/语义IO等未提交改动，不包含在本分支；PPO节点/core/transport三文件与最后取回的云端timing_fix_01源码逐字节一致，摘要在PROVENANCE.json。
- 12月7日最后已验证的PPO运行是domain52隔离ROS合成时序/故障试验；最新真实机器人传感器09运行使用Nav2，**没有启用PPO接管机器人**。今日未连接云端核验新的现场状态，不能称本分支就是“今天云端正在运行”的版本。
- 本轮新增只读CPU检查脚本，未改活动PPO推理源码。最终交接提交以本分支`git rev-parse HEAD`为准；PROVENANCE里的ade652f是原运行源码基线，不冒充新增交接提交。

## 源码入口与依赖

以下均为仓库内相对路径，clone本分支即可取得，不需云电脑绝对路径：

| 内容 | 路径 |
|---|---|
| PPO实际ROS节点 | `rl/deploy_ppo_policy.py` |
| 可移植启动入口 | `rl/run_ppo_policy.sh` |
| 148D编码/模型/动作转换 | `rl/deployment/ppo_policy_core.py` |
| 时序helper与测试 | `rl/deployment/policy_transport.py`、`test_policy_transport.py` |
| 冻结checkpoint | `rl/checkpoints/jetbot_ppo_best_policy.pt`（既有文件，未修改） |
| Scan生产、原始数据筛选 | `isaac_sim/jetbot_fastlivo/sensor_bridge.py` |
| 帧内射线时间、IMU yaw去畸变 | `native_lidar_timing.py`、`scan_yaw_deskew.py`（同目录） |
| 估计odom/TF | `nav_odometry.py`、`livo_base.yaml`（同目录） |
| mux/helper/安全门 | `command_mux.py`、`extension_core.py`、`velocity_gate.py`（同目录） |
| 运行编排/传感器设置 | `manage_jetbot.sh`、`supervise.py`、`run_sim.py`、`prepare_scene.py`（同目录） |
| 原生Nav2参数 | 同目录`nav2.yaml` |
| 只读scan/actor检查 | `tools/replay_ppo_scan_readonly.py`（新增，不导入ROS） |
| 历史ROS保护夹具 | `tools/validate_ppo_transport_ros.py`（会启动mux/gate，勿作为默认只读回放执行） |

ROS运行需要已有ROS2 Humble及rclpy/tf2、消息包，PPO需要Python3.10+、NumPy、PyTorch。云历史环境为Isaac既有Python/PyTorch2.5.1+cu118；本轮笔记本CPU复核为Python3.11.15、PyTorch2.7.0+cu128、NumPy2.3.5。没有安装或升级依赖。本分支不包含Isaac、RTX资产库、FAST-LIVO二进制和ROS系统安装包；它们不是离线PPO编码检查的依赖。

最后云端ROS夹具实际调用形式（由tools/validate_ppo_transport_ros.py中的Popen生成，路径已用变量表示）：

```text
$ISAAC_PYTHON $REPO/rl/deploy_ppo_policy.py --ros-args
  -p use_sim_time:=true
  -p case_path:=$ISOLATED_CASE/CASE.json
  -p checkpoint:=$REPO/rl/checkpoints/jetbot_ppo_best_policy.pt
```

该夹具先加载现有nav_env.sh并设置ROS_DOMAIN_ID=52，合成时钟/路径/零速odom/身份TF。提供这个命令是标注历史实际入口，**不是让人在在线控制域直接启动**。run_ppo_policy.sh是可移植入口；不能把它说成上述试验当时调用过的脚本。

## 活动148D编码事实

定义均来自本分支ppo_policy_core.py，未改编码规则：

| 索引（从0开始） | 含义 |
|---|---|
| 0–71 | 各5°扇区最近有效距离/5m，最大截为1；未知扇区编码0 |
| 72–143 | 各扇区二值coverage；非有效束比例 |
| 144–145 | 路径前视点chassis的x/y，各除0.7m并截[-1,1] |
| 146 | `/jetbot/odom.twist.twist.linear.x`除0.8m/s、截[-1,1] |
| 147 | 同odom的`angular.z`除0.6rad/s、截[-1,1] |

LaserScan角度按`angle_min+i*angle_increment`计算，支持正/负increment；不假定数组本身一定逆时针。chassis坐标x前、y左，角度正向绕+z逆时针。扇区j为`[-pi+j*5°, -pi+(j+1)*5°)`，-pi/pi环绕；0号始于后方，36号始于正前方。代码对接近整数边界的bins_float做2e-5容差归整，复现必须直接调用代码。

单束有效为finite且`range_min <= r <= range_max`。NaN、±Inf、0（当前min>0）、过近/过远均无效；无回波是未知，不是确认自由空间。每扇区需有采样束、至少一束有效、且**没有任何无效束**才能coverage=1；否则距离和coverage都为0，即使该扇区存在其他有效束。空扇区也是0/0。不能把0距离理解为真实接触，需联合mask读。

路径前视先将所有plan XY用**odom header stamp**时刻的`T_chassis_pathframe`转至chassis，再找原点到路径最近投影，沿路径前进0.7m（不足则终点）。取估计odom的上述速度分量。当前frame链`map -> odom -> chassis`：AMCL发map->odom，nav_odometry根据FAST-LIVO输出和原生IMU建立odom->chassis；无truth订阅。Nav2仍负责全局plan。

网络/格式见ActorCritic/load_policy：148→128 Tanh→128 Tanh→2 actor，外部tanh；checkpoint为torch字典，含model/map hash等元数据，SHA由EXPECTED_CHECKPOINT_SHA256校验。critic和logstd随训练字典保留，推理不采样噪声。接近终点可能调用训练配套goal_approach_action，并非全程只执行actor；详见源码。

## Scan生产与frame/QoS

RTX节点为资产PandarXT_32_10hz（Hesai模拟资产），不是实物驱动。本轮PPO所需的“真实scan”指本项目**原生传感器仿真链路输出**，不是理想夹具，也不是真机采集。

1. 原始RTX数据先保留finite距离/角度/强度、0.15<距离<40m、ring<32的点；3x机器人用自身USD局部mesh AABB加5mm排除自返回，不用机器人真值位姿屏蔽环境。
2. 5个连续render数据包聚成一组，原生射线时间来自native_lidar_timing；名义render步长20ms、点云约10Hz，实际频率/丢帧随运行需录制测量。自返回/无效包都可能减少可用数据。
3. 转到chassis后，按原生IMU gyro进行yaw去畸变，平移未补偿；取chassis高度[0.03,0.40]m、水平距离[0.15,20]m。
4. 角度`atan2(y,x)`以rint分到1440个0.25°bin，每bin取最近有效点；未命中保持NaN，无最大距离填补、无自由空间插值。LaserScan frame=chassis，min=-pi，increment=pi/720，max=-pi+1439*increment，range_min=.15/range_max=20，time_increment=0。
5. 去畸变开启时header stamp为gyro去畸变参考采集时刻；否则为首packet capture时刻。实际开关见CASE.navigation.scan_deskew_gyro和point_time_mode。不能将接收墙钟当header stamp。

未知bin可能来自RTX没有返回、原始有效性/自身过滤、高度带过滤、角度投影或包中断；现有最终LaserScan及20帧样例**不能逐束区分上游原因**。源码可说明规则，若要归因需另采原始点/过滤前后计数，当前不臆测。

| Topic | 类型/frame | 本仓库可确认的QoS |
|---|---|---|
| `/jetbot/scan` | sensor_msgs/LaserScan, chassis | bridge publisher depth10默认QoS；policy subscriber depth10默认QoS |
| `/jetbot/odom` | nav_msgs/Odometry, odom→chassis | adapter publisher depth10；policy subscriber depth10默认QoS |
| `/plan` | nav_msgs/Path, map（配置） | policy subscriber depth10默认QoS；Nav2发布端现场endpoint快照本轮未补 |
| `/clock` | rosgraph_msgs/Clock（无header frame） | bridge publisher、policy subscriber depth10默认QoS |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | tf2_ros默认；本轮无现场endpoint查询，不冒充实测QoS |

这里默认rclpy整数depth对应KeepLast/Reliable/Volatile默认策略；是代码事实，不是今日在线DDS endpoint查询。源代码订阅关系比猜测QOS截图更准确，现场发布端差异仍需下次采集确认。

## CASE、动作链路及未完成数据

已补两个脱敏**原始生成CASE**，未把合成夹具改名成实际路线：
- CASE_last_synthetic_ppo.json：最后隔离PPO时序试验，domain52、command_mux=true、control_source=ppo；scan/odom/path/clock为夹具。
- CASE_last_real_sensor_visual09.json：最新取回真实传感器运行，FAST-LIVO/AMCL/Nav2，PPO未选中。可核对机器人/传感器设置，不是PPO成功导航证据。

CASE脱敏规则和原文件hash见CASE_REDACTIONS.json/PROVENANCE.json。动作由physical_action按训练轮半径0.1005和轮速耦合映射到非负v、双向w，速度门仍按真实CASE轮半径限制。正常proposal stamp是动作计算的sim时间，heartbeat不刷新它；故障零提案由节点当前时钟盖章。mux接受proposal后发布nav_cmd_vel，velocity_gate再发布cmd_vel；后者才通执行器。lease/看门狗/安全距离参数按源码和CASE读取，未放宽。

新增连续对齐录制**未采集/未附**。已查到的旧scan_delivery是wall/stamp/sim/finite_ranges统计，scan_0001/0010/0100是稀疏数组快照，不能冒充连续scan+odom+plan+clock+TF。未创建训练/留出划分，不随机拆20帧。以后按完整run标边界再划分；无路恢复只在已有安全用例可采时安排，不为凑状态人为制造数据。本轮按用户要求云端先等，不启动采集。

## 不驱动执行器的最小复现

使用已经收到的20帧文件，变量SCAN20指向它；不重复附文件，不需ROS环境/domain或云凭据。PYTHON指向已有NumPy/PyTorch的Python3.10+：

```bash
$PYTHON -m unittest discover -s rl/deployment -p 'test_*.py' -v
$PYTHON tools/replay_ppo_scan_readonly.py \
  --scan-examples "$SCAN20" \
  --fixture-context fresh_identity_path4m_zero_odom \
  --output /tmp/ppo_readonly_NEW_UNIQUE
```

新增工具明确注入新鲜时钟/4m路径/身份TF/零速odom夹具，因为20帧根本没有对齐path/odom/TF/clock；不能伪装成实际148D观测。它调用原编码器/actor，对每帧输出原始ranges/元数据、finite/valid/invalid kind、72扇区总束/有效束/最小距离/coverage、148D夹具观测、只读候选proposal与归零原因。旧null表示的原NaN/Inf种类无法恢复，明确标unknown-kind，不编造。

完整理想scan是独立对照，绝不修补原始20帧。脚本无rclpy/ROS import，无Publisher、无ROS launch；published_topics=[]。它不经过mux/gate，不验证时序和执行器。新增连续原始数据的完整事件/时钟/TF回放仍未实现，因为输入尚未采集，现工具只接明确的scan样例模式，不能承诺支持未定义的数据格式。

本轮本机重新验证13项核心/transport测试通过；20/20未知扫描归零，理想夹具输入通过并输出有限动作。结果READONLY_REPLAY_RESULT.json。原云domain52真实ROS故障试验是既有证据，不冒充今天重跑。

## 一次回复六项状态

1. 活动推理源码与版本/工作树：**已附最后云端测试一致版本**；今日在线云端状态未核验。
2. 148D实现/scan语义/bridge配置：**已附**，见代码、上文及CASE。
3. CASE/frame/代码QoS/速度门：**已附**；今日DDS endpoint查询暂未附，两个CASE用途明确。
4. 新增连续原始片段/场景标签/run分组：**未采集**；20帧不重复交，旧统计/稀疏快照不冒充所需数据。
5. 隔离复现：**已附且本机重新验证20/20+理想对照**；是只读夹具检查，不是完整真实run回放。
6. 交付清单/hash：**已附MANIFEST.json**；覆盖必要仓库源码、权重及本交接目录，清单本身不自包含。

## 请求是否合理及后续采集建议

要求总体合理，源码事实可以先解开编码适配；连续数据是另一项实质工作，不会因为push源码自动完成。首批宜优先复用现有安全路线，连续覆盖静止/直行/左右转/货架通道和遇障减速停车，并单独留出完整run；C类无路/恢复可下一批，标未覆盖即可。现场先查询topic/QoS，录scan、odom、plan、clock、tf/tf_static到bag；不需同时录RGB、点云、truth。采集侧按原管线和Nav2安全行驶，不运行不合格PPO，也不降低保护。原始输入交接之后，训练、缺测模型和PPO策略选择仍由PPO负责人完成。
