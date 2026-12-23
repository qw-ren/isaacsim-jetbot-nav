# PPO V2候选与云端快速验收（2026-12-10）

本目录保存队友交付的原始候选源码和我方复核证据。**候选已接通实际输入和控制链路，完整导航/绕障尚未通过；根目录冻结PPO节点、权重、mux和安全门均未替换。**

- `source/`：收到的115文件源码快照及原始MANIFEST，逐字节保留，包含V2编码、候选ROS节点、训练代码、测试、原输入数据和依赖快照。其README/HANDOFF中的“没有新权重/未做ROS验证”是当时源码包的历史状态，当前状态以本文件和云端报告为准。
- `checkpoints/best_native_policy.pt`：本次实测最佳候选，SHA256为 `1951372b935e8932083704b964c2d3daedb6b02cef202aacd77a31a8677a13a1`，与源码中保留的旧冻结初始权重不同。
- `training_evidence/`：队友训练配置、基线、最终摘要与历史；训练结果为队友交付证据，我方没有重新训练。4096更新步、最佳1792步；开发完整11/12、缺测9/12不代表盲测导航成功。
- `local_review/`：本机清单、28测试和572帧估计反馈上下文回放记录；571帧非零不代表成功绕障。
- `cloud_validation/`：7类实际ROS保护测试、两轮有头原生闭环、拒绝动作复算和原始归档。短程估计XY误差3.405cm但朝向未完成，动态A箱子被原预测距离门锁停；B/C和长程未测。
- [云端报告](../../docs/PPO_NATIVE_VALIDATION_20261210.md)区分模型、导航收尾和节点退出问题。

`PPO_VALIDATION_EVIDENCE_20261210.tgz`为17,504,482字节，SHA256 `bb42c4efc0860f44b03cd50d89b5a25106b9dceaf21382237b1508faa69f7740`。含原始scan/odom/path/clock/TF/proposal录制、CASE、源码和日志；不是完整云镜像/资产库。旧录制器RESULT的capture_source文案错误地沿用Nav2驾驶，本轮实际选择PPO，务必连同CAPTURE_PROVENANCE_NOTE读取。仿真附带truth轨迹只作评估，算法输入不用truth。

笔记本只读复核，`PPO_PYTHON`指向已有NumPy/PyTorch的Python（不需ROS、不发执行器指令）：

```bash
cd experiments/ppo_native_20261210/source
"$PPO_PYTHON" tools/verify_package.py
"$PPO_PYTHON" -m unittest discover -s tests -v
"$PPO_PYTHON" -m unittest discover -s rl/deployment -p 'test_*.py' -v
"$PPO_PYTHON" tools/audit_native_replay.py --output /tmp/ppo_native_replay_NEW_UNIQUE \
  --candidate ../checkpoints/best_native_policy.pt \
  --sha256 1951372b935e8932083704b964c2d3daedb6b02cef202aacd77a31a8677a13a1
```

云端的`tested_runtime/`及run脚本是**历史实测快照**，带当时绝对路径和一次性CASE ID，不是可直接重复执行的启动入口，也不自动覆盖稳定部署。原始归档含完整运行副本，复现须先检查现有实例、使用新CASE及既有管理器、按当前路径配置候选入口/权重/SHA，并保持原安全门/watchdog。不要另起候选节点与manager重复发布同一proposal。当前节点存在退出context失效后publish的已知RCLError，报告已记录。
