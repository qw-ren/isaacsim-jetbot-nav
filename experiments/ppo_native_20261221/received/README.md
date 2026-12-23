# V6.7 JetBot PPO 集成与对比交付包

本包把已选中的 V6.7 20k 模型、对应 ROS2 proposal 节点及其依赖、静态验证工具、能力证据和 PPO–DWB 配对手册交给集成负责人。

## 文件

- `model/V67_selected_20000.pt`：待受控仿真验证的模型，SHA256 `45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d`
- `rl/deploy_native_candidate.py` 和 `rl/deployment/`：原 V6.7 proposal-only runtime 文件，需整体保持原样
- `tools/validate_candidate.py`：验证 SHA、checkpoint contract、runtime identity、314D 输入和有限输出
- `tools/paired_compare.py`：对集成环境导出的配对 CSV 做 PPO/DWB 描述统计
- `tools/paired_trials_template.csv`：对比数据模板
- `docs/INTEGRATION_GUIDE.md`：受控集成步骤
- `docs/DWB_COMPARISON_GUIDE.md`：详细配对试验流程
- `docs/CAPABILITY_EVIDENCE.md` 和 `evidence/CAPABILITY_BRIEF.html`：能力汇总材料

## 首先运行静态验证

需在已有 NumPy、PyTorch 环境运行。ROS2 环境用于启动节点。

```bash
python tools/validate_candidate.py
```

## 边界

此交付不宣称原生 Nav2 或真机验收通过。候选节点只发布 `/jetbot/policy_proposal`，必须通过现有 mux、velocity gate 和 watchdog。先在 motion disabled 条件检查。不要将历史 CASE 直接切换成 PPO，也不要让 DWB 与 PPO 同时控制。

DWB 对比必须锁定同一场景、地图、事件、估计反馈和 safety gate，按场景/seed 配对。工具不会合并跨版本、跨任务集的成功率，也不会替代集成环境的安全验收。
