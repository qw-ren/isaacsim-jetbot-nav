# 2026-12-10 云端测试入口修复

云端日志表明 Isaac Python 3.10.15 已能导入 NumPy 1.26.0 和 PyTorch 2.5.1+cu118，CUDA 可用。15 个新测试中的包导入测试失败：它使用裸 Python 加 -I，而 -I 会忽略 Isaac 启动器提供的运行时依赖路径。

本次仅修复 tests/test_candidate_node.py 的测试启动方式：保留 -I，显式传入父进程的项目外运行时路径，剔除项目内路径，只加入 rl/ 包根目录，并断言顶层 ppo_policy_core 不可导入。没有跳过测试；没有修改 PPO、训练参数、数据、模型、场景、候选节点、mux、速度门或 watchdog。

results/CLOUD_IMPORT_FIX_VALIDATION.json 与配套日志记录本地复现和修复验证。原 results/LOCAL_VALIDATION.json 保留为历史证据；本地复现不是实际 Isaac 或 ROS 验证。本包仍不包含新训练权重。

用现有 Isaac Python 执行 bash run_train_native.sh，仍须通过真实场景检查及完整/缺测烟测后才能开始训练。原云端失败目录保留，不用它续训：失败发生在单元测试阶段，尚未进入训练。
