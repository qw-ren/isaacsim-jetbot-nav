# 原始 PPO / DWB 静态绕箱展示

`generated/STATIC_PPO_DWB_HISTORY_4X.mp4`：1600×900、H.264、4×仿真时间，按各自安全门使能时刻对齐，两种控制器走同一启动前纸箱场景。约12.4秒含3秒事后结果卡。

来源为12月21日真实原生通过的 StaticRaw / StaticDWB CASE，不是本轮未取回的 VideoRaw / VideoDWB 录像，也不是第三人称实录。两轮均 status4、gate无fault，原始PPO估计终点误差.0367799m、DWB .0417851m。原始PPO未使用附加速度预检。地图/实际资产AABB逐项一致。

估计累计路程包含使能前已发生的少量定位抖动；视频播放时不展示未来轨迹。耗时包含末段朝向收敛。只各一轮，不能证明统计优越性、泛化成功率或碰撞计数。

笔记本重建：`/usr/bin/python3 render_static.py`。源码数据SHA、逐帧审计和全帧解码结果在generated目录。
