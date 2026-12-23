"""Presentation boards from retained project facts and recorded experiment outputs."""
from pathlib import Path
import json,hashlib,shutil,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch,Rectangle,Polygon
from matplotlib.font_manager import FontProperties
import numpy as np,yaml
from PIL import Image
R=Path(__file__).resolve().parent;B=R.parent;W=B.parent.parent;OUT=R/'boards';OUT.mkdir(exist_ok=False)
FONT=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');plt.rcParams['font.family']=FONT.get_name();plt.rcParams['svg.fonttype']='path';plt.rcParams['axes.unicode_minus']=False
BG='#101c2c';PANEL='#1c2d42';WHITE='#eef4fc';MUTED='#afbed0';TEAL='#40d4ce';ORANGE='#ffad41';PURPLE='#bca0ff';RED='#ff657c'
def text(ax,x,y,s,size=16,color=WHITE,**kw):return ax.text(x,y,s,fontproperties=FONT,fontsize=size,color=color,**kw)
def sheet(title,subtitle):
 fig,ax=plt.subplots(figsize=(16,9));fig.patch.set_facecolor(BG);ax.set(xlim=(0,16),ylim=(0,9));ax.axis('off');fig.subplots_adjust(left=0,right=1,top=1,bottom=0);text(ax,.45,8.45,title,26,weight='bold');text(ax,.46,7.98,subtitle,13,MUTED);return fig,ax
def box(ax,x,y,w,h,title,body,color=TEAL):
 ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.12,rounding_size=.10',fc=PANEL,ec='#344b63',lw=1));text(ax,x+.13,y+h-.38,title,16,color,weight='bold');text(ax,x+.13,y+h-.84,body,12,linespacing=1.8,va='top')
def arrow(ax,a,b,color=MUTED):ax.annotate('',xy=b,xytext=a,arrowprops=dict(arrowstyle='-|>',color=color,lw=1.8))
def save(fig,name):
 for ext in ['png','svg']:fig.savefig(OUT/(name+'.'+ext),dpi=160,facecolor=fig.get_facecolor())
 plt.close(fig)
fig,ax=sheet('从传感器到语义导航，再到可替换局部策略','当前仿真集成链路｜视觉与PPO来自队友模块，导航侧完成定位、任务、规划、接口和控制仲裁')
for x,title,body in [(0.5,'RGB + Depth','算法相机 320×240\n采集时间 + CameraInfo'),(3.65,'视觉与空间回投','目标检测 + 有效深度\n按时间 TF 转入 map'),(6.8,'语义区域融合','跨帧 / 跨视角观测\n箱堆区域，不强求单箱身份'),(9.95,'地图保存与重载','区域位置 + 观察位置\n与几何地图绑定')]:box(ax,x,5.5,2.6,1.72,title,body)
for x in [3.2,6.35,9.5]:arrow(ax,(x-.1,6.34),(x+.38,6.34))
box(ax,13.15,5.5,2.25,1.72,'语言目标选择','中文编码器 + 槽位\n最近 / 最远箱堆',ORANGE);arrow(ax,(12.65,6.34),(13.0,6.34))
box(ax,.5,2.5,2.6,1.75,'LiDAR / IMU / RGB','原生传感器测量\n无额外IMU噪声注入');box(ax,3.65,2.5,2.6,1.75,'FAST-LIVO + AMCL','odom → chassis 估计\nmap → odom 全局校正');box(ax,6.8,2.5,2.6,1.75,'安全接近点与 Nav2','当前代价图 / 路径检查\n全局 /plan → 局部目标');box(ax,9.95,2.5,2.6,1.75,'DWB 或 PPO','每个CASE冻结控制源\n物理单位 TwistStamped',ORANGE);box(ax,13.15,2.5,2.25,1.75,'仲裁与速度门','限速 / 新鲜度 / 净距\n失联停车 → 底盘执行')
for x in [3.2,6.35,9.5,12.65]:arrow(ax,(x-.1,3.35),(x+.35,3.35))
arrow(ax,(14.25,5.35),(8.1,4.45),ORANGE);text(ax,10.75,4.65,'目标区域 → 可达观察位姿',11,ORANGE)
text(ax,.6,1.63,'关键边界',17,TEAL,weight='bold');text(ax,2.25,1.63,'先验几何地图独立提供；视觉增加持久化语义层。真值不进入导航或PPO观测。',14)
text(ax,.6,1.07,'本轮证据',17,TEAL,weight='bold');text(ax,2.25,1.07,'语义重载实跑通过；PPO静态绕箱通过；DWB动态封路有通过记录。复杂场景局限单独保留。',13)
text(ax,.6,.48,'示意图基于当前CASE与模块实现；不是新算法框架，也不代表全部任意语言或A/B/C场景均已验收。',11,MUTED)
save(fig,'SYSTEM_CLOSED_LOOP')
# Localization appendix: identical recorded input, offline truth only for scoring.
src=W/'experiments/jetbot_lio_livo_20261029';d=json.loads((src/'COMPARISON.json').read_text());methods=['lio','livo','livo_no_image'];labels=['FAST-LIO2','FAST-LIVO2','LIVO 关闭图像'];colors=[ORANGE,TEAL,PURPLE];rms=[100*d['methods'][m]['declared_yaw']['position_xy_m']['rmse']for m in methods]
assert all(d['identical_replayed_inputs'].values())
fig,ax=sheet('定位方案对照：同一份数据，三组离线重放','历史实验 2026-10-29｜3× JetBot，43.660 m货架路线，原生IMU；不冒充本轮在线实时跑分')
for i,(label,val,color)in enumerate(zip(labels,rms,colors)):
 y=6.75-i*1.4;text(ax,.7,y+.08,label,19,color,weight='bold');ax.add_patch(Rectangle((4.2,y-.1),val*.67,.52,fc=color));text(ax,4.42+val*.67,y+.02,f'{val:.2f} cm',22,color)
text(ax,.7,2.65,'XY 位置 RMSE',19,WHITE,weight='bold');text(ax,4.2,2.65,'共同评分窗口 7.00–68.83 s；20 Hz；不做全轨迹拟合',14,MUTED)
text(ax,.7,1.97,'可用结论',17,TEAL,weight='bold');text(ax,2.6,1.97,'本条记录中，LIVO位置误差更小；关闭图像后退化，支持保留视觉输入。',14)
text(ax,.7,1.36,'限定范围',17,ORANGE,weight='bold');text(ax,2.6,1.36,'单条轨迹，0.5×离线重放；不等于真机精度保证，也不能把后端差异全归因于图像。',13)
text(ax,.7,.75,'真值只用于离线评分；不重放给算法，不进入PPO或Nav2输入。航向各指标并非全部同步改善。',12,MUTED)
save(fig,'LOCALIZATION_SAME_INPUT')
loc=R/'localization_sources';loc.mkdir()
for name in ['README.md','COMPARISON.json','INPUT_PROVENANCE.json','accuracy_summary.csv','trajectory_and_error.csv','LIO_LIVO_COMPARISON.png','LIO_LIVO_COMPARISON.pdf','evaluate_comparison.py','lio.yaml','livo.yaml','livo_no_image.yaml']:shutil.copyfile(src/name,loc/name)
# Seed layouts: actual generator output, prior background, not all navigation runs passed.
case=Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse/demo_showcase_20261222/seed/artifacts/ppo_native_Seed3001DWB_20261222_01');meta=yaml.safe_load((case/'map/map.yaml').read_text());im=np.asarray(Image.open(case/'map/map.pgm'));ox,oy,_=meta['origin'];res=meta['resolution'];h,w=im.shape;extent=[ox,ox+w*res,oy,oy+h*res]
fig,axes=plt.subplots(1,3,figsize=(16,9));fig.patch.set_facecolor(BG);fig.subplots_adjust(top=.80,bottom=.23,left=.045,right=.975,wspace=.20);records=[]
actual=json.loads((case/'SEEDED_LAYOUT.json').read_text())
for ax,seed in zip(axes,[1001,2001,3001]):
 path=B/f'seed_{seed}.json';layout=json.loads(path.read_text());assert layout['validation']['valid'];
 if seed==3001:assert actual['layout_hash']==layout['layout_hash']and actual['objects']==layout['objects']
 ax.imshow(im,cmap='gray',vmin=0,vmax=255,extent=extent,origin='upper');counts={}
 for obj in layout['objects']:
  x,y,_=obj['position'];sx,sy,_=obj['size'];theta=obj['yaw_rad'];pts=np.array([[-sx/2,-sy/2],[sx/2,-sy/2],[sx/2,sy/2],[-sx/2,sy/2]]);rot=np.array([[math.cos(theta),-math.sin(theta)],[math.sin(theta),math.cos(theta)]]);pts=pts@rot.T+[x,y];kind=obj['kind'];counts[kind]=counts.get(kind,0)+1;ax.add_patch(Polygon(pts,fc=RED if kind=='B'else ORANGE,ec='#452632',lw=.5))
 ax.set(xlim=(-23,7),ylim=(2,29));ax.set_aspect('equal');ax.set_title(f'Seed {seed}  |  {len(layout["objects"])} 个资产',fontproperties=FONT,color=WHITE,fontsize=15);ax.tick_params(colors=MUTED,labelsize=9);ax.set_xlabel('map X (m)',color=MUTED);ax.set_ylabel('map Y (m)',color=MUTED)
 records.append(dict(seed=seed,layout_hash=layout['layout_hash'],objects=len(layout['objects']),counts=counts,generator_validation_valid=True,navigation_scope='Seed3001 executed pair: DWB passed, raw PPO stopped before waypoint'if seed==3001 else'Generator output; not a successful navigation claim',source_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
fig.text(.045,.91,'同一仓储底图，用种子复现不同障碍分布',fontproperties=FONT,color=WHITE,fontsize=27,weight='bold');fig.text(.046,.855,'红色：B封路资产  |  橙色：A绕行资产  |  合并场景生成器 v1.6.0，easy / A_B_mixed',fontproperties=FONT,color=MUTED,fontsize=13)
fig.text(.046,.15,'布局可重复 ≠ 当前导航一定可通过。生成障碍未写入原先验；策略需要在线感知。',fontproperties=FONT,color=WHITE,fontsize=14);fig.text(.046,.095,'Seed3001实跑：DWB到达，原始PPO缺测停车；Seed1001首组导航目标配置无效已排除，Seed2001此处仅展示生成结果。',fontproperties=FONT,color=MUTED,fontsize=11);save(fig,'SEED_LAYOUT_GALLERY')
(OUT/'SEED_LAYOUT_GALLERY.json').write_text(json.dumps(dict(layouts=records,base_map_sha256=hashlib.sha256((case/'map/map.pgm').read_bytes()).hexdigest(),truth_trajectory_used=False,scope='Generated-layout illustration with actual planning prior; actual 3001 layout checked against CASE; not all-seed execution validation.'),ensure_ascii=False,indent=2))
# Evidence contact sheet: existing verified stages, preserved captions.
fig,axes=plt.subplots(2,3,figsize=(16,9));fig.patch.set_facecolor(BG);fig.subplots_adjust(top=.84,bottom=.04,left=.025,right=.975,wspace=.035,hspace=.16)
items=[('建图过程 · RGB-D与区域积累',B/'materials_mapping/generated/STAGE_02.png'),('建图完成 · 29个确认区域',B/'materials_mapping/generated/STAGE_04.png'),('多种措辞 · 真实路径预览与执行',B/'materials_language/runtime02/RUNTIME_LANGUAGE_RESULTS.png'),('地图重载 · 同次原生导航实录',B/'materials_mapping/native02/NAV_STAGE_04.png'),('原始PPO · 新实录绕箱到达',B/'materials_static_native/ppo/STAGE_02.png'),('动态B · 历史DWB换通道',B/'materials_replan/generated/STAGE_03_ALTERNATE_AISLE.png')]
for ax,(label,path)in zip(axes.flat,items):ax.imshow(Image.open(path));ax.axis('off');ax.set_title(label,fontproperties=FONT,color=WHITE,fontsize=12,pad=9)
fig.text(.035,.925,'六张图讲清楚：感知 → 地图 → 语言 → 导航 → 避障',fontproperties=FONT,color=WHITE,fontsize=25,weight='bold');fig.text(.036,.875,'展示缩略页；PPT请使用包内原尺寸PNG/SVG。历史回绘与12月23日原生录像分别标明，不混写。',fontproperties=FONT,color=MUTED,fontsize=12);save(fig,'EVIDENCE_CONTACT_SHEET')
(OUT/'BOARD_SOURCES.json').write_text(json.dumps(dict(localization_source=str(src),localization_comparison_sha256=hashlib.sha256((src/'COMPARISON.json').read_bytes()).hexdigest(),contact_sheet=[dict(label=l,path=str(p.relative_to(B)),sha256=hashlib.sha256(p.read_bytes()).hexdigest())for l,p in items],architecture_sources=['docs/SEMANTIC_REGION_CLOSED_LOOP_20261216.md','docs/PERSISTENT_SEMANTIC_MAP_20261216.md','docs/JETBOT_SCALED_MODULE_HANDOFF_20261029.md','Current recorded CASE sensor/estimator/navigation/gate contracts; older interface docs treated as history.']),ensure_ascii=False,indent=2))
print(json.dumps(dict(output=str(OUT),boards=4,localization_xy_rmse_cm=rms,seed_layouts=3),ensure_ascii=False))
