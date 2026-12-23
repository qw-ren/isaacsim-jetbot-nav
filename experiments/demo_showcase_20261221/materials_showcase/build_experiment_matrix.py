"""A dated capability table, not an overall success-rate estimate."""
from pathlib import Path
import json,hashlib,csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
R=Path(__file__).resolve().parent;B=R.parent;W=B.parent.parent;RAW=Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse');font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');out=R/'experiment_matrix';out.mkdir(exist_ok=False)
def nav(p):
 d=json.loads(p.read_text());return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),native_status=d.get('native_status'),passed=d.get('passed'),estimated_goal_error_m=d.get('estimated_goal_error_m'))
sources={}
for label,path in {
 'static21_raw':RAW/'ppo_review_20261221/static_pair_01/artifacts/ppo_native_StaticRaw_20261221_01/NAVIGATION_RESULT.json',
 'static21_dwb':RAW/'ppo_review_20261221/static_pair_01/artifacts/ppo_native_StaticDWB_20261221_01/NAVIGATION_RESULT.json',
 'static23_raw':RAW/'demo_showcase_20261222/video_today/artifacts/ppo_native_VideoRaw_20261223_01/NAVIGATION_RESULT.json',
 'static23_dwb':RAW/'demo_showcase_20261222/video_today/artifacts/ppo_native_VideoDWB_20261223_01/NAVIGATION_RESULT.json',
 'dynamic_a_raw':W/'experiments/ppo_native_20261221/results/ppo_native_Aearly_ppo_20261221_01/NAVIGATION_RESULT.json',
 'dynamic_a_dwb':W/'experiments/ppo_native_20261221/results/ppo_native_Aearly_dwb_20261221_01/NAVIGATION_RESULT.json',
 'dynamic_b_dwb':W/'experiments/ppo_native_20261221/results/ppo_native_Bdwb_20261221_01/NAVIGATION_RESULT.json',
 'seed_dwb':RAW/'demo_showcase_20261222/seed/artifacts/ppo_native_Seed3001DWB_20261222_01/NAVIGATION_RESULT.json',
 'native_b_dwb':RAW/'demo_showcase_20261222/native_b/artifacts/ppo_native_VideoBDWB_20261223_01/NAVIGATION_RESULT.json'
}.items():sources[label]=nav(path)
for k in ['static21_raw','static21_dwb','static23_raw','dynamic_a_dwb','dynamic_b_dwb','seed_dwb','native_b_dwb']:assert sources[k]['passed']and sources[k]['native_status']==4,k
assert not sources['static23_dwb']['passed']and not sources['dynamic_a_raw']['passed']
rows=[
 ['12/21','静态A · 启动前纸箱','到达 4','到达 4','同条件原始策略配对；两者均通过'],
 ['12/23','静态A · 原生录像复验','到达 4','未到达 6','DWB末段收敛不足；未放宽阈值'],
 ['12/21','动态A · early配对','未到达 6','到达 4','不能将附加预检版PPO通过混称原始模型通过'],
 ['12/21','动态B · 通道封路','未完成至触发点','到达 4','PPO B无实际封路处理证明'],
 ['12/22','种子3001 · 同布局同路线','blind_hold止损','到达 4','种子1001无效终点排除，不参与排名'],
 ['12/23','动态B · 新原生录像','本轮未配对','到达 4','同CASE原生路径＋观察者录像'],
 ['—','C · 无路停车/恢复','无本版通过证明','无本轮通过证明','不列为已经完成的展示能力']]
fig,ax=plt.subplots(figsize=(16,9));fig.patch.set_facecolor('#101c2c');ax.set(xlim=(0,16),ylim=(0,9));ax.axis('off');fig.subplots_adjust(left=0,right=1,top=1,bottom=0)
def text(x,y,s,size=14,color='#eef4fc',**kw):ax.text(x,y,s,fontproperties=font,fontsize=size,color=color,**kw)
text(.5,8.45,'实验覆盖一览：通过、保护停车和未覆盖分开记录',25,weight='bold');text(.5,7.95,'原始V67 PPO与DWB；每条对应具体CASE，不跨日期替换结果，不计算虚假的总体成功率',13,'#afbed0')
xs=[.6,1.95,6.05,8.7,10.8]
for x,s in zip(xs,['日期','场景','原始PPO','DWB','说明']):text(x,7.15,s,14,'#40d4ce',weight='bold')
for i,row in enumerate(rows):
 y=6.48-i*.72
 if i%2==0:ax.add_patch(plt.Rectangle((.4,y-.22),15.2,.62,color='#1c2d42'))
 for j,(x,s)in enumerate(zip(xs,row)):
  color='#40d4ce'if j in [2,3]and s=='到达 4'else'#ffad41'if j in [2,3]else'#eef4fc';text(x,y,s,11.3 if j==4 else 13,color,va='center')
text(.55,.93,'附加预检版PPO曾通过动态A，但它是独立变体；本表坚持标明原始策略。',13,'#afbed0');text(.55,.43,'安全门无故障不等于有零碰撞计数证据。失败停止时长不作到达耗时。所有原始记录与配置错误记录保留。',11,'#afbed0')
for ext in ['png','svg']:fig.savefig(out/('EXPERIMENT_COVERAGE.'+ext),dpi=160,facecolor=fig.get_facecolor())
with(out/'EXPERIMENT_COVERAGE.csv').open('w',newline='')as f:w=csv.writer(f);w.writerow(['date','scenario','original_ppo','dwb','scope']);w.writerows(rows)
(out/'EXPERIMENT_COVERAGE.json').write_text(json.dumps(dict(rows=rows,sources=sources,scope='Dated selected test coverage. Non-identical scenario groups are not aggregated into a success rate. Raw policy and speed-preview variant remain distinct.'),ensure_ascii=False,indent=2));print('coverage rows',len(rows))
