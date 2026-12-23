"""Chronological replay of the completed matched static-carton native trials."""
from pathlib import Path
import json,math,hashlib,bisect
import numpy as np,cv2
from PIL import Image,ImageDraw,ImageFont
R=Path(__file__).resolve().parent
BASE=Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse/ppo_review_20261221/static_pair_01/artifacts')
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
BG='#101c2c';PANEL='#19283b';WHITE='#eef4fc';MUTED='#a7b8cc';RED='#ff657c'
def load(p):return [json.loads(s)for s in p.read_text().splitlines()if s.strip()]
def text(d,xy,s,size=24,color=WHITE,bold=False):d.text(xy,s,font=ImageFont.truetype(BOLD if bold else FONT,size),fill=color)
trials=[];sources=[]
for name,label,color in [('StaticRaw','原始 V67 PPO','#ffad41'),('StaticDWB','原生 DWB','#40d4ce')]:
 c=BASE/('ppo_native_'+name+'_20261221_01');nav=json.loads((c/'NAVIGATION_RESULT.json').read_text());gate=json.loads((c/'GATE_RESULT.json').read_text());assert nav['passed']and nav['native_status']==4 and gate['fault']is None
 g=load(c/'gate_states.jsonl');start=next(r['sim']for r in g if r.get('armed'));g=[r for r in g if r.get('sim')is not None and r['sim']>=start];trace=load(c/'navigation_feedback.jsonl');assert trace
 event=load(c/'obstacle_events.jsonl')[0];assert event['present_at_start']and event['gate']is None
 trials.append(dict(name=name,label=label,color=color,case=c,nav=nav,start=start,end=g[-1]['sim']-start,gate=g,trace=trace,gt=[r['sim']-start for r in g],tt=[r['stamp']-start for r in trace]))
 for name in ['CASE.json','NAVIGATION_RESULT.json','GATE_RESULT.json','gate_states.jsonl','navigation_feedback.jsonl','obstacle_events.jsonl']:
  p=c/name;sources.append(dict(case=c.name,path=name,bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
a,b=trials;assert load(a['case']/'obstacle_events.jsonl')[0]['actual_parts']==load(b['case']/'obstacle_events.jsonl')[0]['actual_parts']
for name in ['map/map.pgm','localization_map/map.pgm']:
 assert hashlib.sha256((a['case']/name).read_bytes()).digest()==hashlib.sha256((b['case']/name).read_bytes()).digest()
def pos(x,y):return (int(90+(x+.45)/5.45*850),int(650-(y-5.3)/2.7*390))
def render(t,summary=False):
 im=Image.new('RGB',(1600,900),BG);d=ImageDraw.Draw(im);text(d,(42,23),'同一静态障碍，原始 PPO 与 DWB 绕行对比',37,bold=True);text(d,(44,82),'启动前摆放原资产纸箱｜同一先验 / 估计定位 / 0.8 m/s 限速 / 原安全门｜4× 仿真时间',22,MUTED)
 d.rounded_rectangle((30,125,980,785),18,fill=PANEL);text(d,(56,147),'估计运动轨迹 · 按各自使能时刻对齐',27,bold=True)
 for x in range(6):d.line([pos(x,5.3),pos(x,8)],fill='#354456');text(d,(pos(x,5.3)[0]-5,677),str(x),19,MUTED)
 for y in [5.5,6,6.5,7,7.5,8]:d.line([pos(-.45,y),pos(5,y)],fill='#354456');text(d,(48,pos(-.45,y)[1]-10),str(y),18,MUTED)
 lo=pos(2.15,6.25);hi=pos(2.85,5.75);d.rectangle((lo,hi),fill='#a95062',outline=RED,width=2);text(d,(lo[0]-5,hi[1]+12),'原资产纸箱',20,RED);goal=pos(4.5,6);d.ellipse((goal[0]-10,goal[1]-10,goal[0]+10,goal[1]+10),outline=RED,width=3);text(d,(goal[0]-15,goal[1]+18),'目标',20,RED)
 audits=[]
 for i,r in enumerate(trials):
  n=bisect.bisect_right(r['tt'],t+1e-8);points=[pos(*p['xy'])for p in r['trace'][:n]]
  if len(points)>1:d.line(points,fill=r['color'],width=5)
  if points:
   x,y=points[-1];d.ellipse((x-7,y-7,x+7,y+7),fill=r['color'])
  j=max(0,bisect.bisect_right(r['gt'],t+1e-8)-1);row=r['gate'][j];record_done=t>r['end'];v=row['output'][0]if not record_done else 0.
  dist=sum(math.dist(p['xy'],q['xy'])for p,q in zip(r['trace'][:n],r['trace'][1:n]));y=142+i*291
  d.rounded_rectangle((1003,y,1570,y+270),16,fill=PANEL);text(d,(1030,y+20),r['label'],30,r['color'],True)
  text(d,(1030,y+72),'回放时刻',21,MUTED);text(d,(1305,y+72),f'{min(t,r["end"]):.2f} s',30)
  text(d,(1030,y+118),'累计估计路程',21,MUTED);text(d,(1305,y+118),f'{dist:.2f} m',30)
  text(d,(1030,y+165),'门后线速度',21,MUTED);text(d,(1305,y+165),f'{v:.2f} m/s',30)
  text(d,(1030,y+216),'本轮原生到达，安全门无故障'if summary else ('该轮记录已结束'if record_done else'按原始反馈逐时刻回放'),22,r['color']if summary else MUTED)
  audits.append(dict(case=r['case'].name,display_offset_s=t,last_feedback_stamp=r['trace'][n-1]['stamp']if n else None,last_gate_stamp=row['sim'],enable_stamp=r['start'],recording_ended=record_done,success_summary_visible=summary))
 text(d,(85,729),'橙色：原始 PPO     青色：DWB     红色：纸箱和导航目标',22,MUTED)
 if summary:text(d,(1030,735),'估计到点误差：PPO 3.68 cm / DWB 4.18 cm',21,WHITE)
 text(d,(44,816),'历史成功实验按时间回绘，非第三人称实录；不是纯模型成功率或统计性能排名。',23,MUTED)
 text(d,(44,851),'路程为估计采样累加，含末段抖动；时长包含末段朝向收敛。原始数据和未通过实验均保留。',20,MUTED)
 return im,audits
out=R/'generated';out.mkdir(exist_ok=True);fps=15;end=max(r['end']for r in trials);video=out/'STATIC_PPO_DWB_HISTORY_4X.mp4';w=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'avc1'),fps,(1600,900));assert w.isOpened();audit=[]
for t in np.linspace(0,end,math.ceil(end*fps/4)+1):
 im,rows=render(float(t));w.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR));audit.append(dict(frame=len(audit),trials=rows))
im,rows=render(end,True)
for _ in range(fps*3):w.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR));audit.append(dict(frame=len(audit),trials=rows))
w.release()
for i,t in enumerate([2.,7.,12.,end]):im,_=render(t,i==3);im.save(out/f'STAGE_{i+1:02d}.png')
(out/'TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(x)+'\n'for x in audit));(out/'SOURCE_MANIFEST.json').write_text(json.dumps(sources,indent=2));cap=cv2.VideoCapture(str(video));count=0
while True:
 ok,f=cap.read()
 if not ok:break
 assert f.shape==(900,1600,3);count+=1
cap.release();assert count==len(audit)
for f in audit:
 for r in f['trials']:
  assert r['last_feedback_stamp']is None or r['last_feedback_stamp']<=r['enable_stamp']+r['display_offset_s']+1e-6
  assert r['last_gate_stamp']<=r['enable_stamp']+r['display_offset_s']+1e-6
(out/'VERIFICATION.json').write_text(json.dumps(dict(decoded_frames=count,fps=fps,speed=4,duration_s=count/fps,native_video=False,truth_trajectory_used=False,matched_asset_and_prior=True,success_visible_only_in_postroll=True),indent=2));print('Verified',count,'frames',count/fps,'seconds')
