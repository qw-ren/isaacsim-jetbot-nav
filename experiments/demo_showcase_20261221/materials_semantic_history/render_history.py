"""Replay one actual successful persisted-map semantic mission, without observer substitutions."""
from pathlib import Path
import json,bisect,math,hashlib
import cv2,numpy as np,yaml
from PIL import Image,ImageDraw,ImageFont
R=Path(__file__).resolve().parent
BASE=Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse/ppo_review_20261221/semantic_demo_01')
C=BASE/'artifacts/demo_region_reload_20261221_01'
TASK='demo_far_execute01';PRE='demo_far_preview01'
def read(p):return [json.loads(x)for x in p.read_text().splitlines()if x.strip()]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
res=json.loads((C/f'semantic_tasks/{TASK}.json').read_text());pre=json.loads((C/f'semantic_tasks/{PRE}.json').read_text());assert res['passed']and res['state']=='SUCCEEDED'and res['native_status']==4
assert json.loads((C/'GATE_RESULT.json').read_text())['fault']is None and res['disarmed']is True
cfg=json.loads((C/'CASE.json').read_text());assert cfg['navigation']['semantic']['mapping_updates_enabled']is False
stored=BASE/'stored_map/NAVIGATION_REGIONS.json';regions=json.loads(stored.read_text());assert regions['world_to_map']['planning_map_sha256']==sha(C/'map/map.pgm')
events=[e for e in read(C/'semantic_tasks.jsonl')if e.get('task_id')in [TASK,PRE]];execution=[e for e in events if e['task_id']==TASK];query=events[0]['stamp'];nav=next(e['stamp']for e in execution if e['state']=='NAVIGATING');selected=next(e['stamp']for e in execution if e['state']=='SELECTED');preview_selected=next(e['stamp']for e in events if e['task_id']==PRE and e['state']=='SELECTED');success=next(e['stamp']for e in execution if e['state']=='SUCCEEDED');assert abs(success-res['finished_stamp'])<1e-6
poses=[]
for row in read(C/'localization_probe.jsonl'):
 p=row.get('transforms',{}).get('map->chassis')
 if p and p['stamp']>=query:poses.append(dict(stamp=p['stamp'],xy=p['xyz'][:2]))
poses.sort(key=lambda r:r['stamp']);ts=[p['stamp']for p in poses];assert poses
m=yaml.safe_load((C/'map/map.yaml').read_text());raw=Image.open(C/'map'/m['image']).convert('RGB');ox,oy=m['origin'][:2];resolution=m['resolution'];bounds=(-16.,3.,3.,28.)
x0,y0,x1,y1=bounds;crop=(round((x0-ox)/resolution),round(raw.height-(y1-oy)/resolution),round((x1-ox)/resolution),round(raw.height-(y0-oy)/resolution));bgmap=raw.crop(crop).resize((540,710),getattr(Image,'Resampling',Image).NEAREST)
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc';BG='#101c2c';PANEL='#19283b';W='#eef4fc';M='#a7b8cc';TEAL='#40d4ce';ORANGE='#ffad41';RED='#ff657c';PURPLE='#bca0ff'
def text(d,xy,s,size=23,color=W,bold=False):d.text(xy,s,font=ImageFont.truetype(BOLD if bold else FONT,size),fill=color)
def point(p):return (int(160+(p[0]-x0)/(x1-x0)*540),int(150+(y1-p[1])/(y1-y0)*710))
def draw(t):
 im=Image.new('RGB',(1600,900),BG);d=ImageDraw.Draw(im);text(d,(42,20),'保存的语义地图 → 中文查询 → 自主到达',38,bold=True);text(d,(44,77),'12月21日原生成功任务日志回绘｜关闭检测与建图更新，加载已有视觉区域地图｜4× 仿真时间',22,M)
 d.rounded_rectangle((30,126,830,875),18,fill=PANEL);im.paste(bgmap,(160,150));d=ImageDraw.Draw(im)
 for o in regions['objects']:
  if not (x0<=o['position_xy'][0]<=x1 and y0<=o['position_xy'][1]<=y1):continue
  x,y=point(o['position_xy']);d.ellipse((x-4,y-4,x+4,y+4),fill=ORANGE)
 if t>=preview_selected:
  plan=res['planned_path']if t>=selected else pre['planned_path'];d.line([point(p)for p in plan],fill=PURPLE,width=4);target=point(res['selected_object']['position_xy']);d.ellipse((target[0]-11,target[1]-11,target[0]+11,target[1]+11),outline=RED,width=3);goal=point(res['goal']);d.line([(goal[0]-9,goal[1]),(goal[0]+9,goal[1])],fill=RED,width=3);d.line([(goal[0],goal[1]-9),(goal[0],goal[1]+9)],fill=RED,width=3)
 n=bisect.bisect_right(ts,t+1e-8);trace=[point(p['xy'])for p in poses[:n]]
 if len(trace)>1:d.line(trace,fill=TEAL,width=5)
 if trace:
  x,y=trace[-1];d.ellipse((x-6,y-6,x+6,y+6),fill=TEAL)
 text(d,(730,150),'局部视图',18,M);text(d,(730,180),'橙：区域',18,ORANGE);text(d,(730,214),'青：轨迹',18,TEAL);text(d,(730,248),'紫：路径',18,PURPLE);text(d,(730,282),'红：目标',18,RED)
 d.rounded_rectangle((855,126,1570,875),18,fill=PANEL);text(d,(890,155),'“'+res['request']['text']+'”',36,bold=True);text(d,(890,216),'地图共29个确认区域 · 存档直接重用',24,M)
 stages=[('存档地图已加载',query,'先验几何底图＋RGB-D累积语义层'),('模型选择语义区域',preview_selected,'最远箱堆区域 0029；不是独立箱子身份'),('原生路径检查与确认',selected,'预览和执行同区；路径 26.22 m'),('导航实际行驶',nav,'DWB 局部控制；FAST-LIVO＋AMCL 估计'),('原生到达',success,'SUCCEEDED / Nav2 status = 4')]
 for i,(title,stamp,detail) in enumerate(stages):
  active=t>=stamp;y=281+i*87;d.rounded_rectangle((880,y,1543,y+73),10,fill='#244447'if active else '#243347');text(d,(901,y+7),f'{i+1:02d}  '+title,24,TEAL if active else M,True);text(d,(902,y+40),detail,19,M)
 text(d,(891,740),f'仿真时刻 {t:.2f} s',28)
 text(d,(891,789),f'估计到点误差 {100*res["final_estimated_goal_error_m"]:.2f} cm，结束停用'if t>=success else'按真实事件推进，成功结果仅在实际完成后显示',22,TEAL if t>=success else M)
 text(d,(891,838),'历史日志回绘，非第三人称实录；未读取真值轨迹。',19,M)
 return im,dict(sim=t,last_pose_stamp=ts[n-1]if n else None,preview_path_visible=t>=preview_selected,execution_plan_visible=t>=selected,success_visible=t>=success)
out=R/'generated';out.mkdir(exist_ok=True);fps=12;video=out/'PERSISTENT_SEMANTIC_NAV_HISTORY_4X.mp4';writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'avc1'),fps,(1600,900));assert writer.isOpened();audits=[]
for t in np.linspace(query,success,math.ceil((success-query)*fps/4)+1):
 im,a=draw(float(t));writer.write(cv2.cvtColor(np.array(im),cv2.COLOR_RGB2BGR));audits.append(a)
im,a=draw(success)
for _ in range(fps*3):writer.write(cv2.cvtColor(np.array(im),cv2.COLOR_RGB2BGR));audits.append(a)
writer.release()
for i,t in enumerate([query,selected+.02,(nav+success)/2,success]):im,_=draw(t);im.save(out/f'STAGE_{i+1:02d}.png')
(out/'TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(a)+'\n'for a in audits));sources=[C/'CASE.json',C/f'semantic_tasks/{TASK}.json',C/f'semantic_tasks/{PRE}.json',C/'semantic_tasks.jsonl',C/'localization_probe.jsonl',C/'map/map.yaml',C/'map/map.pgm',stored];(out/'SOURCE_MANIFEST.json').write_text(json.dumps([dict(path=str(p.relative_to(BASE)),bytes=p.stat().st_size,sha256=sha(p))for p in sources],indent=2))
for a in audits:assert a['last_pose_stamp']is None or a['last_pose_stamp']<=a['sim']+1e-8
cap=cv2.VideoCapture(str(video));count=0
while True:
 ok,frame=cap.read()
 if not ok:break
 assert frame.shape==(900,1600,3);count+=1
cap.release();assert count==len(audits)
(out/'VERIFICATION.json').write_text(json.dumps(dict(case=C.name,task_id=TASK,fps=fps,speed=4,decoded_frames=count,duration_s=count/fps,success_stamp=success,native_status=res['native_status'],estimated_goal_error_m=res['final_estimated_goal_error_m'],historical_log_visualization=True,native_screen_recording=False,new_phrase_trial_substituted=False,uses_truth=False,all_time_checks_passed=True),indent=2));print('Verified semantic history',count,'frames',count/fps,'seconds')
