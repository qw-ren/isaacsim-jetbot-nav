"""Composite same-CASE B replan estimates and real completed observer frames."""
from pathlib import Path
import argparse,bisect,csv,importlib.util,json,hashlib
import numpy as np,cv2
from PIL import Image,ImageDraw,ImageOps
p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();R=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('replan',R.parent/'materials_replan/render_replan.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);renderer=m.Renderer(a.case);nav=renderer.nav;gate=renderer.gate;assert nav['passed']and gate['shutdown_zero_published']
rows=[dict(file=r['file'],requested=float(r['requested_sim_s']),completed=float(r['completed_sim_s']))for r in csv.DictReader((a.case/'observer_video/frames.csv').open())];rows.sort(key=lambda r:(r['completed'],r['requested']));assert rows
best=None;available=[]
for r in rows:
 assert Path(r['file']).name==r['file']and r['requested']<=r['completed']
 if best is None or r['requested']>best['requested']:best=r
 available.append(best)
ct=[r['completed']for r in rows];start=max(renderer.start,renderer.feedback_stamps[0],ct[0]);end=min(renderer.end,ct[-1]);assert start<renderer.trigger<renderer.alt['stamp']<end;assert renderer.end-end<=.5
a.output.mkdir(parents=True,exist_ok=False);fps=12;times=list(np.arange(start,end,4/fps))+[end];video=a.output/'DWB_B_NATIVE_REPLAN_4X.mp4';writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'avc1'),fps,(1600,900));assert writer.isOpened();audit=[];cache={};RS=getattr(Image,'Resampling',Image)
def render(t,summary=False):
 im,row=renderer.render(t,summary=False);d=ImageDraw.Draw(im);d.rounded_rectangle((926,128,1568,786),16,fill=m.PANEL);renderer.text(d,(952,151),'本次原始第三人称录像',26,bold=True)
 j=bisect.bisect_right(ct,t)-1;r=available[j];f=a.case/'observer_video'/r['file'];assert r['completed']<=t+1e-8
 if f not in cache:cache.clear();cache[f]=Image.open(f).convert('RGB')
 raw=ImageOps.contain(cache[f],(608,400),RS.LANCZOS);im.paste(raw,(943+(608-raw.width)//2,240+(400-raw.height)//2));d=ImageDraw.Draw(im)
 title='沿原通道行驶'if t<renderer.trigger else'封路已触发，等待替代路径'if t<renderer.alt['stamp']else'换通道绕行，继续导航'
 renderer.text(d,(953,200),title,19,m.TEAL if t>=renderer.alt['stamp']else m.ORANGE)
 if summary:
  renderer.text(d,(953,680),'片尾结果汇总：原生到达 status 4',24,m.TEAL,True);renderer.text(d,(953,724),f'估计到点误差 {100*nav["estimated_goal_error_m"]:.2f} cm',21)
 else:
  renderer.text(d,(953,680),f'当前仿真时刻 {t:.2f}s',23,m.TEAL);renderer.text(d,(953,723),f'画面请求 {r["requested"]:.3f}s / 可用 {r["completed"]:.3f}s',17,m.MUTED)
 d.rectangle((0,810,1600,900),fill=m.BG);renderer.text(d,(44,821),'本次真实DWB B封路实验：估计轨迹与当时路径 + 同CASE观察者实录；4×仿真时间。',20,m.MUTED);renderer.text(d,(44,855),'片尾为结果日志汇总并保持已完成画面；无真值轨迹、地图改写或机器人传送。',19,m.MUTED)
 row.update(observer_file='observer_video/'+r['file'],observer_requested=r['requested'],observer_completed=r['completed'],summary_postroll=summary,same_case=True);return im,row
for i,t in enumerate(times):
 im,row=render(float(t));writer.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR));audit.append(row)
 if i%120==0:print(json.dumps(dict(frame=i,total=len(times))),flush=True)
last,row=render(end,True)
for _ in range(round(1.5*fps)):writer.write(cv2.cvtColor(np.asarray(last),cv2.COLOR_RGB2BGR));audit.append(dict(row))
writer.release();stamps=[max(start,renderer.trigger-2),min(end,renderer.trigger+1),min(end,renderer.alt['stamp']+15),end]
for i,t in enumerate(stamps,1):im,_=render(t,i==4);im.save(a.output/f'B_STAGE_{i:02d}.png')
cap=cv2.VideoCapture(str(video));count=0
while True:
 ok,f=cap.read()
 if not ok:break
 assert f.shape==(900,1600,3);count+=1
cap.release();assert count==len(audit);assert all(r['displayed_plan_stamp']<=r['animation_stamp']+1e-8 and r['displayed_feedback_stamp']<=r['animation_stamp']+1e-8 and r['observer_completed']<=r['animation_stamp']+1e-8 for r in audit)
(a.output/'TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(r)+'\n'for r in audit));used=sorted({r['observer_file']for r in audit});files=[a.case/n for n in ['CASE.json','NAVIGATION_RESULT.json','GATE_RESULT.json','navigation_paths.jsonl','navigation_feedback.jsonl','obstacle_events.jsonl','observer_video/frames.csv','map/map.yaml','map/map.pgm']+used];sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();(a.output/'SOURCE_MANIFEST.json').write_text(json.dumps([dict(path=str(p.relative_to(a.case)),bytes=p.stat().st_size,sha256=sha(p))for p in files],indent=2));report=dict(case=a.case.name,native_status=4,passed=True,estimated_goal_error_m=nav['estimated_goal_error_m'],trigger_sim=renderer.trigger,first_alternate_plan_sim=renderer.alt['stamp'],publication_delta_sim_s=renderer.alt['stamp']-renderer.trigger,delta_scope='Path publication only; not end-to-end response latency.',clip_start_sim=start,clip_end_sim=end,frames=count,seconds=count/fps,fps=fps,speed=4,postroll_result_summary_s=1.5,source_capture_size=[640,360],size=[1600,900],codec='H264 avc1',same_case_observer=True,no_future_frames=True,no_truth_trajectory=True,gate_fault=gate['fault'],shutdown_zero_published=True,full_decode_passed=True)
(a.output/'VERIFICATION.json').write_text(json.dumps(report,indent=2));files=[p for p in a.output.iterdir()if p.is_file()];(a.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=p.name,bytes=p.stat().st_size,sha256=sha(p))for p in files]),indent=2));print(json.dumps(report))
