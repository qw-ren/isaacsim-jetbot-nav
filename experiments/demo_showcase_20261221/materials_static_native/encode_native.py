"""Encode one actual successful observer recording at 4x; no truth input or substitution."""
from pathlib import Path
import argparse,bisect,csv,json,math,hashlib
import cv2,numpy as np
from PIL import Image,ImageDraw,ImageFont
p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--label',required=True);a=p.parse_args();case=a.case
nav=json.loads((case/'NAVIGATION_RESULT.json').read_text());gate_result=json.loads((case/'GATE_RESULT.json').read_text());assert nav['passed']and nav['native_status']==4 and gate_result['fault']is None and gate_result['shutdown_zero_published']
gates=[json.loads(x)for x in(case/'gate_states.jsonl').read_text().splitlines()if x.strip()];gates=[r for r in gates if r.get('sim')is not None];gt=[r['sim']for r in gates];assert all(x<=y for x,y in zip(gt,gt[1:]));enable=next(r['sim']for r in gates if r['armed'])
rows=list(csv.DictReader((case/'observer_video/frames.csv').open()));rows=[dict(file=r['file'],requested=float(r['requested_sim_s']),completed=float(r['completed_sim_s']))for r in rows];rows.sort(key=lambda r:(r['completed'],r['requested']));assert rows
available=[];best=None
for r in rows:
 assert Path(r['file']).name==r['file']and r['requested']<=r['completed']
 if best is None or r['requested']>=best['requested']:best=r
 available.append(best)
ct=[r['completed']for r in rows];start=max(ct[0],enable-.2);end=ct[-1];assert end>start
a.output.mkdir(parents=True,exist_ok=False);video=a.output/'OBSERVER_NATIVE_4X.mp4';fps=20;times=list(np.arange(start,end,4/fps))+[end];w=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'avc1'),fps,(1280,720));assert w.isOpened();font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',25);audit=[];cache={}
for i,t in enumerate(times):
 r=available[bisect.bisect_right(ct,t)-1];assert r['completed']<=t+1e-9;f=case/'observer_video'/r['file']
 if r['file']not in cache:
  cache.clear();cache[r['file']]=Image.open(f).convert('RGB').resize((1280,720),getattr(Image,'Resampling',Image).LANCZOS)
 im=cache[r['file']].copy();d=ImageDraw.Draw(im);d.rectangle((0,0,1280,50),fill='#101c2c');d.text((20,8),a.label+'  |  原始第三人称录像  |  4× 仿真时间',font=font,fill='#eef4fc');j=bisect.bisect_right(gt,t)-1;g=gates[j]if j>=0 else None
 d.rectangle((0,675,1280,720),fill='#101c2c');speed=g['output'][0]if g else 0.;d.text((20,680),f'仿真 {t:.2f} s    门后线速度 {speed:.2f} m/s    仅裁剪/放大/加字幕，未修改运动画面',font=font,fill='#eef4fc')
 w.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR));audit.append(dict(frame=i,sim=float(t),observer_file='observer_video/'+r['file'],requested=r['requested'],completed=r['completed'],gate_stamp=g['sim']if g else None))
w.release();cap=cv2.VideoCapture(str(video));count=0
while True:
 ok,f=cap.read()
 if not ok:break
 assert f.shape==(720,1280,3);count+=1
cap.release();assert count==len(times)
for k,fraction in enumerate([0,.35,.7,1],1):
 index=round((count-1)*fraction);cap=cv2.VideoCapture(str(video));cap.set(cv2.CAP_PROP_POS_FRAMES,index);ok,frame=cap.read();cap.release();assert ok;cv2.imwrite(str(a.output/f'STAGE_{k:02d}.png'),frame)
(a.output/'TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(r)+'\n'for r in audit));used=sorted({r['observer_file']for r in audit});sources=[case/'CASE.json',case/'NAVIGATION_RESULT.json',case/'GATE_RESULT.json',case/'gate_states.jsonl',case/'observer_video/frames.csv']+[case/n for n in used];sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest();(a.output/'SOURCE_MANIFEST.json').write_text(json.dumps([dict(path=str(f.relative_to(case)),bytes=f.stat().st_size,sha256=sha(f))for f in sources],indent=2));report=dict(case=case.name,label=a.label,native_passed=True,native_status=4,gate_fault=None,estimated_goal_error_m=nav['estimated_goal_error_m'],clip_start_sim_s=start,clip_end_sim_s=end,output_seconds=count/fps,speed=4,fps=fps,decoded_frames=count,original_capture_size=list(Image.open(sources[-1]).size),output_size=[1280,720],live_screen_capture_source=True,postproduction='Time-preserving 4x observer sampling, resize and captions only',no_truth_input=True,all_observer_frames_completed_before_display=True);(a.output/'VERIFICATION.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));files=[f for f in a.output.iterdir()if f.is_file()];(a.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=f.name,bytes=f.stat().st_size,sha256=sha(f))for f in files]),indent=2));print(json.dumps(report,ensure_ascii=False))
