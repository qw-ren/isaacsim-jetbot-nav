"""Assemble verified clips and boards with explicit chapter/source labels. Silent."""
from pathlib import Path
import argparse,cv2,json,hashlib,math
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageOps
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--native-b',type=Path);a=p.parse_args();R=Path(__file__).resolve().parent;B=R.parent;a.output.mkdir(parents=True,exist_ok=False)
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';BG='#101c2c';MUTED='#afbed0';WHITE='#eef4fc';TEAL='#40d4ce';RS=getattr(Image,'Resampling',Image)
items=[
 ('系统闭环',R/'boards/SYSTEM_CLOSED_LOOP.png',5.,'当前系统示意；非运行画面'),
 ('巡场构建语义地图',B/'materials_mapping/generated/SEMANTIC_MAPPING_HISTORY_4X.mp4',None,'12月16日历史RGB-D数据按时间回绘；4×仿真时间'),
 ('换一种说法',B/'materials_language/runtime02/RUNTIME_LANGUAGE_RESULTS.png',5.,'12月23日真实任务结果：4条路径预览＋4项拒绝＋1次执行成功'),
 ('加载地图并自主导航',B/'materials_mapping/native02/SEMANTIC_NAVIGATION_4X.mp4',None,'12月23日同次原生执行＋观察者录像；4×仿真时间'),
 ('同一静态纸箱，PPO与DWB',B/'materials_static/generated/STATIC_PPO_DWB_HISTORY_4X.mp4',None,'12月21日两者到达的历史配对数据回绘；单次案例'),
 ('原始PPO绕箱实录',B/'materials_static_native/ppo/OBSERVER_NATIVE_4X.mp4',None,'12月23日原始V67第三人称录像；4×仿真时间'),
 ('复验保留能力边界',B/'materials_static_native/original_pair/ORIGINAL_NATIVE_PAIR.png',4.,'12月23日新配对：PPO到达；DWB末段未到达，不以历史成功替换'),
 ('通道突然封路',B/'materials_replan/generated/DWB_B_REPLAN_HISTORY_4X.mp4',None,'12月21日DWB动态B历史数据回绘；不代表PPO已通过B'),
 ('可复现的种子场景',R/'boards/SEED_LAYOUT_GALLERY.png',5.,'生成布局展示；Seed3001仅DWB到达，PPO缺测停车'),
 ('定位方案选择依据',R/'boards/LOCALIZATION_SAME_INPUT.png',5.,'10月29日同输入离线比较；真值仅评分，非在线性能基准')]
if a.native_b:
 v=json.loads((a.native_b.parent/'VERIFICATION.json').read_text());assert v['passed']and v['native_status']==4 and v['same_case_observer']
 items[7]=('通道突然封路',a.native_b.resolve(),None,'12月23日DWB真实B封路：同次路径与跟随实录；4×仿真时间')
fps=15;size=(1600,900);video=a.output/'WAREHOUSE_DEMO_REEL.mp4';writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'avc1'),fps,size);assert writer.isOpened();chapters=[];frame_count=0;stages=[]
def emit(im):
 global frame_count
 writer.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR));frame_count+=1
def font(size):return ImageFont.truetype(FONT,size)
def card(index,title,sub):
 im=Image.new('RGB',size,BG);d=ImageDraw.Draw(im);d.text((90,210),f'{index:02d} / 仓储导航集成演示',font=font(25),fill=TEAL);d.text((90,300),title,font=font(55),fill=WHITE);d.text((90,430),sub,font=font(23),fill=MUTED);d.line((90,530,1510,530),fill=TEAL,width=3);d.text((90,590),'展示来自实测记录；各章节保留采集日期与画面类型。',font=font(23),fill=MUTED);return im
for index,(title,src,seconds,label)in enumerate(items,1):
 assert src.exists(),src
 start=frame_count/fps;intro=card(index,title,label)
 for _ in range(round(1.2*fps)):emit(intro)
 if src.suffix=='.mp4':
  cap=cv2.VideoCapture(str(src));assert cap.isOpened();sfps=cap.get(cv2.CAP_PROP_FPS);n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT));duration=n/sfps;target_count=round(duration*fps);current=-1;frame=None
 else:duration=seconds;target_count=round(duration*fps);still=Image.open(src).convert('RGB')
 first=frame_count
 for i in range(target_count):
  if src.suffix=='.mp4':
   wanted=min(n-1,int(i/fps*sfps))
   while current<wanted:
    ok,frame=cap.read();assert ok,src;current+=1
   im=Image.fromarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
  else:im=still
  out=Image.new('RGB',size,BG);im=ImageOps.contain(im,(1536,864),RS.LANCZOS);out.paste(im,((1600-im.width)//2,(864-im.height)//2));d=ImageDraw.Draw(out);d.text((28,868),f'{index:02d}  {title}  |  {label}',font=font(18),fill=MUTED);emit(out)
  if i==target_count//2:
   name=f'CHAPTER_{index:02d}.png';out.save(a.output/name);stages.append(name)
 if src.suffix=='.mp4':cap.release()
 chapters.append(dict(index=index,title=title,source=str(src.relative_to(B)),source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),label=label,start_seconds=start,content_start_seconds=first/fps,end_seconds=frame_count/fps,input_seconds=duration,output_content_seconds=target_count/fps,resampling='Existing 4x clip preserved at wall-video speed; frame hold/drop only to normalize output fps'if src.suffix=='.mp4'else'Static presentation board; not simulation footage'))
 print(json.dumps(dict(chapter=index,title=title,end_seconds=frame_count/fps),ensure_ascii=False),flush=True)
end=Image.new('RGB',size,BG);d=ImageDraw.Draw(end);d.text((85,110),'已跑通闭环，也保留尚未解决的问题',font=font(44),fill=WHITE)
for y,t,color in [(260,'语义地图：巡场积累 → 保存重载 → 语言选目标 → 自主到达',TEAL),(355,'局部控制：原始PPO静态绕箱；DWB动态封路有成功证据',TEAL),(450,'保留问题：复杂缺测下PPO停车、DWB末段姿态稳定收敛', '#ffad41'),(590,'所有成功、未到达与配置无效记录均有来源；单次案例不作算法总体排名。',MUTED)]:d.text((85,y),t,font=font(28 if y!=590 else 23),fill=color)
for _ in range(5*fps):emit(end)
end.save(a.output/'END_SUMMARY.png');writer.release();cap=cv2.VideoCapture(str(video));decoded=0
while True:
 ok,frame=cap.read()
 if not ok:break
 assert frame.shape==(900,1600,3);decoded+=1
cap.release();assert decoded==frame_count
report=dict(video=video.name,frames=decoded,fps=fps,seconds=decoded/fps,codec='H264 avc1',size=list(size),silent=True,chapter_cards_added=True,original_sources_not_overwritten=True,chapters=chapters,full_decode_passed=True,scope='Curated presentation of dated recorded experiments and boards; not a continuous live run or overall success-rate benchmark.')
(a.output/'CHAPTERS_AND_VERIFICATION.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();files=[f for f in a.output.iterdir()if f.is_file()];(a.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=f.name,bytes=f.stat().st_size,sha256=sha(f))for f in files]),indent=2));print(json.dumps({k:v for k,v in report.items()if k!='chapters'},ensure_ascii=False))
