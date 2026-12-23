"""Known static pilot repeated with observer capture; record originals and comparison separately."""
from pathlib import Path
import json,shutil
r=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01');old=r.parent/'ppo_candidate_20261221_01'

rt=r/'video_runtime_20261223';shutil.copytree(old/'runtime',rt)
p=rt/'viewport_video.py';code=p.read_text()
code=code.replace("  self.stream=(self.root/'frames.csv').open", "  self.fps=2.5;self.interval=1./self.fps\n  self.stream=(self.root/'frames.csv').open")
code=code.replace('target_fps_sim=6.25','target_fps_sim=self.fps').replace('self.next_time=now+.16','self.next_time=now+self.interval');p.write_text(code)

for label,base in [('VideoRaw','StaticRaw'),('VideoDWB','StaticDWB')]:
 c=json.loads((old/('config_'+base+'.json')).read_text());c['visualization'].update(record_video=True,headless=False,viewport_size=[640,360],observer_capture_hz=2.5);c['scope']='Recorded repeat of passed startup static-carton pilot, original V67 vs DWB, observer recording only, original safety retained';(r/('config_'+label+'.json')).write_text(json.dumps(c,indent=2))
s=(old/'run_static_pair.py').read_text().replace(str(old),str(r)).replace("root/'runtime/manage_jetbot.sh'","Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01/video_runtime_20261223/manage_jetbot.sh')").replace('for name in ["StaticPPO","StaticDWB"]:', 'for name in ["VideoRaw","VideoDWB"]:').replace('_20261221_01\')','_20261223_01\')').replace('STATIC_PAIR_RESULT.json','VIDEO_PAIR_20261223_RESULT.json')
exec(compile(s,str(r/'generated_video_pair.py'),'exec'))
