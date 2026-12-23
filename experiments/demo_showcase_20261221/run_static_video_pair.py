"""Known static pilot repeated with observer capture; record originals and comparison separately."""
from pathlib import Path
import json
r=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01');old=r.parent/'ppo_candidate_20261221_01'
for label,base in [('VideoRaw','StaticRaw'),('VideoDWB','StaticDWB')]:
 c=json.loads((old/('config_'+base+'.json')).read_text());c['visualization'].update(record_video=True,headless=False,viewport_size=[960,540]);c['scope']='Recorded repeat of passed startup static-carton pilot, original V67 vs DWB, observer recording only, original safety retained';(r/('config_'+label+'.json')).write_text(json.dumps(c,indent=2))
s=(old/'run_static_pair.py').read_text().replace(str(old),str(r)).replace("root/'runtime/manage_jetbot.sh'","Path('/home/admin/jetbot-warehouse/ppo_candidate_20261221_01/runtime/manage_jetbot.sh')").replace('for name in ["StaticPPO","StaticDWB"]:', 'for name in ["VideoRaw","VideoDWB"]:').replace('_20261221_01\')','_20261222_01\')').replace('STATIC_PAIR_RESULT.json','VIDEO_PAIR_RESULT.json')
exec(compile(s,str(r/'generated_video_pair.py'),'exec'))
