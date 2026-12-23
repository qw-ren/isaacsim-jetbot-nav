"""Prepare isolated seed trials; no changes to stable deployment or safety nodes."""
from pathlib import Path
import json,shutil
r=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01');old=r.parent/'ppo_candidate_20261221_01';runtime=r/'seed_runtime';shutil.copytree(old/'runtime',runtime)
script=(r/'apply_seeded_capture_scene.py').read_text();(runtime/'apply_seeded_capture_scene.py').write_text(script)
p=runtime/'manage_jetbot.sh';s=p.read_text();needle=' exec python3 "$jetbot_case/source/supervise.py" --case "$jetbot_case"'
assert s.count(needle)==1;s=s.replace(needle,' /home/admin/isaacsim/python.sh "$jetbot_case/source/apply_seeded_capture_scene.py" --case "$jetbot_case"\n'+needle);p.write_text(s)
for seed,goal in [(1001,[4.5,12.,1.5707963267948966]),(3001,[0.,12.,1.5707963267948966])]:
 for label,source in [('Raw','StaticRaw'),('DWB','StaticDWB')]:
  c=json.loads((old/('config_'+source+'.json')).read_text());c['goals']=[goal];c['obstacles']=[];c['capture_seed']=seed;c['warehouse_module']='/home/admin/jetbot-warehouse/team_merge_20261126_01/warehouse';c['seed_protected_zones']=[[-1.,5.,1.,7.]];c['seed_paint_prior']=False;c['scope']='Native seeded static obstacle paired pilot, identical layout/route per pair, original V67 vs DWB, no prior obstacle painting';c['timeout_wall_s']=220;c['nominal_route_length_m']=9 if seed==1001 else 6
  (r/('config_Seed'+str(seed)+label+'.json')).write_text(json.dumps(c,indent=2))
s=(old/'run_static_pair.py').read_text().replace(str(old),str(r)).replace("root/'runtime/manage_jetbot.sh'","root/'seed_runtime/manage_jetbot.sh'").replace('for name in ["StaticPPO","StaticDWB"]:', 'for name in ["Seed1001Raw","Seed1001DWB","Seed3001Raw","Seed3001DWB"]:').replace('STATIC_PAIR_RESULT.json','SEED_PAIR_RESULT.json').replace("case.name,'100'","case.name,'180'")
(r/'run_seed_pairs.py').write_text(s)
print(r)
