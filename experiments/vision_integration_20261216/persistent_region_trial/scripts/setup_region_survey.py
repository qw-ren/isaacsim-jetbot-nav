from pathlib import Path
import json,shutil,math
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent01';d.mkdir()
shutil.copytree(r/'runtime',d/'runtime');shutil.copytree(r/'repo/ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav',d/'runtime/jetbot_semantic_nav',dirs_exist_ok=True);shutil.copy(r/'repo/isaac_sim/jetbot_fastlivo/supervise.py',d/'runtime/supervise.py')
c=json.loads((r/'region_trial01/config.json').read_text());s=c.pop('semantic');s['persistent_regions']=True
c['surface_mapping']=s;c['goals']=[[-13,6,math.pi/2],[-13,26.5,0],[-7,26.5,-math.pi/2],[-7,6,0],[0,6,0]];c['route_mode']='sequential';c['timeout_wall_s']=1600;c['nominal_route_length_m']=67;c['scope']='First persistent semantic survey candidate: two rack aisles and return to declared origin; static centre clearance >=0.85m; no truth'
(d/'survey.json').write_text(json.dumps(c,indent=2));print(d)
