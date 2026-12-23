#!/usr/bin/env python3
"""Replay goal screening against a recorded costmap; no ROS or motion commands."""
import argparse,json,sys
from pathlib import Path
from types import SimpleNamespace as NS
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jetbot_semantic_nav'))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'perception'))
from jetbot_semantic_nav.core import grid_cost,distance_to_object
from jetbot_semantic_nav.planar_objects import point_approaches
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--snapshot',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if a.output.exists():raise FileExistsError(a.output)
case=json.loads((a.snapshot/'CASE.json').read_text());cfg=case['navigation']['semantic']
r=json.loads((a.snapshot/'SEMANTIC_STATUS.json').read_text())['result'];g=json.loads(next(a.snapshot.glob('query_costmap_*.json')).read_text());o=g['origin'];q=o['orientation_xyzw']
grid=NS(metadata=NS(origin=NS(position=NS(x=o['position'][0],y=o['position'][1]),orientation=NS(x=q[0],y=q[1],z=q[2],w=q[3])),resolution=g['resolution'],size_x=g['size_x'],size_y=g['size_y']),data=g['data'])
obj=r['objects'][0];required=cfg['planning_radius_m']+cfg['footprint_padding_m']+cfg['approach_margin_m']-.001
result={'scope':'same recorded costmap goal screening only; no native path planning or navigation acceptance','selected_object':obj,'required_object_clearance_m':required,'max_goal_cost':cfg.get('max_goal_cost',20),'variants':{}}
for name,count in [('original_three',3),('retreat_search',cfg['approach_samples'])]:
 rows=[]
 for target in point_approaches(obj,cfg['planning_radius_m'],cfg['footprint_padding_m'],cfg['approach_margin_m'],count):
  cost=grid_cost(grid,target);blocking=[x['object_id']for x in r['obstacle_objects']if distance_to_object(target,x)<required]
  rows.append(dict(goal=target,goal_cost=cost,blocking_object_ids=blocking,goal_screen_passed=cost<=result['max_goal_cost']and not blocking))
 result['variants'][name]={'candidates':rows,'goal_screen_passed':sum(x['goal_screen_passed']for x in rows)}
a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps({k:v['goal_screen_passed']for k,v in result['variants'].items()}))
