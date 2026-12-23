#!/usr/bin/env python3
"""Post-run endpoint and target observation audit; no algorithm corrections."""
import argparse,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True);p.add_argument('--task',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if a.output.exists():raise FileExistsError(a.output)
r=json.loads((a.case/'semantic_tasks'/(a.task+'.json')).read_text());goal=r['goal'];target=r['selected_object'];obs=[json.loads(x)for x in(a.case/'visual_observations.jsonl').read_text().splitlines()];rows=[dict(o,acquisition_stamp=b['packet']['stamp'],received_wall=b['received_wall'])for b in obs for o in b['packet']['objects']if o['class_name']==target['class_name']and math.dist(o['position_xy'],target['position_xy'])<.45];accepted=[x for x in rows if x['confidence']>=.65]
probe=[json.loads(x)for x in(a.case/'localization_probe.jsonl').read_text().splitlines()];pose=next(x['transforms']['map->chassis']for x in reversed(probe)if 'map->chassis'in x['transforms']);qx,qy,qz,qw=pose['xyzw'];yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz));truth=json.loads((a.case/'truth_trajectory.jsonl').read_text().splitlines()[-1]);registration=json.loads((a.case/'CASE.json').read_text())['navigation']['semantic']['world_to_map'];assert registration['translation']==[0.,0.,0.]and registration['rotation_xyzw']==[0.,0.,0.,1.],'This evaluation expects the recorded identity map registration'
out=dict(state=r['state'],reason=r.get('reason'),disarmed=r.get('disarmed'),goal=goal,selected_visual_target=target,
         final_estimated_xyz=pose['xyz'],estimated_position_error_m=math.dist(pose['xyz'][:2],goal[:2]),estimated_yaw_error_rad=abs(math.atan2(math.sin(yaw-goal[2]),math.cos(yaw-goal[2]))),
         offline_truth_position_error_m=math.dist(truth['xyz'][:2],goal[:2]),truth_scope='offline evaluation only, identity world/map registration; no navigation truth input',
         observations_within_045m=len(rows),last_nearby_observation=rows[-1],last_confident_nearby_observation=accepted[-1],
         object_accuracy_qualified=False,navigation_arrival_passed=False)
a.output.write_text(json.dumps(out,ensure_ascii=False,indent=2));print(json.dumps({k:out[k]for k in ['state','reason','estimated_position_error_m','estimated_yaw_error_rad','offline_truth_position_error_m']},indent=2))
