#!/usr/bin/env python3
"""No-ROS per-scan diagnostic using captured actual path/estimated odom/exact TF.
Does not claim to reproduce wall-rate timers, mux/gate or a live proposal stream.
"""
import argparse,json,math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rl/deployment'))
from ppo_policy_core import (load_policy,scan_to_sectors,observation,path_target_in_chassis,point_in_chassis,
 normalized_action,physical_action,goal_approach_action,EXPECTED_LIMITS)

def seconds(s):return s['sec']+s['nanosec']*1e-9

def replay_row(row,model,payload):
 source=row['inputs']['scan'];scan=source['data'];ranges=[]
 for value,kind in zip(scan['ranges'],source['invalid_encoding']):
  ranges.append(float('nan')if kind=='nan'else math.inf if kind=='positive_inf'else -math.inf if kind=='negative_inf'else value)
 ranges=np.asarray(ranges,float);finite=np.isfinite(ranges);valid=finite&(ranges>=scan['range_min'])&(ranges<=scan['range_max'])
 if not np.array_equal(valid,source['valid_mask'])or not np.array_equal(finite,source['finite_mask']):raise ValueError('Lossless mask check failed')
 distances,coverage=scan_to_sectors(ranges,scan['angle_min'],scan['angle_increment'],scan['range_min'],scan['range_max'])
 angles=scan['angle_min']+np.arange(len(ranges))*scan['angle_increment'];bins_float=((angles+math.pi)%(2*math.pi))*(72/(2*math.pi));rounded=np.rint(bins_float)
 bins=np.where(np.abs(bins_float-rounded)<2e-5,rounded,bins_float).astype(np.int64)%72
 counts=np.bincount(bins[valid],minlength=72);total=np.bincount(bins,minlength=72);mins=np.full(72,np.inf);np.minimum.at(mins,bins[valid],ranges[valid])
 odom=row['inputs']['odom']['data'];path=row['inputs']['path']['data'];obs=None;context_error=None;target=goal=None;remaining=None
 try:
  if not row['T_chassis_path_at_odom']:raise ValueError('missing estimated acquisition-time TF')
  if row['tf_source']!=path['header']['frame_id']or odom['child_frame_id']!='chassis':raise ValueError('frame mismatch')
  points=[(p['pose']['position']['x'],p['pose']['position']['y'])for p in path['poses']]
  target,remaining=path_target_in_chassis(points,row['T_chassis_path_at_odom']);goal=point_in_chassis(points[-1],row['T_chassis_path_at_odom'])
  velocity=(odom['twist']['twist']['linear']['x'],odom['twist']['twist']['angular']['z']);obs=observation(distances,coverage,target,velocity)
 except Exception as exc:context_error=str(exc)
 fault=None
 for name,wall_limit,sim_limit in [('clock',.5,.5),('scan',.8,.3),('odom',.5,.3),('path',None,2.)]:
  if (wall_limit is not None and row['wall_ages'][name]>wall_limit)or not -.025<=row['sim_ages'][name]<=sim_limit:
   fault=name+' stale at captured snapshot';break
 if fault is None and not np.all(coverage==1):fault='scan has unknown sectors; checkpoint was trained on complete scans'
 if fault is None and context_error:fault=context_error
 proposal=[0.,0.];action_source='safe_zero'
 if fault is None:
  action=goal_approach_action(obs,goal,remaining,EXPECTED_LIMITS,float(payload.get('goal_tolerance_m',.05)))
  action_source='terminal_controller'if action is not None else'actor'
  if action is None:action=normalized_action(model,obs)
  proposal=list(physical_action(action))
 return dict(scan_event_id=row['scan_event_id'],scan_stamp=seconds(scan['header']['stamp']),
  sample_sim=row['sample_sim'],sample_wall=row['sample_wall'],event_ids=row['event_ids'],
  raw_scan=scan,finite_mask=source['finite_mask'],valid_mask=source['valid_mask'],invalid_encoding=source['invalid_encoding'],
  sector_total_beams=total.tolist(),sector_valid_beams=counts.tolist(),coverage=coverage.tolist(),
  sector_min_valid_m=[float(v)if math.isfinite(v)else None for v in mins],sector_distance_normalized=distances.tolist(),
  observation_148=obs.tolist()if obs is not None else None,observation_context_error=context_error,
  observation_scope='actual captured latest inputs; diagnostic observation may be computed even when deployment would reject scan first',
  offline_candidate_proposal=proposal,computed_stamp=row['sample_sim'],fault=fault,action_source=action_source,
  actual_live_policy_proposal=False,published_topics=[])

def main():
 p=argparse.ArgumentParser();p.add_argument('--capture',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
 p.add_argument('--checkpoint',type=Path,default=Path(__file__).resolve().parents[1]/'rl/checkpoints/jetbot_ppo_best_policy.pt');a=p.parse_args()
 if a.output.exists():raise FileExistsError(a.output)
 model,payload=load_policy(a.checkpoint);a.output.mkdir();faults={};samples=observations=0
 with(a.output/'frames.jsonl').open('x')as out:
  for line in(a.capture/'aligned.jsonl').read_text().splitlines():
   result=replay_row(json.loads(line),model,payload);out.write(json.dumps(result,allow_nan=False)+'\n');samples+=1;observations+=int(result['observation_148']is not None)
   key=result['fault']or'admitted';faults[key]=faults.get(key,0)+1
 summary=dict(samples=samples,actual_context_148=observations,faults=faults,synthetic_context=False,ros_imported=False,published_topics=[],
  scope='per-aligned-scan diagnostic, not timer/mux/gate replay; actual Nav2 commands retained separately in raw bag')
 (a.output/'RESULT.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
if __name__=='__main__':main()
