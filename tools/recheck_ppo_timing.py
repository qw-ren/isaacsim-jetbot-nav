#!/usr/bin/env python3
"""Replay slow simulation clocks against the unchanged command lease; no ROS."""
import argparse,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaac_sim/jetbot_fastlivo'))
from extension_core import CommandLease
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',type=Path,action='append',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if a.output.exists():raise FileExistsError(a.output)
result=[]
for case in [*a.case,None]:
 if case is None:wall=np.arange(0.,8.,.02);sim=wall.copy()
 else:
  rows=[json.loads(x)for x in(case/'control_audit.jsonl').read_text().splitlines()];rows=[x for x in rows if x['sim']>=15.]
  if len(rows)<100:raise ValueError('Need at least 100 post-startup samples after sim15s')
  wall=np.array([x['wall']for x in rows]);sim=np.array([x['sim']for x in rows]);wall-=wall[0];sim-=sim[0]
 ticks=np.arange(0,wall[-1],.04);clock=np.interp(ticks,wall,sim);lease=CommandLease();last=-1.;fault=None;proposals=[]
 for w,s in zip(ticks,clock):
  if last<0 or s-last>=.2-1e-9:
   lease.accept([.2,0.],float(s),float(w),float(s));last=s;proposals.append(float(w))
  lease.output(float(w),float(s))
  if lease.fault:
   fault=dict(wall_s=float(w),sim_s=float(s),reason=lease.fault);break
 result.append(dict(case=str(case)if case else'ideal_realtime_fixture',post_startup_rtf=float(sim[-1]/wall[-1]),first_fault=fault,
   scope='recorded clock replay with fresh ideal inputs and constant proposal; no actor, ROS, mux process or actuator',
   inference_period_sim_s=.2,lease_timeout_wall_s=.25))
a.output.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
