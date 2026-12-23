#!/usr/bin/env python3
"""CPU-only scan/actor diagnostic with explicit synthetic context. Never imports ROS.
The original 20 samples contain no path/odom/TF; this is not a full-run replay.
"""
import argparse,json,math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rl/deployment'))
from ppo_policy_core import (load_policy,scan_to_sectors,observation,path_target_in_chassis,
                             normalized_action,physical_action,EXPECTED_CHECKPOINT_SHA256)


def inspect(row,model):
    original=row['ranges']
    ranges=np.asarray([float('nan')if x is None else x for x in original],np.float64)
    norm,coverage=scan_to_sectors(ranges,row['angle_min'],row['angle_increment'],row['range_min'],row['range_max'])
    valid=np.isfinite(ranges)&(ranges>=row['range_min'])&(ranges<=row['range_max'])
    finite=np.isfinite(ranges)
    for key,value in [('finite_mask',finite),('valid_mask',valid)]:
        if key in row and not np.array_equal(value,np.asarray(row[key],bool)):
            raise ValueError('Recorded '+key+' differs from metadata/ranges')
    angles=row['angle_min']+np.arange(len(ranges))*row['angle_increment']
    bins_float=((angles+math.pi)%(2*math.pi))*(72/(2*math.pi));rounded=np.rint(bins_float)
    bins=np.where(np.abs(bins_float-rounded)<2e-5,rounded,bins_float).astype(np.int64)%72
    total=np.bincount(bins,minlength=72);counts=np.bincount(bins[valid],minlength=72)
    minimum=np.full(72,np.inf);np.minimum.at(minimum,bins[valid],ranges[valid])
    # Explicitly synthetic fresh map/path/odom/clock, matching the previous control fixture.
    target,remaining=path_target_in_chassis([(0.,0.),(4.,0.)],(0.,0.,0.,0.,0.,1.))
    obs=observation(norm,coverage,target,(0.,0.))
    accepted=bool(np.all(coverage==1))
    proposal=physical_action(normalized_action(model,obs))if accepted else (0.,0.)
    kind=[]
    for x in original:
        if x is None:kind.append('original_nonfinite_kind_unknown')
        elif math.isnan(x):kind.append('nan')
        elif math.isinf(x):kind.append('positive_inf'if x>0 else'negative_inf')
        elif x==0:kind.append('zero')
        elif x<row['range_min']:kind.append('below_range_min')
        elif x>row['range_max']:kind.append('above_range_max')
        else:kind.append('valid')
    raw=dict(row,ranges=[float(x)if np.isfinite(x)else None for x in ranges])
    return dict(raw_scan=raw,finite_mask=finite.tolist(),valid_mask=valid.tolist(),invalid_kind=kind,
        sector_total_beams=total.tolist(),sector_valid_beams=counts.tolist(),coverage=coverage.tolist(),
        sector_min_valid_m=[float(x)if np.isfinite(x)else None for x in minimum],
        sector_distance_normalized=norm.tolist(),observation_148=obs.tolist(),
        input_admitted=accepted,offline_candidate_proposal=list(proposal),
        fault=None if accepted else'scan has unknown sectors; checkpoint was trained on complete scans',
        synthetic_context=dict(path_map=[[0.,0.],[4.,0.]],T_chassis_map=[0.,0.,0.,0.,0.,1.],
            chassis_velocity=[0.,0.],assumed_fresh_time=row['stamp']),
        context_scope='synthetic context, not recorded path/odom/TF/clock; gate/mux/watchdogs not exercised',
        remaining_path_m=remaining)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scan-examples',required=True,type=Path)
    p.add_argument('--fixture-context',required=True,choices=['fresh_identity_path4m_zero_odom'])
    p.add_argument('--checkpoint',type=Path,default=Path(__file__).resolve().parents[1]/'rl/checkpoints/jetbot_ppo_best_policy.pt')
    p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    model,_=load_policy(a.checkpoint);rows=[json.loads(x)for x in a.scan_examples.read_text().splitlines()if x.strip()]
    results=[inspect(r,model)for r in rows]
    ideal=dict(rows[0],ranges=[5.]*1440);ideal.pop('finite_mask',None);ideal.pop('valid_mask',None)
    ideal['invalid_encoding']='separate synthetic complete scan fixture, NOT repaired recorded data'
    control=inspect(ideal,model)
    a.output.mkdir();(a.output/'frames.jsonl').write_text(''.join(json.dumps(x,allow_nan=False)+'\n'for x in results))
    (a.output/'ideal_control.json').write_text(json.dumps(control,indent=2,allow_nan=False))
    summary=dict(frames=len(results),zero_unknown_frames=sum(not r['input_admitted']and r['offline_candidate_proposal']==[0.,0.]for r in results),
        ideal_fixture_admitted=control['input_admitted'],ideal_fixture_proposal=control['offline_candidate_proposal'],
        checkpoint_sha256=EXPECTED_CHECKPOINT_SHA256,ros_imported=False,published_topics=[],
        scope='frozen encoder/actor scan check with explicitly synthetic context; NOT recorded full-run replay')
    (a.output/'RESULT.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
if __name__=='__main__':main()
