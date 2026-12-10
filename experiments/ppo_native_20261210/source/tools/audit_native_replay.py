"""Compare frozen and V2 observations with actual captured estimated context.

No ROS, no publishers, no offline reward fabrication. The old actor is never
run on the new contract. Candidate actions require a separately pinned V2 model.
"""
import argparse
import collections
import gzip
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rl/deployment'))
from ppo_policy_core import (load_policy, observation, normalized_action, physical_action,
                             goal_approach_action, file_sha256)
from native_scan_contract import (encode, sector_statistics, scan_fault, load_candidate, CONTRACT_ID)
from prepare_native_data import restore_scan
from replay_ppo_recording import replay_row


def audit(data, output, candidate=None, sha256=None):
    output.mkdir(parents=True,exist_ok=False)
    frozen, payload=load_policy(ROOT/'rl/checkpoints/jetbot_ppo_best_policy.pt')
    model = candidate_payload = None
    if candidate is not None:
        model,candidate_payload=load_candidate(candidate,sha256 or '')
    summary=dict(contract_id=CONTRACT_ID,candidate_sha256=file_sha256(candidate) if candidate else None,
                 old_actor_run_on_v2=False,published_topics=[],ros_imported=False,runs=[])
    for split in ('train_candidate','holdout'):
        faults=collections.Counter(); candidate_faults=collections.Counter()
        total=matched=preserved=nonzero=0
        with gzip.open(data/(split+'_aligned.jsonl.gz'),'rt',encoding='utf-8') as source, gzip.open(output/(split+'_frames.jsonl.gz'),'wt',encoding='utf-8') as target:
            for line in source:
                row=json.loads(line)
                old=replay_row(row,frozen,payload)
                scan,ranges,valid=restore_scan(row['inputs']['scan'])
                geometry={k:scan[k] for k in ('angle_min','angle_increment','range_min','range_max')}
                distances,coverage,counts,totals,_=sector_statistics(ranges,**geometry)
                # State channels are the captured path/odom/exact estimated TF,
                # identical to the original tool. Only scan channels change.
                obs=np.asarray(old['observation_148'],np.float32)
                obs[:72],obs[72:144]=distances,coverage
                from native_scan_contract import validate_observation
                validate_observation(obs)
                fault=scan_fault(ranges,**geometry)
                # Keep recorded input-freshness and context errors before actor.
                for name,wall_limit,sim_limit in [('clock',.5,.5),('scan',.8,.3),('odom',.5,.3),('path',None,2.)]:
                    wall_age=row['wall_ages'][name]; sim_age=row['sim_ages'][name]
                    if not np.isfinite([wall_age,sim_age]).all() or wall_age<0 or (wall_limit is not None and wall_age>wall_limit) or not -.025<=sim_age<=sim_limit:
                        fault=name+' stale/invalid at captured snapshot';break
                if old['observation_context_error']:fault=old['observation_context_error']
                proposal=None; action_source='not_evaluated_no_v2_checkpoint'
                if model is not None:
                    proposal=[0.,0.];action_source='safe_zero'
                    if fault is None:
                        # Use exactly the same candidate decision as ROS below.
                        from native_policy import candidate_action
                        proposal,action_source=candidate_action(model,candidate_payload,row,obs)
                        nonzero+=int(any(abs(x)>1e-8 for x in proposal))
                current=dict(scan_event_id=old['scan_event_id'],stamp=old['scan_stamp'],
                    event_ids=row['event_ids'],frozen_fault=old['fault'],frozen_proposal=old['offline_candidate_proposal'],
                    observation_148_v2=obs.tolist(),sector_valid_beams=counts.tolist(),sector_total_beams=totals.tolist(),
                    observed_sector_count=int(np.count_nonzero(coverage)),candidate_input_fault=fault,
                    candidate_proposal=proposal,action_source=action_source,published_topics=[],
                    scope='captured estimated context; per-scan diagnostic; not timer/mux/gate replay')
                target.write(json.dumps(current,allow_nan=False)+'\n')
                faults[old['fault'] or 'admitted']+=1
                candidate_faults[fault or 'encodable_no_radial_fault']+=1
                matched+=int(old['offline_candidate_proposal']==[0.,0.])
                # Independent scalar minima check on every observed sector.
                nearest=float(np.min(ranges[valid]))
                preserved+=int(np.isclose(np.min(distances[coverage>0])*5,min(nearest,5.)))
                total+=1
        summary['runs'].append(dict(split=split,frames=total,frozen_zero_frames=matched,
            frozen_faults=dict(faults),v2_input_status=dict(candidate_faults),
            nearest_return_preserved_frames=preserved,candidate_nonzero_frames=nonzero))
    summary['scope']='Encoding/replay validation only; nonzero candidate proposals would not prove navigation or safe traversal of unknown space.'
    (output/'RESULT.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--data',type=Path,default=ROOT/'data/native');p.add_argument('--output',required=True,type=Path)
    p.add_argument('--candidate',type=Path);p.add_argument('--sha256');a=p.parse_args()
    if (a.candidate is None)!=(a.sha256 is None):p.error('--candidate and --sha256 must be supplied together')
    audit(a.data,a.output,a.candidate,a.sha256)
