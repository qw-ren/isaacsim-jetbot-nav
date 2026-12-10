#!/usr/bin/env python3
"""Read-only cross-view evidence audit. Spatial proximity is not object identity."""
import argparse, collections, json, math
from pathlib import Path

def audit(case, target_xy, class_name, radius=.45):
    groups=collections.defaultdict(list);near=[];events=collections.Counter();diagnostic_batches=0
    for line in (case/'visual_observations.jsonl').read_text().splitlines():
        batch=json.loads(line);p=batch['packet']
        diagnostic_batches+=int('diagnostics' in p)
        for event in batch.get('association_events',[]):events[event['decision']]+=1
        for o in p['objects']:
            if o['class_name']!=class_name:continue
            row=dict(stamp=p['stamp'],wall=batch['received_wall'],xy=o['position_xy'],confidence=o['confidence'])
            groups[o['track_id']].append(row)
            if math.dist(o['position_xy'],target_xy)<=radius:near.append(row)
    tracks=[]
    for key,rows in groups.items():
        tracks.append(dict(track_id=key,count=len(rows),confident_count=sum(r['confidence']>=.65 for r in rows),
            first=rows[0],last=rows[-1],minimum_distance_to_selected_surface_m=min(math.dist(r['xy'],target_xy) for r in rows),
            max_consecutive_point_jump_m=max((math.dist(a['xy'],b['xy']) for a,b in zip(rows,rows[1:])),default=0)))
    accepted=[r for r in near if r['confidence']>=.65]
    return dict(case=str(case),class_name=class_name,target_xy=target_xy,association_radius_m=radius,
        nearby_observations=len(near),nearby_confident_observations=len(accepted),
        last_nearby_observation=near[-1] if near else None,
        last_confident_nearby_observation=accepted[-1] if accepted else None,
        tracks=tracks,association_decisions=dict(events),diagnostic_batches=diagnostic_batches,
        physical_identity_qualified=False,
        limitation='Visible surface points and image track IDs do not establish permanent object identity; inspect synchronized RGB-D evidence.')

def main():
    p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);p.add_argument('--task',required=True);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    target=json.loads((a.case/'semantic_tasks'/(a.task+'.json')).read_text())['selected_object']
    out=audit(a.case,target['position_xy'],target['class_name'])
    with a.output.open('x') as f:json.dump(out,f,ensure_ascii=False,indent=2)
    print(json.dumps({k:out[k] for k in ('nearby_observations','nearby_confident_observations','diagnostic_batches','association_decisions')}))
if __name__=='__main__':main()
