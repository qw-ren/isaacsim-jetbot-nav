"""Check navigation, capture completion, coverage and model provenance together."""
import argparse
import json
import math
from pathlib import Path


def audit(case, expected_sha):
    read = lambda p: json.loads(p.read_text())
    evidence = case/'route_evidence'
    nav = read(case/'VISIBLE_DEMO_RESULT.json')
    trial = read(case/'TRIAL_RESULT.json')
    summary = read(evidence/'SUMMARY.json')
    requested = read(case/'REQUESTED_ROUTE.json')
    frames = [json.loads(s) for s in (evidence/'frames.jsonl').read_text().splitlines() if s]
    trajectory = [json.loads(s) for s in (evidence/'trajectory.jsonl').read_text().splitlines() if s]
    missions = nav.get('missions', [])
    checks = dict(navigation=bool(nav.get('passed')) and len(missions)==len(requested['waypoints'])
                  and all(m.get('passed') and m.get('native_status')==4
                          and m.get('goal')==goal for m,goal in zip(missions,requested['waypoints'])),
                  capture=trial.get('capture_exit')==0 and bool(summary.get('passed')),
                  frame_count=bool(frames) and len(frames)==summary['images'],
                  model=bool(frames) and all(f['planar']['model']['weights_sha256']==expected_sha for f in frames),
                  timestamp_order=all(a['stamp']<b['stamp'] for a,b in zip(frames,frames[1:])),
                  synchronized=all(abs(f['stamp']-f['detections']['stamp'])<1e-5
                                   and abs(f['stamp']-f['planar']['stamp'])<1e-5 for f in frames))
    checks['files'] = all(Path(name).name==name and (evidence/name).is_file()
                          for f in frames for name in (f['file'], f['raw']['rgb'], f['raw']['depth']))
    distances = [min((math.dist(g[:2],p['xy']) for p in trajectory),default=math.inf)
                 for g in requested['waypoints']]
    checks['waypoint_coverage'] = all(d<1.0 for d in distances)
    # The last captured image must cover arrival, not just early aisle travel.
    checks['final_image_coverage'] = bool(frames and trajectory) and abs(frames[-1]['stamp']-trajectory[-1]['stamp'])<5
    checks['final_position'] = bool(trajectory) and math.dist(trajectory[-1]['xy'],requested['waypoints'][-1][:2])<.5
    return dict(passed=all(checks.values()), checks=checks, images=len(frames), missions=len(missions),
                estimated_path_length_m=summary['estimated_path_length_m'],
                waypoint_min_distance_m=[d if math.isfinite(d) else None for d in distances],
                model_sha256=expected_sha,
                scope='Navigation and evidence completeness only; no detector accuracy or permanent object identity claim')


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--case',type=Path,required=True)
    ap.add_argument('--model-sha',required=True)
    args=ap.parse_args()
    result=audit(args.case,args.model_sha)
    (args.case/'ACCEPTANCE.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['passed'] else 1)
