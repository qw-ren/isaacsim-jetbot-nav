#!/usr/bin/env python3
"""Analyze paired PPO/DWB trials from CSV using only Python's standard library.

Required columns:
scenario_id,seed,controller,success,terminal_status,collision,
min_clearance_m,path_length_m,duration_s,interventions
Controller values must be PPO and DWB. A pair is scenario_id + seed.
"""
import argparse, csv, json, math, random, statistics
from collections import Counter, defaultdict
from pathlib import Path

REQUIRED = {'scenario_id','seed','controller','success','terminal_status','collision',
            'min_clearance_m','path_length_m','duration_s','interventions'}
TRUE={'1','true','yes','y'}; FALSE={'0','false','no','n'}
def boolean(x):
    v=x.strip().lower()
    if v in TRUE:return True
    if v in FALSE:return False
    raise ValueError(f'Invalid boolean {x!r}')
def number(x):
    if x.strip()=='': return None
    v=float(x)
    if not math.isfinite(v): raise ValueError(f'Nonfinite number {x!r}')
    return v
def load(path):
    with open(path,newline='',encoding='utf-8-sig') as f:
        r=csv.DictReader(f)
        missing=REQUIRED-set(r.fieldnames or [])
        if missing: raise ValueError('Missing columns '+', '.join(sorted(missing)))
        rows=[]; seen=set()
        for x in r:
            key=(x['scenario_id'].strip(),x['seed'].strip(),x['controller'].strip().upper())
            if key[2] not in {'PPO','DWB'}: raise ValueError(f'Unknown controller {key[2]}')
            if key in seen: raise ValueError(f'Duplicate trial {key}')
            seen.add(key)
            rows.append(dict(scenario_id=key[0],seed=key[1],controller=key[2],
                success=boolean(x['success']),terminal_status=x['terminal_status'].strip(),
                collision=boolean(x['collision']),min_clearance_m=number(x['min_clearance_m']),
                path_length_m=number(x['path_length_m']),duration_s=number(x['duration_s']),
                interventions=int(x['interventions'])))
    return rows
def boot_ci(values,seed=81,n=10000):
    if not values:return None
    rng=random.Random(seed); means=[]; k=len(values)
    for _ in range(n): means.append(sum(values[rng.randrange(k)] for _ in range(k))/k)
    means.sort(); return [means[int(.025*(n-1))],means[int(.975*(n-1))]]
def main():
    ap=argparse.ArgumentParser(); ap.add_argument('csv',type=Path); ap.add_argument('--out',type=Path,default=Path('paired_comparison'))
    a=ap.parse_args(); rows=load(a.csv); pairs=defaultdict(dict)
    for r in rows:pairs[(r['scenario_id'],r['seed'])][r['controller']]=r
    incomplete=[k for k,v in pairs.items() if set(v)!={'PPO','DWB'}]
    if incomplete: raise SystemExit(f'{len(incomplete)} incomplete pairs. Add both controller rows per scenario/seed.')
    groups=defaultdict(list)
    for (scenario,seed),v in pairs.items(): groups[scenario].append((seed,v['PPO'],v['DWB']))
    summary={}; paired=[]
    for scenario,items in sorted(groups.items()):
        pp=sum(p['success'] for _,p,d in items); dd=sum(d['success'] for _,p,d in items)
        win=sum(p['success'] and not d['success'] for _,p,d in items)
        loss=sum(d['success'] and not p['success'] for _,p,d in items)
        dif=[int(p['success'])-int(d['success']) for _,p,d in items]
        outcome={c:dict(success=sum(r['success'] for _,p,d in items for r in [p if c=='PPO' else d]),
                        trials=len(items),collisions=sum(r['collision'] for _,p,d in items for r in [p if c=='PPO' else d]),
                        statuses=dict(Counter(r['terminal_status'] for _,p,d in items for r in [p if c=='PPO' else d]))) for c in ('PPO','DWB')}
        def paired_metric(key):
            vals=[p[key]-d[key] for _,p,d in items if p[key] is not None and d[key] is not None]
            return dict(n=len(vals),mean_ppo_minus_dwb=(statistics.mean(vals) if vals else None),
                        bootstrap_95_ci=boot_ci(vals) if vals else None)
        summary[scenario]=dict(paired_trials=len(items),controllers=outcome,
            success_difference_pp=(pp-dd)/len(items),discordant_pairs=dict(ppo_only_success=win,dwb_only_success=loss),
            paired_differences=dict(path_length_m=paired_metric('path_length_m'),duration_s=paired_metric('duration_s'),
                                    min_clearance_m=paired_metric('min_clearance_m'),interventions=paired_metric('interventions')))
        for seed,p,d in items: paired.append(dict(scenario_id=scenario,seed=seed,
            ppo_success=p['success'],dwb_success=d['success'],ppo_status=p['terminal_status'],dwb_status=d['terminal_status'],
            ppo_collision=p['collision'],dwb_collision=d['collision'],
            path_diff_m=(p['path_length_m']-d['path_length_m']) if p['path_length_m'] is not None and d['path_length_m'] is not None else '',
            duration_diff_s=(p['duration_s']-d['duration_s']) if p['duration_s'] is not None and d['duration_s'] is not None else '',
            clearance_diff_m=(p['min_clearance_m']-d['min_clearance_m']) if p['min_clearance_m'] is not None and d['min_clearance_m'] is not None else ''))
    a.out.mkdir(parents=True,exist_ok=True)
    (a.out/'summary.json').write_text(json.dumps(dict(total_pairs=len(pairs),scenarios=summary,
       interpretation='Paired descriptive analysis. Success denominators remain scenario-specific. C is system-level and must not be attributed to local controller without matched planner evidence.'),indent=2)+'\n',encoding='utf-8')
    if paired:
        with (a.out/'paired_rows.csv').open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=paired[0].keys()); w.writeheader(); w.writerows(paired)
    print(json.dumps(dict(total_pairs=len(pairs),scenarios={k:{'pairs':v['paired_trials'],'ppo_success':v['controllers']['PPO']['success'],'dwb_success':v['controllers']['DWB']['success'],'success_difference_pp':round(100*v['success_difference_pp'],1)} for k,v in summary.items()}),indent=2))
if __name__=='__main__':main()
