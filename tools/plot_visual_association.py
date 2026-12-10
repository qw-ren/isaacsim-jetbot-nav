#!/usr/bin/env python3
"""Diagnostic plot of observations, not object position accuracy."""
import argparse,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);p.add_argument('--task',required=True);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
if a.output.exists():raise FileExistsError(a.output)
t=json.loads((a.case/'semantic_tasks'/(a.task+'.json')).read_text())['selected_object'];rows=[]
for line in (a.case/'visual_observations.jsonl').read_text().splitlines():
 b=json.loads(line)
 for o in b['packet']['objects']:
  if o['class_name']==t['class_name']:rows.append((b['packet']['stamp'],o['confidence'],math.dist(o['position_xy'],t['position_xy']),o['track_id']))
fig,ax=plt.subplots(2,1,figsize=(10,6),sharex=True)
ids=sorted({r[3]for r in rows})
for tid in ids:
 r=[x for x in rows if x[3]==tid]
 ax[0].scatter([x[0]for x in r],[x[1]for x in r],s=13,label=str(tid))
 ax[1].scatter([x[0]for x in r],[x[2]for x in r],s=13)
ax[0].axhline(.65,color='black',ls='--',lw=1);ax[0].set_ylabel('Class confidence');ax[0].legend(title='Image track ID',ncol=6,fontsize=8)
ax[1].axhline(.45,color='black',ls='--',lw=1);ax[1].set_ylabel('Distance to selected surface (m)');ax[1].set_xlabel('Acquisition simulation time (s)')
fig.suptitle('Cross-view integration evidence: surface distance is NOT physical object error')
for x in ax:x.grid(alpha=.2)
fig.tight_layout();fig.savefig(a.output,dpi=160);plt.close(fig)
