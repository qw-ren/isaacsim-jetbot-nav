#!/usr/bin/env python3
"""Plot estimated survey coverage and stored semantic regions, without USD labels."""
import argparse
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/region-map-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from surface_object_map import SurfaceMap

p=argparse.ArgumentParser();p.add_argument('--map',required=True,type=Path);p.add_argument('--case',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--task');a=p.parse_args()
a.output.mkdir(exist_ok=False)
store=SurfaceMap.load(a.map)
rows=store.navigation_rows(store.last_stamp or 0.,persistent=True)
feedback=a.case/'navigation_feedback.jsonl'
trace=[json.loads(l)for l in feedback.read_text().splitlines()]if feedback.exists()else []
trace_source='native action feedback'
if not trace and (a.case/'localization_probe.jsonl').exists():
    trace_source='estimated map->chassis TF probe'
    for line in (a.case/'localization_probe.jsonl').read_text().splitlines():
        row=json.loads(line);pose=row.get('transforms',{}).get('map->chassis')
        if pose:trace.append(dict(stamp=pose['stamp'],xy=pose['xyz'][:2]))
fig,ax=plt.subplots(figsize=(10,10));image=np.array(Image.open(a.case/'map/map.pgm'))
# Existing prior has a declared fixed raster origin; read YAML without ROS.
import yaml
meta=yaml.safe_load((a.case/'map/map.yaml').read_text());x,y,_=meta['origin'];res=meta['resolution']
ax.imshow(image,cmap='gray',extent=[x,x+image.shape[1]*res,y,y+image.shape[0]*res],origin='upper')
if trace:
 xy=np.array([r['xy']for r in trace]);ax.plot(xy[:,0],xy[:,1],color='royalblue',label='Estimated robot route');ax.scatter(*xy[0],marker='*',s=120,color='green',label='Start')
colors={'box':'darkorange','pallet':'purple','barrier':'red','sign':'teal'}
for category,color in colors.items():
 selected=[r for r in rows if r['class_name']==category]
 if selected:
  points=np.array([r['position_xy']for r in selected]);ax.scatter(points[:,0],points[:,1],s=35,c=color,label=category+' regions')
if a.task:
    task=json.loads((a.case/'semantic_tasks'/(a.task+'.json')).read_text())
    planned=np.array(task.get('planned_path',[]))
    if len(planned):ax.plot(planned[:,0],planned[:,1],'--',color='cyan',label='Semantic planned path')
    goal=task.get('goal')
    if goal:ax.scatter(goal[0],goal[1],marker='x',s=120,c='red',label='Safe approach goal')
    target=task.get('selected_object',{}).get('position_xy')
    if target:ax.scatter(*target,s=160,facecolors='none',edgecolors='red',label='Queried box region')
ax.set_aspect('equal');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)');ax.legend();ax.set_title('Stored semantic regions and estimated navigation route'if a.task else'Estimated route and visual semantic region hypotheses')
fig.savefig(a.output/'SURVEY_MAP.png',dpi=150)
observed=[v['position_xy']for v in rows]+[v['xy']for v in trace]
if observed:
    bounds=np.array(observed);low=bounds.min(axis=0)-2.;high=bounds.max(axis=0)+2.
    ax.set_xlim(low[0],high[0]);ax.set_ylim(low[1],high[1])
    fig.savefig(a.output/'SURVEY_DETAIL.png',dpi=150)
plt.close(fig)
result=dict(region_count=len(rows),tentative_count=len(store.objects)-len(rows),
    by_class={k:sum(r['class_name']==k for r in rows)for k in colors},
    estimated_path_m=sum(float(np.linalg.norm(np.subtract(b['xy'],c['xy'])))for b,c in zip(trace,trace[1:])),
    estimated_start=trace[0]['xy']if trace else None,estimated_end=trace[-1]['xy']if trace else None,
    physical_object_count=False,uses_truth=False,estimated_trace_source=trace_source,task_id=a.task)
(a.output/'SUMMARY.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
