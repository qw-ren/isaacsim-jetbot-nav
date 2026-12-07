#!/usr/bin/env python3
"""Plot measured visual detections and same-map goal screening evidence."""
import argparse,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
p=argparse.ArgumentParser();p.add_argument('--snapshot',type=Path,required=True);a=p.parse_args();r=a.snapshot
replay=json.loads((r/'GOAL_SCREEN_REPLAY.json').read_text());g=json.loads(next(r.glob('query_costmap_*.json')).read_text());q=g['origin']['orientation_xyzw'];assert abs(q[2])<1e-8,'Plot requires unrotated recorded costmap'
fig,axes=plt.subplots(1,2,figsize=(12,5));ax=axes[0];ax.imshow(plt.imread(r/'camera_raw.png'));d=json.loads((r/'camera_detection.json').read_text())
for det in d['detections']:
 x0,y0,x1,y1=det['bbox'];col='orange'if det['class_name']=='pallet'else'cyan';ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,color=col,lw=2));ax.text(x1+3,(y0+y1)/2,det['class_name']+' %.2f'%det['confidence'],color=col,fontsize=9,bbox=dict(facecolor='black',alpha=.65,pad=2))
ax.set_title('Same-frame detections (labels are not ground truth)');ax.axis('off')
ax=axes[1];grid=np.array(g['data'],dtype=np.uint8).reshape(g['size_y'],g['size_x']);x0,y0=g['origin']['position'][:2];res=g['resolution'];ax.imshow(grid,origin='lower',extent=[x0,x0+grid.shape[1]*res,y0,y0+grid.shape[0]*res],cmap='gray_r',vmin=0,vmax=255)
rows=replay['variants']['retreat_search']['candidates']
for i,row in enumerate(rows):
 x,y=row['goal'][:2];ax.scatter(x,y,c='limegreen'if row['goal_screen_passed']else'crimson',marker='o'if i<3 else'^',s=55,edgecolors='black');ax.annotate(str(i+1),(x,y),xytext=(4,4),textcoords='offset points',fontsize=8)
status=json.loads((r/'SEMANTIC_STATUS.json').read_text())['result']
for obj in status['obstacle_objects']:
 x,y=obj['position_xy'];ax.scatter(x,y,marker='s',s=50,color='orange'if obj['class_name']=='pallet'else'dodgerblue');ax.text(x+.07,y+.05,obj['class_name'],fontsize=9)
ox,oy=replay['selected_object']['observed_from_xy'];ax.scatter(ox,oy,c='royalblue',marker='*',s=110);ax.set_xlim(-.5,5.);ax.set_ylim(5.5,11.5);ax.set_aspect('equal');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)');ax.set_title('Goal screening: original 0/3; retreat 2/8\nSame threshold and clearances; not path acceptance')
fig.tight_layout()
for ext in ('png','pdf'):fig.savefig(r/('VISUAL_NAV_DIAGNOSIS.'+ext),dpi=180)
