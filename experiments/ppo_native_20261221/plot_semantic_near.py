"""Plot conservative observer-retreat goal search and native estimated navigation."""
import argparse,json,math
from pathlib import Path
import numpy as np,yaml
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 p=argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('out',type=Path);a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 task=json.loads((a.case/'semantic_tasks/near_execute01.json').read_text());obj=task['selected_object'];audit=task['approach_audit'];meta=yaml.safe_load((a.case/'map/map.yaml').read_text());img=np.array(Image.open(a.case/'map'/Path(meta['image']).name));x,y,_=meta['origin'];res=meta['resolution'];h,w=img.shape
 fig,ax=plt.subplots(figsize=(10,6));ax.imshow(img,cmap='gray',origin='upper',vmin=0,vmax=255,extent=[x,x+w*res,y,y+h*res],alpha=.6)
 for stage,rejected,color,marker,label in [('ordinary',True,'#c53e36','x','Ordinary candidates rejected'),('observer_retreat',False,'#29a365','o','Fallback candidates accepted'),('observer_retreat',True,'#ab7545','x','Fallback candidate rejected')]:
  points=[r['goal'][:2]for r in audit if r['search_stage']==stage and bool(r.get('rejected'))==rejected]
  if points:
   xy=np.array(points);ax.scatter(xy[:,0],xy[:,1],c=color,marker=marker,s=42,label=label)
 ox,oy=obj['observed_from_xy'];tx,ty=obj['position_xy'];gx,gy=task['goal'][:2];ax.plot([tx,ox],[ty,oy],'--',color='darkorange',lw=1,label='Stored observation direction');ax.scatter(tx,ty,s=140,marker='*',color='darkorange',label='Queried box surface region');ax.scatter(ox,oy,s=70,marker='^',color='#555555',label='Previous observer pose');ax.scatter(gx,gy,s=140,marker='*',color='red',label='Selected safe view goal')
 points=[]
 for line in(a.case/'localization_probe.jsonl').open():
  r=json.loads(line);tr=r.get('transforms',{}).get('map->chassis')
  if tr:points.append(tr['xyz'][:2])
 if points:
  xy=np.array(points);ax.plot(xy[:,0],xy[:,1],color='#2075b0',lw=2,label='Estimated robot trajectory')
 distance=math.hypot(tx-gx,ty-gy);ax.text(-7.6,10.7,f'Status 4, no safety-gate fault\nSurface standoff: {distance:.2f} m\nGoal error (estimated): {task["final_estimated_goal_error_m"]:.3f} m',fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
 ax.set(xlim=(-8,1),ylim=(5,11.8),xlabel='Map x (m)',ylabel='Map y (m)',title='Nearest stored box: conservative observation-viewpoint fallback');ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(fontsize=8,loc='upper left',bbox_to_anchor=(1.02,1));fig.tight_layout();fig.savefig(a.out/'NEAREST_BOX_VIEWPOINT.png',dpi=220);fig.savefig(a.out/'NEAREST_BOX_VIEWPOINT.svg');plt.close(fig)
 (a.out/'NEAREST_BOX_VIEWPOINT.json').write_text(json.dumps(dict(native_status=task['native_status'],ordinary_rejected=sum(bool(r.get('rejected'))for r in audit if r['search_stage']=='ordinary'),fallback_accepted=sum(not r.get('rejected')for r in audit if r['search_stage']=='observer_retreat'),goal=task['goal'],surface_standoff_m=distance,estimated_goal_error_m=task['final_estimated_goal_error_m'],scope='Navigation to a safe observation viewpoint, not close-range object approach or box localization accuracy.'),indent=2))
if __name__=='__main__':main()
