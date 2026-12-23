"""Plot native B blockage and alternate-route evidence; no robot truth inputs."""
import argparse,json,math
from pathlib import Path
import numpy as np,yaml
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

def read(p):return [json.loads(x)for x in p.read_text().splitlines()if x.strip()]
def main():
 p=argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('out',type=Path);a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 paths=[r for r in read(a.case/'navigation_paths.jsonl')if r['topic']=='/plan'];event=read(a.case/'obstacle_events.jsonl')[0];before=next(r for r in paths if r['stamp']<event['sim']);after=next(r for r in paths if r['stamp']>event['sim'] and min(x[0]for x in r['xy'])<-11)
 trace=read(a.case/'navigation_feedback.jsonl');xy=np.array([r['xy']for r in trace]);nav=json.loads((a.case/'NAVIGATION_RESULT.json').read_text());m=yaml.safe_load((a.case/'map/map.yaml').read_text());img=np.array(Image.open(a.case/'map'/Path(m['image']).name));ox,oy,_=m['origin'];res=m['resolution'];h,w=img.shape
 fig,ax=plt.subplots(figsize=(6,7));ax.imshow(np.flipud(img),cmap='gray',vmin=0,vmax=255,origin='lower',extent=[ox,ox+w*res,oy,oy+h*res],alpha=.65)
 for r,color,style,label in [(before,'#888888','--','Initial global plan'),(after,'#9c5db0','--','Global replan after B')]:
  points=np.array(r['xy']);ax.plot(points[:,0],points[:,1],style,color=color,lw=1.5,label=label)
 ax.plot(xy[:,0],xy[:,1],color='#1875ad',lw=2,label='Estimated robot trajectory')
 for i,part in enumerate(event['actual_parts']):
  lo,hi=part['min'],part['max'];ax.add_patch(Rectangle(lo[:2],hi[0]-lo[0],hi[1]-lo[1],color='#c63d32',alpha=.8,label='Inserted B asset'if i==0 else None))
 gx,gy=nav['goal'][:2];ax.plot(gx,gy,'r*',ms=12,label='Goal');ax.plot(*xy[0],'go',ms=6,label='Start');ax.set(xlim=(-15,1.5),ylim=(4,29),xlabel='Map x (m)',ylabel='Map y (m)',title='B: native DWB alternate-aisle replanning\nStatus 4; retained safety gate, no fault');ax.set_aspect('equal');ax.legend(fontsize=8,loc='upper right');ax.grid(alpha=.15);fig.tight_layout();fig.savefig(a.out/'DWB_B_REPLAN.png',dpi=220);fig.savefig(a.out/'DWB_B_REPLAN.svg');plt.close(fig)
 summary=dict(case=a.case.name,native_status=nav['native_status'],estimated_goal_error_m=nav['estimated_goal_error_m'],obstacle_trigger_sim_s=event['sim'],trigger_estimated_pose=event['trigger_estimated_pose'],initial_plan_min_x_m=min(p[0]for p in before['xy']),replanned_min_x_m=min(p[0]for p in after['xy']),replanned_stamp=after['stamp'],estimated_trace_length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),asset_parts=event['actual_parts'],scope='Native estimated feedback, actual asset event and global plans. PPO did not reach the B trigger; this is not evidence that PPO handled the same active closure.')
 (a.out/'DWB_B_REPLAN.json').write_text(json.dumps(summary,indent=2))
if __name__=='__main__':main()
