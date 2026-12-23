"""Descriptive native pilot figures; estimated pose only, no collision inference."""
import argparse,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

def rows(p):return [json.loads(s)for s in p.read_text().splitlines()if s.strip()]
def main():
 p=argparse.ArgumentParser();p.add_argument('artifacts',type=Path);p.add_argument('output',type=Path);p.add_argument('--variant',choices=['A','Aearly'],default='A');a=p.parse_args();a.output.mkdir(exist_ok=True,parents=True)
 fig,axes=plt.subplots(1,2,figsize=(11,4.5));summary=[]
 for controller,color in [('ppo','#e47715'),('dwb','#2373ad')]:
  case=a.artifacts/f'ppo_native_{a.variant}_{controller}_20261221_01';nav=json.loads((case/'NAVIGATION_RESULT.json').read_text());trace=rows(case/'navigation_feedback.jsonl');states=[r for r in rows(case/'gate_states.jsonl')if isinstance(r.get('sim'),(int,float))];xy=[r['xy']for r in trace]
  axes[0].plot([p[0]for p in xy],[p[1]for p in xy],color=color,label=controller.upper());axes[0].plot(*xy[-1],marker='x',color=color,markersize=9)
  t0=states[0]['sim'];axes[1].plot([r['sim']-t0 for r in states],[r['output'][0]for r in states],color=color,label=controller.upper())
  fault=next((r for r in states if r.get('fault')),None)
  length=sum(math.dist(x,y)for x,y in zip(xy,xy[1:]));summary.append(dict(controller=controller,native_status=nav['native_status'],success=nav['passed'],estimated_path_length_m=length,estimated_goal_error_m=nav['estimated_goal_error_m'],first_fault=fault,collision='not assessed; a prediction rejection is not a collision'))
 axes[0].add_patch(Rectangle((2.15,5.75),.7,.5,color='#ba3535',alpha=.6,label='inserted carton'));axes[0].plot(4.5,6,'r*',markersize=12,label='goal');axes[0].set(xlabel='Map x (m)',ylabel='Map y (m)',title='Estimated trajectories: '+a.variant+' carton');axes[0].set_aspect('equal',adjustable='datalim');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
 axes[1].set(xlabel='Simulation time from gate start (s)',ylabel='Gate output linear speed (m/s)',title='Native gate output speed');axes[1].legend();axes[1].grid(alpha=.2)
 fig.suptitle('Native paired pilot — one case each; no ranking or statistical claim',fontsize=11);fig.tight_layout();fig.savefig(a.output/(a.variant+'_PAIRED.png'),dpi=200);plt.close(fig)
 (a.output/'PILOT_SUMMARY.json').write_text(json.dumps(summary,indent=2)+'\n')
if __name__=='__main__':main()
