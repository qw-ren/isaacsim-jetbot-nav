"""One native A pilot per variant; estimated path, actual gate command, descriptive only."""
from pathlib import Path
import json,math,argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

def read(p):return [json.loads(x)for x in p.read_text().splitlines()if x.strip()]
def main():
 a=argparse.ArgumentParser();a.add_argument('data',type=Path);a.add_argument('output',type=Path);args=a.parse_args();args.output.mkdir(exist_ok=True,parents=True)
 specs=[('Raw PPO','completed_02','ppo_native_Aearly_ppo_20261221_01','#888888','--'),('DWB','completed_02','ppo_native_Aearly_dwb_20261221_01','#2676ac','-'),('PPO + speed preview','preview_01','ppo_native_Apreview_20261221_02','#e77915','-')]
 fig,ax=plt.subplots(1,2,figsize=(12,4.6));summary=[]
 for label,root,name,color,style in specs:
  case=args.data/root/'artifacts'/name;trace=read(case/'navigation_feedback.jsonl');g=[r for r in read(case/'gate_states.jsonl')if r.get('sim')is not None];t0=next(r['sim']for r in g if r['armed']);g=[r for r in g if r['sim']>=t0];nav=json.loads((case/'NAVIGATION_RESULT.json').read_text());xy=[r['xy']for r in trace];success=nav['navigation_succeeded']
  ax[0].plot([p[0]for p in xy],[p[1]for p in xy],style,color=color,label=label,lw=2);ax[0].plot(*xy[-1],marker='o'if success else'x',color=color,ms=8)
  ax[1].plot([r['sim']-t0 for r in g],[r['output'][0]for r in g],style,color=color,label=label,lw=1.5)
  summary.append(dict(variant=label,case=name,success=success,native_status=nav['native_status'],estimated_goal_error_m=nav['estimated_goal_error_m'],estimated_trace_length_m=sum(math.dist(p,q)for p,q in zip(xy,xy[1:])),gate_recorded_active_interval_sim_s=g[-1]['sim']-t0,max_gate_linear_m_s=max(r['output'][0]for r in g),gate_fault=nav['gate']['fault'],collision='not inferred from prediction gate'))
 ax[0].add_patch(Rectangle((2.15,5.75),.7,.5,color='#ba3535',alpha=.6,label='carton'));ax[0].plot(4.5,6,'r*',ms=13,label='goal');ax[0].set(xlabel='Map x (m)',ylabel='Map y (m)',title='Estimated trajectories');ax[0].axis('equal');ax[0].grid(alpha=.2);ax[0].legend(fontsize=8)
 ax[1].set(xlabel='Simulation seconds after enable',ylabel='Gate output linear speed (m/s)',title='Actual commands after safety gate');ax[1].grid(alpha=.2);ax[1].legend(fontsize=8)
 fig.suptitle('Native moving-carton pilot: same scene and retained safety gate; one run per variant',fontsize=11);fig.tight_layout();fig.savefig(args.output/'A_THREE_VARIANTS.png',dpi=220);fig.savefig(args.output/'A_THREE_VARIANTS.svg');plt.close(fig)
 (args.output/'A_THREE_VARIANTS.json').write_text(json.dumps(dict(trials=summary,scope='Descriptive pilot, not a statistical ranking. Preview variant also waits for PPO readiness before enabling.'),indent=2)+'\n')
if __name__=='__main__':main()
