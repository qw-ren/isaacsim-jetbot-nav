"""Report the exact original, unchanged native recording pair, including failure."""
from pathlib import Path
import argparse,json,hashlib,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
p=argparse.ArgumentParser();p.add_argument('--artifacts',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(exist_ok=False,parents=True)
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc');plt.rcParams['axes.unicode_minus']=False
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
load=lambda p:[json.loads(s)for s in p.read_text().splitlines()if s.strip()]
rows=[];sources=[]
for n,label,color in [('VideoRaw','原始 V67 PPO','#df8b22'),('VideoDWB','原生 DWB','#109f9c')]:
 c=a.artifacts/f'ppo_native_{n}_20261223_01';nav=json.loads((c/'NAVIGATION_RESULT.json').read_text());gate=json.loads((c/'GATE_RESULT.json').read_text());cfg=json.loads((c/'CASE.json').read_text());g=[r for r in load(c/'gate_states.jsonl')if r.get('sim')is not None];t0=next(r['sim']for r in g if r['armed']);g=[r for r in g if r['sim']>=t0];trace=load(c/'navigation_feedback.jsonl');trace=[r for r in trace if r['stamp']>=t0];trace=list({r['stamp']:r for r in trace}.values());trace.sort(key=lambda r:r['stamp']);event=load(c/'obstacle_events.jsonl')[0]
 assert gate['fault']is None and gate['shutdown_zero_published'] and event['present_at_start']
 end=nav['gate']['sim'];recorded_time=end-t0;length=sum(math.dist(p['xy'],q['xy'])for p,q in zip(trace,trace[1:]));row=dict(case=c.name,label=label,color=color,nav=nav,gate=gate,config=cfg,event=event,trace=trace,gates=g,start=t0,recorded_until_result_sim_s=recorded_time,estimated_path_m=length,completion_time_sim_s=recorded_time if nav['passed']else None);rows.append(row)
 for name in ['CASE.json','NAVIGATION_RESULT.json','GATE_RESULT.json','gate_states.jsonl','navigation_feedback.jsonl','obstacle_events.jsonl','controller_server.log','map/map.pgm','localization_map/map.pgm']:
  f=c/name
  if f.exists():sources.append(dict(case=c.name,path=name,bytes=f.stat().st_size,sha256=sha(f)))
x,y=rows
checks=dict(actual_obstacle_parts=x['event']['actual_parts']==y['event']['actual_parts'],planning_map=sha(a.artifacts/x['case']/'map/map.pgm')==sha(a.artifacts/y['case']/'map/map.pgm'),localization_map=sha(a.artifacts/x['case']/'localization_map/map.pgm')==sha(a.artifacts/y['case']/'localization_map/map.pgm'),goals=x['nav']['goals']==y['nav']['goals'],motion_limits=x['config']['motion_limits']==y['config']['motion_limits'],nav_parameter_overrides=x['config']['navigation']['parameter_overrides']==y['config']['navigation']['parameter_overrides'])
assert all(checks.values()),checks
fig,axes=plt.subplots(1,2,figsize=(16,8),gridspec_kw={'width_ratios':[1.12,1]});fig.patch.set_facecolor('#f4f7fb')
ax=axes[0]
for r in rows:
 ax.plot([p['xy'][0]for p in r['trace']],[p['xy'][1]for p in r['trace']],lw=2.7,color=r['color'],label=r['label']);last=r['trace'][-1]['xy'];ax.scatter(*last,color=r['color'],s=65,zorder=5)
ax.add_patch(plt.Rectangle((2.15,5.75),.7,.5,fc='#dba2a8',ec='#aa4b60'));ax.scatter(4.5,6,c='#cc3e61',marker='*',s=160);ax.set(xlabel='map X (m)',ylabel='map Y (m)',xlim=(-.3,5),ylim=(5.3,8.2));ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(prop=font,loc='upper left');ax.set_title('同一纸箱 / 地图 / 路线 / 限速 / 原安全门',fontproperties=font,fontsize=13)
ax=axes[1]
for r in rows:ax.plot([g['sim']-r['start']for g in r['gates']],[g['output'][0]for g in r['gates']],color=r['color'],lw=1.2,label=r['label'])
ax.set(xlabel='sim seconds since arming',ylabel='gate linear output (m/s)');ax.grid(alpha=.2);ax.set_title('实际门后速度；失败停止时间不作到达耗时',fontproperties=font,fontsize=13)
fig.suptitle('静态障碍原生录像复验：同时保留成功与未到达',fontproperties=font,fontsize=22,y=.96)
for i,r in enumerate(rows):
 good=r['nav']['passed'];status='到达 status 4'if good else'未到达 status 6';err=r['nav']['estimated_goal_error_m']*100
 fig.text(.07,.18-i*.055,f"{r['label']}：{status}，估计误差 {err:.2f} cm；累计估计路程 {r['estimated_path_m']:.2f} m",fontproperties=font,fontsize=13,color=r['color'])
fig.text(.07,.055,'DWB 日志：Failed to make progress；末段小角速度未持续收敛。单次复验，不代表控制器总体排名。',fontproperties=font,fontsize=11,color='#526479');fig.subplots_adjust(top=.86,bottom=.28,wspace=.3)
for ext in ['png','svg']:fig.savefig(a.output/f'ORIGINAL_NATIVE_PAIR.{ext}',dpi=170,facecolor=fig.get_facecolor())
report=dict(cases=[dict(case=r['case'],native_status=r['nav']['native_status'],passed=r['nav']['passed'],estimated_goal_error_m=r['nav']['estimated_goal_error_m'],estimated_path_m=r['estimated_path_m'],recorded_until_result_sim_s=r['recorded_until_result_sim_s'],completion_time_sim_s=r['completion_time_sim_s'],gate_fault=r['gate']['fault'],shutdown_zero_published=r['gate']['shutdown_zero_published'])for r in rows],matching_checks=checks,no_truth=True,scope='Single original unchanged pair. Recording duration includes terminal convergence and failure is not arrival. Path from estimated feedback includes jitter.',sources=sources)
(a.output/'ORIGINAL_NATIVE_PAIR.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));files=[p for p in a.output.iterdir()if p.is_file()];(a.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=p.name,bytes=p.stat().st_size,sha256=sha(p))for p in files]),indent=2));print(json.dumps({k:v for k,v in report.items()if k!='sources'},ensure_ascii=False))
