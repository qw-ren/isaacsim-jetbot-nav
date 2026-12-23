"""Native persisted-map phrase trials; one exact preview-confirmed execution, owned cleanup."""
from pathlib import Path
import json,time,subprocess,os,shutil
root=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01');out=root/'semantic_phrases_20261222_02';out.mkdir()
base=root.parent/'demo_semantic_near_20261221_01';old=root.parent/'vision_map_20261216_01';runtime=out/'runtime';shutil.copytree(base/'runtime',runtime)

# Display-only capture load reduction; estimator, sensor topics and every guard unchanged.
p=runtime/'viewport_video.py';code=p.read_text()
code=code.replace("  self.stream=(self.root/'frames.csv').open", "  self.fps=float(json.loads((Path(case)/'CASE.json').read_text()).get('navigation',{}).get('visualization',{}).get('observer_capture_hz',6.25));assert .5<=self.fps<=6.25;self.interval=1./self.fps\n  self.stream=(self.root/'frames.csv').open")
code=code.replace('target_fps_sim=6.25','target_fps_sim=self.fps').replace('self.next_time=now+.16','self.next_time=now+self.interval');p.write_text(code)

case=root.parent/'artifacts/demo_semantic_phrases_20261222_02';result={};started=False
phrases=[('near_colloquial','带我去最近的箱子'),('near_paperbox','导航到最近的纸箱'),('far_polite','请到离我最远的箱子旁边'),('ambiguous','去箱子那里'),('negative','不要去箱子那里'),('unsupported','去找叉车'),('reference','去第二排货架旁边的箱子'),('far_heap','去离我最远的那堆箱子')]
try:
 cfg=json.loads((base/'session/config.json').read_text());cfg['scope']='Persisted RGB-D semantic regions, real pretrained Chinese phrase understanding, current native plan preview and exact preview-confirmed far-heap execution; no model qualification expansion'
 cfg['timeout_wall_s']=1500;cfg['semantic']['navigation_timeout_wall_s']=700;cfg['visualization'].update(headless=False,record_video=True,viewport_size=[640,360],observer_capture_hz=2.5);cfg['semantic']['object_grounding']['preview_trial']['commands']=[text for _,text in phrases];(out/'config.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2))
 subprocess.run(['bash',str(runtime/'manage_jetbot.sh'),'start',case.name,'600','operator','stationary',str(out/'config.json')],check=True);started=True
 deadline=time.monotonic()+240
 while time.monotonic()<deadline:
  try:
   status=json.loads((case/'SEMANTIC_STATUS.json').read_text())
   if status['state']=='READY':break
   if status['state']=='STARTUP_FAILED':raise RuntimeError(str(status))
  except FileNotFoundError:pass
  if(case/'RUNNER_RESULT.json').exists():raise RuntimeError('runner stopped before readiness')
  time.sleep(.5)
 else:raise TimeoutError('semantic readiness')
 env=os.environ.copy();env['PYTHONPATH']=str(case/'source')+':'+env.get('PYTHONPATH','');result['previews']=[]
 def command(text,task,args,budget):
  cli=['/home/admin/isaacsim/python.sh','-m','jetbot_semantic_nav.cli',text,'--case',str(case),'--case-log-only','--id',task,'--timeout',str(budget)]+args
  with(out/(task+'.log')).open('w')as f:p=subprocess.run(cli,stdout=f,stderr=subprocess.STDOUT,env=env,timeout=budget+30)
  artifact=case/'semantic_tasks'/(task+'.json');return dict(id=task,text=text,exit=p.returncode,task=json.loads(artifact.read_text())if artifact.exists()else None)
 for key,text in phrases:
  row=command(text,'preview_'+key,['--dry-run'],180);result['previews'].append(row);(out/'PROGRESS.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
  if json.loads((case/'GATE_PROGRESS.json').read_text()).get('fault'):raise RuntimeError('gate fault during previews')
 last=result['previews'][-1]
 if last['task']and last['task'].get('state')=='DRY_RUN_COMPLETE':result['execute']=command(last['text'],'execute_far_heap',['--execute-preview',last['id']],720)
 else:result['execute_skipped']='No successful matching preview; no substitute target'
except Exception as exc:result['error']=repr(exc)
finally:
 if started and not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text(json.dumps(dict(reason='bounded semantic phrase showcase finished',power_operation=False)))
 deadline=time.monotonic()+70
 while started and not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 for name in ['SEMANTIC_STATUS.json','RUNNER_RESULT.json','GATE_RESULT.json']:
  if(case/name).exists():result[name]=json.loads((case/name).read_text())
 (out/'RESULT.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print(json.dumps(result,ensure_ascii=False),flush=True)
