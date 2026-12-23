from pathlib import Path
import json,time,subprocess,os
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent02';out=r.parent/'demo_semantic_near_20261221_01/session';out.mkdir();case=r.parent/'artifacts/demo_region_near_20261221_01';result={};started=False
try:
 cfg=json.loads((d/'reload.json').read_text());cfg['timeout_wall_s']=900;cfg['semantic']['approach_observer_fallback']=True;cfg['scope']='Fresh simulation, persisted 67m survey map, no visual detection or mapping updates; execute safely planned far box region'
 (out/'config.json').write_text(json.dumps(cfg,indent=2))
 subprocess.run(['bash',str(r.parent/'demo_semantic_near_20261221_01/runtime/manage_jetbot.sh'),'start',case.name,'600','operator','stationary',str(out/'config.json')],check=True);started=True
 deadline=time.monotonic()+230
 while time.monotonic()<deadline:
  try:
   status=json.loads((case/'SEMANTIC_STATUS.json').read_text())
   if status['state']=='READY':break
   if status['state']=='STARTUP_FAILED':raise RuntimeError(str(status))
  except FileNotFoundError:pass
  if(case/'RUNNER_RESULT.json').exists():raise RuntimeError('runner stopped')
  time.sleep(.5)
 else:raise TimeoutError('map reload readiness')
 env=os.environ.copy();env['PYTHONPATH']=str(case/'source')+':'+env.get('PYTHONPATH','')
 base=['/home/admin/isaacsim/python.sh','-m','jetbot_semantic_nav.cli','到最近的箱子','--case',str(case),'--case-log-only']
 for label,args in [('preview',['--id','near_preview01','--dry-run','--timeout','150']),('execute',['--id','near_execute01','--execute-preview','near_preview01','--timeout','700'])]:
  with(out/(label+'.log')).open('w')as f:p=subprocess.run(base+args,stdout=f,stderr=subprocess.STDOUT,env=env,timeout=730)
  result[label]=p.returncode
  if p.returncode:break
except Exception as exc:result['error']=repr(exc)
finally:
 if started and not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text(json.dumps(dict(reason='persistent far-target validation finished',power_operation=False)))
 deadline=time.monotonic()+65
 while started and not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 for name in ['SEMANTIC_STATUS.json','RUNNER_RESULT.json']:
  if(case/name).exists():result[name]=json.loads((case/name).read_text())
 (out/'RESULT.json').write_text(json.dumps(result,indent=2))
