from pathlib import Path
import os,subprocess,time,json,shutil
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent01';case=r.parent/'artifacts/region_reload_20261216_01';result={};started=False
try:
 deadline=time.monotonic()+1800
 while not(d/'SURVEY_RESULT.json').exists():
  if time.monotonic()>deadline:raise TimeoutError('survey finalization wait')
  time.sleep(2)
 survey=json.loads((d/'SURVEY_RESULT.json').read_text())
 if survey.get('error') or not survey.get('navigation',{}).get('passed'):raise RuntimeError('survey did not pass; reload not started')
 runtime=d/'reload_runtime';shutil.copytree(d/'runtime',runtime)
 for rel,dst in [('isaac_sim/jetbot_fastlivo/supervise.py','supervise.py'),('ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/manager.py','jetbot_semantic_nav/manager.py'),('ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/surface_mapper.py','jetbot_semantic_nav/surface_mapper.py')]:shutil.copy(r/'repo'/rel,runtime/dst)
 cfg=json.loads((d/'survey.json').read_text());semantic=cfg.pop('surface_mapping');semantic.update(load_region_map=str(d/'survey_map'),mapping_updates_enabled=False)
 semantic['object_grounding']['preview_trial']['commands']=['到最近的箱子','到最远的箱子']
 cfg['semantic']=semantic;cfg['goals']=[[0,6,0]];cfg['timeout_wall_s']=1100;cfg['scope']='Reload persisted survey map in fresh simulation; visual mapping updates disabled; no remapping before semantic navigation'
 (d/'reload.json').write_text(json.dumps(cfg,indent=2))
 subprocess.run(['bash',str(runtime/'manage_jetbot.sh'),'start',case.name,'240','operator','stationary',str(d/'reload.json')],check=True);started=True
 deadline=time.monotonic()+230
 while time.monotonic()<deadline:
  try:
   state=json.loads((case/'SEMANTIC_STATUS.json').read_text())['state']
   if state=='READY':break
   if state=='STARTUP_FAILED':raise RuntimeError((case/'SEMANTIC_STATUS.json').read_text())
  except FileNotFoundError:pass
  if(case/'RUNNER_RESULT.json').exists():raise RuntimeError('reload runner stopped')
  time.sleep(.5)
 else:raise TimeoutError('reload readiness')
 env=os.environ.copy();env['PYTHONPATH']=str(case/'source')+':'+env.get('PYTHONPATH','')
 for label,text,args in [('far_preview','到最远的箱子',['--id','reload_far_preview01','--dry-run','--timeout','130']),('near_preview','到最近的箱子',['--id','reload_near_preview01','--dry-run','--timeout','130']),('near_execute','到最近的箱子',['--id','reload_near_execute01','--execute-preview','reload_near_preview01','--timeout','480'])]:
  with(d/(label+'.log')).open('w')as f:p=subprocess.run(['/home/admin/isaacsim/python.sh','-m','jetbot_semantic_nav.cli',text,'--case',str(case),'--case-log-only',*args],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=510)
  result[label]=p.returncode
  if label!='far_preview'and p.returncode:break
except Exception as exc:result['error']=repr(exc)
finally:
 if started and not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text(json.dumps(dict(reason='reload semantic validation complete',power_operation=False)))
 deadline=time.monotonic()+65
 while started and not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 for name in ['SEMANTIC_STATUS.json','RUNNER_RESULT.json']:
  if(case/name).exists():result[name]=json.loads((case/name).read_text())
 (d/'RELOAD_RESULT.json').write_text(json.dumps(result,indent=2))
