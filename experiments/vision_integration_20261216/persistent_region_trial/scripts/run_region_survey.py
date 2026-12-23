from pathlib import Path
import os,subprocess,time,signal,json
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent01';case=r.parent/'artifacts/region_survey_20261216_01';py='/home/admin/isaacsim/python.sh';children=[];handles=[];error=None
try:
 subprocess.run(['bash',str(d/'runtime/manage_jetbot.sh'),'start',case.name,'600','nav2','stationary',str(d/'survey.json')],check=True)
 deadline=time.monotonic()+120
 while not(case/'camera_contract.json').exists():
  if(case/'RUNNER_RESULT.json').exists()or time.monotonic()>deadline:raise RuntimeError('camera startup')
  time.sleep(.5)
 env=os.environ.copy();env['PYTHONPATH']=str(case/'source')+':'+str(r/'repo/tools')+':'+env.get('PYTHONPATH','')
 for args,name in [([py,'-m','jetbot_semantic_nav.surface_mapper','--case',str(case),'--output',str(d/'survey_map')],'mapper'),([py,'-m','atongmu_perception_ros.perception_node','--ros-args','--params-file',str(r/'VISION_ROS.yaml')],'vision'),([py,str(r/'repo/tools/capture_visual_association.py'),'--case',str(case),'--output',str(d/'frames'),'--duration-wall-s','1680'],'capture')]:
  f=(d/(name+'.log')).open('w');handles.append(f);children.append(subprocess.Popen(args,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
 deadline=time.monotonic()+1660
 while not(case/'RUNNER_RESULT.json').exists():
  if time.monotonic()>deadline:raise TimeoutError('bounded survey')
  if any(p.poll()is not None for p in children[:2]):raise RuntimeError('mapper/detector exited')
  time.sleep(1)
except Exception as exc:error=repr(exc)
finally:
 if case.exists()and not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text(json.dumps(dict(reason='survey owner cleanup',power_operation=False)))
 for child in reversed(children):
  if child.poll()is None:
   os.killpg(child.pid,signal.SIGINT)
   try:child.wait(timeout=25)
   except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=10)
 for f in handles:f.close()
 def read(p):return json.loads(p.read_text())if p.exists()else None
 (d/'SURVEY_RESULT.json').write_text(json.dumps(dict(error=error,navigation=read(case/'NAVIGATION_RESULT.json'),runner=read(case/'RUNNER_RESULT.json'),mapper=read(d/'survey_map/ROS_RESULT.json')),indent=2))
