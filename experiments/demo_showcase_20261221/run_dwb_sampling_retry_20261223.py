"""One bounded DWB-only sampling ablation; no goal/gate/watchdog changes."""
from pathlib import Path
import json,subprocess,time,os,signal
root=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01')
case=root.parent/'artifacts/ppo_native_VideoDWBGrid13_20261223_01'
assert not case.exists(), 'Never overwrite a CASE'
config=json.loads((root/'config_VideoDWB.json').read_text())
key='controller_server/ros__parameters/FollowPath/vtheta_samples'
assert config['parameter_overrides'].get(key,20)==20
config['parameter_overrides'][key]=13
config['scope']='DWB-only vtheta_samples 20→13 ablation; same static asset, goals, precision, estimator and original safety. Not the unchanged paired baseline.'
cp=root/'config_VideoDWBGrid13.json';assert not cp.exists();cp.write_text(json.dumps(config,indent=2))
r=subprocess.run(['bash',str(root/'video_runtime_20261223/manage_jetbot.sh'),'start',case.name,'100','nav2','stationary',str(cp)])
assert r.returncode==0,r.returncode
log=(case/'ppo_record.log').open('w');recorder=subprocess.Popen(['/home/admin/isaacsim/python.sh',str(root/'runtime/record_ppo_inputs.py'),'--case',str(case),'--max-wall-s','550'],stdout=log,stderr=subprocess.STDOUT,env={**os.environ,'ROS_DOMAIN_ID':'51'},start_new_session=True)
try:
 deadline=time.monotonic()+550
 while not (case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 if not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text('{"reason":"bounded sampling retry","power_operation":false}')
 deadline=time.monotonic()+45
 while not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
finally:
 if recorder.poll()is None:
  os.killpg(recorder.pid,signal.SIGINT)
  try:recorder.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(recorder.pid,signal.SIGTERM);recorder.wait(timeout=5)
 log.close()
def read(n):
 p=case/n
 return json.loads(p.read_text())if p.exists()else None
result=dict(case=case.name,changed_parameter=key,before=20,after=13,goal_precision_unchanged=True,gate_unchanged=True,runner=read('RUNNER_RESULT.json'),navigation=read('NAVIGATION_RESULT.json'),gate=read('GATE_RESULT.json'))
(root/'DWB_GRID13_RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
