"""Record one DWB B replan using the passed config; no algorithm or guard changes."""
from pathlib import Path
import json,subprocess,time,os,signal
root=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01')
case=root.parent/'artifacts/ppo_native_VideoBDWB_20261223_01'
assert not case.exists(), 'Never overwrite a CASE'
config=json.loads((root.parent/'ppo_candidate_20261221_01/config_Bdwb.json').read_text())
config['visualization'].update(record_video=True,headless=False,viewport_size=[640,360],observer_capture_hz=2.5)
config['scope']='Observer recording repeat of previously passed DWB B replan, unchanged original algorithm parameters and guards; not a PPO B result.'
cp=root/'config_VideoBDWB.json';assert not cp.exists();cp.write_text(json.dumps(config,indent=2))
r=subprocess.run(['bash',str(root/'video_runtime_20261223/manage_jetbot.sh'),'start',case.name,'180','nav2','stationary',str(cp)])
assert r.returncode==0,r.returncode
log=(case/'ppo_record.log').open('w');recorder=subprocess.Popen(['/home/admin/isaacsim/python.sh',str(root/'runtime/record_ppo_inputs.py'),'--case',str(case),'--max-wall-s','1050'],stdout=log,stderr=subprocess.STDOUT,env={**os.environ,'ROS_DOMAIN_ID':'51'},start_new_session=True)
try:
 deadline=time.monotonic()+1050
 while not (case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 if not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text('{"reason":"bounded B recording","power_operation":false}')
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
result=dict(case=case.name,observer_recording_only=True,goal_precision_unchanged=True,gate_unchanged=True,runner=read('RUNNER_RESULT.json'),navigation=read('NAVIGATION_RESULT.json'),gate=read('GATE_RESULT.json'))
(root/'DWB_VIDEO_B_RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
