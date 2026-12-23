from pathlib import Path
import subprocess,json,time,os,signal
root=Path("/home/admin/jetbot-warehouse/ppo_candidate_20261221_01");py="/home/admin/isaacsim/python.sh"
results=[]
for name in ['Aearly_ppo','Aearly_dwb']:
 case=root.parent/'artifacts'/('ppo_native_'+name+'_20261221_01')
 r=subprocess.run(['bash',str(root/'runtime/manage_jetbot.sh'),'start',case.name,'100','nav2','stationary',str(root/('config_'+name+'.json'))])
 if r.returncode:results.append(dict(case=case.name,start_exit=r.returncode));break
 recorder=None
 try:
  renv=os.environ.copy();renv['ROS_DOMAIN_ID']='51'
  log=(case/'ppo_record.log').open('w');recorder=subprocess.Popen([py,str(root/'runtime/record_ppo_inputs.py'),'--case',str(case),'--max-wall-s','550'],stdout=log,stderr=subprocess.STDOUT,env=renv,start_new_session=True)
  deadline=time.monotonic()+550
  while not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
  if not(case/'RUNNER_RESULT.json').exists():(case/'STOP_REQUESTED.json').write_text('{"reason":"bounded validation timeout","power_operation":false}')
  deadline=time.monotonic()+45
  while not(case/'RUNNER_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(.5)
 finally:
  if recorder and recorder.poll()is None:
   os.killpg(recorder.pid,signal.SIGINT)
   try:recorder.wait(timeout=15)
   except subprocess.TimeoutExpired:os.killpg(recorder.pid,signal.SIGTERM);recorder.wait(timeout=5)
  if recorder:log.close()
 def read(n):
  try:return json.loads((case/n).read_text())
  except (FileNotFoundError,json.JSONDecodeError):return None
 row=dict(case=case.name,runner=read('RUNNER_RESULT.json'),navigation=read('NAVIGATION_RESULT.json'),policy=read('PPO_NATIVE_CANDIDATE_STATUS.json'),gate=read('GATE_RESULT.json'),capture=read('ppo_capture/RESULT.json'));results.append(row)
 (root/'PAIRED_AEARLY_RESULT.json').write_text(json.dumps(dict(transport_passed=None,native_runs=results,power_operation=False),indent=2))
 print(json.dumps(row),flush=True)
 # Both paired controllers are evaluated; failed cases are not retried.
