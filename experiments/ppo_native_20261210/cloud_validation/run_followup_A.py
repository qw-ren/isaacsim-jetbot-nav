from pathlib import Path
import subprocess,json,time,os,signal
root=Path('/home/admin/jetbot-warehouse/ppo_candidate_20261210_01');py='/home/admin/isaacsim/python.sh'
deadline=time.monotonic()+600
while not(root/'VALIDATION_RESULT.json').exists()and time.monotonic()<deadline:time.sleep(1)
prior=json.loads((root/'VALIDATION_RESULT.json').read_text());results=prior.get('native_runs',[])
if not results:raise SystemExit('No native short result')
nav=results[0].get('navigation')or{}
if nav.get('passed')or nav.get('estimated_goal_error_m',1)>.05 or (nav.get('gate')or{}).get('fault'):raise SystemExit('Followup not applicable')
if (root.parent/'artifacts/ppo_native_A_20261210_01').exists():raise SystemExit('A CASE already exists')
for name in ['A']:
 case=root.parent/'artifacts'/('ppo_native_'+name+'_20261210_01')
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
 (root/'VALIDATION_RESULT.json').write_text(json.dumps(dict(transport_passed=True,native_runs=results,power_operation=False),indent=2))
 print(json.dumps(row),flush=True)
 if not row['navigation']or not row['navigation'].get('passed'):break
