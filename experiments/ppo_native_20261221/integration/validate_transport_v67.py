#!/usr/bin/env python3
"""Isolated DDS policy/mux/gate checks for V2 candidates using synthetic inputs; no simulator/actuator. V67 adapter."""
import argparse,json,math,os,signal,subprocess,time,sys
import numpy as np
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist,TwistStamped,TransformStamped,PoseStamped
from nav_msgs.msg import Odometry,Path as RosPath
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster

p=argparse.ArgumentParser(description=__doc__);p.add_argument('--deployment',type=Path,required=True);p.add_argument('--source-case',type=Path,required=True);p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--mask-bank',type=Path,default=Path(__file__).resolve().parents[1]/'data/native/train_candidate_scans.npz');p.add_argument('--candidate-sha256',required=True);p.add_argument('--python',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--domain',type=int,default=52);p.add_argument('--modes',default='disconnect,pause_clock,scan_cutoff,unknown_scan,reverse_clock,partial_scan,close_return');a=p.parse_args();modes=a.modes.split(',');assert all(x in ('disconnect','pause_clock','scan_cutoff','unknown_scan','reverse_clock','partial_scan','close_return')for x in modes)
assert int(os.environ.get('ROS_DOMAIN_ID','0'))==a.domain,'ROS_DOMAIN_ID must match --domain'
cfg=json.loads(a.source_case.read_text());assert cfg['simulation_only'] is True
assert a.domain!=int(cfg['ros_domain_id']),'Use a domain isolated from the source simulation CASE'
sys.path.insert(0,str(a.deployment/'rl'))
from deployment.v6 import load_candidate
from deployment.recorded_masks import MaskSequence
load_candidate(a.checkpoint,a.candidate_sha256)
sequence=None
a.output.mkdir(exist_ok=False);summary=[]
rclpy.init()
for mode in modes:
 case=a.output/mode;case.mkdir();c=dict(cfg);c['ros_domain_id']=a.domain;c['navigation']=dict(goals=[[4.,0.,0.]],extensions=dict(command_mux=True,control_source='ppo'));(case/'CASE.json').write_text(json.dumps(c,indent=2))
 n=Node('transport_fixture_'+mode);pub_clock=n.create_publisher(Clock,'/clock',10);pub_scan=n.create_publisher(LaserScan,'/jetbot/scan',10);pub_odom=n.create_publisher(Odometry,'/jetbot/odom',10);pub_path=n.create_publisher(RosPath,'/plan',10);arm=n.create_client(SetBool,'/jetbot/arm');tf=StaticTransformBroadcaster(n);transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='chassis';transform.transform.rotation.w=1.;tf.sendTransform(transform)
 records=[];proposals=[]
 n.create_subscription(Twist,'/jetbot/cmd_vel',lambda m:records.append((time.monotonic(),m.linear.x,m.angular.z)),10)
 n.create_subscription(TwistStamped,'/jetbot/policy_proposal',lambda m:proposals.append((time.monotonic(),m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.twist.linear.x,m.twist.angular.z)),10)
 handles=[];children={};start=time.monotonic();last_pub=-1.;last_path=-1;phase=None;phase_time=None;frozen_sim=None
 def launch(label,args):
  handle=(case/(label+'.log')).open('w');handles.append(handle);children[label]=subprocess.Popen([a.python,*map(str,args)],stdout=handle,stderr=subprocess.STDOUT,env=os.environ.copy(),start_new_session=True)
 runtime=a.deployment.parent/'runtime'
 launch('gate',[runtime/'velocity_gate.py','--case',case]);launch('mux',[runtime/'command_mux.py','--case',case]);launch('policy',[a.deployment/'rl/deploy_native_candidate.py','--ros-args','-p','use_sim_time:=true','-p','case_path:='+str(case/'CASE.json'),'-p','checkpoint:='+str(a.checkpoint),'-p','candidate_sha256:='+a.candidate_sha256])
 def read(name):
  try:return json.loads((case/name).read_text())
  except (FileNotFoundError,json.JSONDecodeError):return {}
 def pump(duration):
  global last_pub,last_path
  end=time.monotonic()+duration
  while time.monotonic()<end:
   wall=time.monotonic();elapsed=wall-start;sim=10.+elapsed*.24
   if phase=='pause_clock':sim=frozen_sim
   if phase=='reverse_clock':sim-=5.
   if elapsed-last_pub>=.02:
    last_pub=elapsed;stamp=Time(seconds=sim).to_msg();clock=Clock();clock.clock=stamp;pub_clock.publish(clock)
    odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='chassis';odom.pose.pose.orientation.w=1.;pub_odom.publish(odom)
    if phase!='scan_cutoff':
     scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id='chassis';scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/1440;scan.range_min=.15;scan.range_max=20.;scan.ranges=[5.]*1440
     if phase=='unknown_scan':scan.ranges=[float('nan')]*1440
     if phase in ('partial_scan','close_return'):
      # Synthetic periodic missingness, not recorded masks or native world replay.
      geometry=dict(angle_min=-math.pi,angle_increment=2*math.pi/1440,range_min=.15,range_max=20.)
      for field in ('angle_min','angle_increment','range_min','range_max'):setattr(scan,field,float(geometry[field]))
      scan.angle_max=scan.angle_min+1439*scan.angle_increment
      values=np.where(np.arange(1440)%7!=0,5.,np.nan)
      if phase=='close_return':values[721]=.2;values[722]=np.nan
      scan.ranges=values.tolist()
     pub_scan.publish(scan)
    index=math.floor(sim-10.)
    if index!=last_path:
     last_path=index;path=RosPath();path.header.stamp=stamp;path.header.frame_id='map';p0=PoseStamped();p0.pose.orientation.w=1.;p1=PoseStamped();p1.pose.position.x=4.;p1.pose.orientation.w=1.;path.poses=[p0,p1];pub_path.publish(path)
   rclpy.spin_once(n,timeout_sec=.003)
 result={'mode':mode,'scope':'synthetic inputs and synthetic periodic missingness at RTF.24, real ROS V2 policy/mux/gate, isolated domain; no robot motion','checkpoint_sha256':a.candidate_sha256}
 try:
  deadline=time.monotonic()+18
  while time.monotonic()<deadline:
   pump(.1)
   policy=read('PPO_NATIVE_CANDIDATE_STATUS.json');mux=read('MUX_PROGRESS.json')
   if arm.service_is_ready()and policy.get('fault')is None and policy.get('inferences',0)>0 and mux.get('published',0)>4:break
  else:raise TimeoutError('startup: '+str(read('PPO_NATIVE_CANDIDATE_STATUS.json'))+' mux='+str(read('MUX_PROGRESS.json')))
  req=SetBool.Request();req.data=True;future=arm.call_async(req);deadline=time.monotonic()+3
  while not future.done()and time.monotonic()<deadline:pump(.05)
  assert future.done()and future.result().success, 'arm failed '+str(future.result())
  baseline_start=time.monotonic();pump(8.5 if mode=='disconnect'else 3.)
  baseline=read('GATE_PROGRESS.json');before=read('PPO_NATIVE_CANDIDATE_STATUS.json');assert baseline.get('armed')and baseline.get('fault')is None,baseline
  assert any(t>baseline_start and abs(v)>.01 for t,v,w in records),'no nonzero gate output on ideal fixture'
  assert read('MUX_PROGRESS.json').get('fault')is None
  result['baseline_policy']=before;result['baseline_gate']=baseline
  phase_time=time.monotonic();frozen_sim=10.+(phase_time-start)*.24;phase=mode
  if mode=='disconnect':os.killpg(children['policy'].pid,signal.SIGKILL);children['policy'].wait(timeout=5)
  pump(1.6)
  after=read('PPO_NATIVE_CANDIDATE_STATUS.json');gate=read('GATE_PROGRESS.json');mux=read('MUX_PROGRESS.json');tail=[x for x in records if x[0]>phase_time+1.2]
  if mode=='partial_scan':
   assert after.get('fault')is None and after.get('inferences',0)>before.get('inferences',0),(after,before)
   assert mux.get('fault')is None and gate.get('fault')is None,(mux,gate)
  else:assert tail and all(abs(v)+abs(w)<1e-9 for _,v,w in tail),(gate,after)
  if mode=='disconnect':assert mux.get('fault')=='SELECTED_SOURCE_TIMEOUT'and gate.get('fault')=='INPUT_TIMEOUT',(mux,gate)
  if mode=='pause_clock':assert 'stopped advancing'in str(after.get('fault')),after
  if mode=='scan_cutoff':assert gate.get('fault')=='SCAN_TIMEOUT',gate
  if mode=='unknown_scan':assert 'no valid returns'in str(after.get('fault')),after
  if mode=='close_return':assert '0.40m radial guard'in str(after.get('fault')),after
  if mode=='reverse_clock':assert 'reversed'in str(after.get('fault'))and mux.get('fault')in('PROPOSAL_TIME_REVERSED','PROPOSAL_SIM_AGE','SELECTED_SOURCE_TIMEOUT'),(after,mux)
  result.update(passed=True,phase_wall=phase_time,policy_after=after,gate_after=gate,mux_after=mux)
 except Exception as exc:
  result.update(passed=False,error=repr(exc))
 finally:
  for label,child in reversed(list(children.items())):
   try:os.killpg(child.pid,signal.SIGINT)
   except ProcessLookupError:pass
  for label,child in children.items():
   try:child.wait(timeout=6)
   except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3);result.setdefault('forced_cleanup',[]).append(label)
  for handle in handles:handle.close()
  (case/'fixture_outputs.json').write_text(json.dumps(dict(gate=records,policy=proposals),indent=2));(case/'RESULT.json').write_text(json.dumps(result,indent=2));n.destroy_node()
 summary.append(result);print(json.dumps({'mode':mode,'passed':result['passed'],'error':result.get('error')}),flush=True)
 if not result['passed']:break
(a.output/'RESULT.json').write_text(json.dumps(dict(passed=len(summary)==len(modes) and all(x['passed']for x in summary),cases=summary),indent=2));rclpy.shutdown()
raise SystemExit(0 if len(summary)==len(modes) and all(x['passed']for x in summary)else 1)
