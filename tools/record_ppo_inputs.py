#!/usr/bin/env python3
"""Read-only raw ROS/estimated-TF recorder. No velocity publisher or truth subscription."""
import argparse,json,time,math,signal,platform
from pathlib import Path
from collections import Counter
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.clock import Clock,ClockType
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry,Path as RosPath
from rosgraph_msgs.msg import Clock as ClockMsg
from geometry_msgs.msg import Twist,TwistStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformListener


def stamp(s):return float(s.sec)+float(s.nanosec)*1e-9

def safe(value):
 if isinstance(value,dict):return{k:safe(v)for k,v in value.items()}
 if isinstance(value,(list,tuple)):return[safe(v)for v in value]
 if isinstance(value,float)and not math.isfinite(value):return None
 if hasattr(value,'tolist'):return safe(value.tolist())
 return value

class Recorder(Node):
 def __init__(self,case):
  super().__init__('ppo_raw_inputs_recorder',parameter_overrides=[Parameter('use_sim_time',value=True)])
  self.case=case;self.out=case/'ppo_capture';self.out.mkdir(exist_ok=False)
  self.raw=(self.out/'raw.jsonl').open('x');self.aligned=(self.out/'aligned.jsonl').open('x')
  self.latest={};self.counts=Counter();self.index=0;self.done_scan=None;self.pending=None;self.rows=0;self.tf_missing=0
  self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
  topics=[('scan','/jetbot/scan',LaserScan),('odom','/jetbot/odom',Odometry),('path','/plan',RosPath),('clock','/clock',ClockMsg),
   ('nav2_proposal','/jetbot/nav2_proposal',Twist),('policy_proposal','/jetbot/policy_proposal',TwistStamped),
   ('gate_input','/jetbot/nav_cmd_vel',Twist),('gate_output','/jetbot/cmd_vel',Twist)]
  self.topics=topics
  for name,topic,kind in topics:self.create_subscription(kind,topic,lambda m,n=name,t=topic:self.receive(n,t,m),10)
  self.create_subscription(TFMessage,'/tf',lambda m:self.receive('tf','/tf',m),QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE))
  self.create_subscription(TFMessage,'/tf_static',lambda m:self.receive('tf_static','/tf_static',m),QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.create_timer(.03,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME));self.last_info=0
 def receive(self,name,topic,msg):
  wall=time.monotonic();data=message_to_ordereddict(msg);extra={}
  if name=='scan':
   ranges=list(msg.ranges);finite=[math.isfinite(x)for x in ranges];valid=[f and msg.range_min<=x<=msg.range_max for x,f in zip(ranges,finite)]
   kinds=['valid'if v else('nan'if math.isnan(x)else'positive_inf'if x==math.inf else'negative_inf'if x==-math.inf else'zero'if x==0 else'below_range_min'if x<msg.range_min else'above_range_max')for x,v in zip(ranges,valid)]
   extra=dict(finite_mask=finite,valid_mask=valid,invalid_encoding=kinds)
  self.index+=1;row=dict(event_id=self.index,topic=topic,kind=name,received_wall_monotonic=wall,received_wall_unix_ns=time.time_ns(),received_sim=self.get_clock().now().nanoseconds*1e-9,data=safe(data),**extra)
  self.raw.write(json.dumps(row,allow_nan=False)+'\n');self.counts[name]+=1
  if name in('scan','odom','path','clock'):self.latest[name]=(msg,row)
 def info(self):
  result={}
  for _,topic,_ in self.topics:
   pubs=[]
   for p in self.get_publishers_info_by_topic(topic):
    q=p.qos_profile;pubs.append(dict(node=p.node_name,namespace=p.node_namespace,type=p.topic_type,qos=dict(depth=q.depth,reliability=q.reliability.name,durability=q.durability.name,history=q.history.name)))
   result[topic]=pubs
  with (self.out/'TOPIC_ENDPOINTS_HISTORY.jsonl').open('a') as f:f.write(json.dumps(dict(wall=time.monotonic(),topics=result))+'\n')
  if any(result.values()):(self.out/'TOPIC_ENDPOINTS.json').write_text(json.dumps(result,indent=2))
 def tick(self):
  wall=time.monotonic()
  if wall-self.last_info>5:self.info();self.last_info=wall
  if self.pending is None:
   if not all(k in self.latest for k in('scan','odom','path','clock')):return
   index=self.latest['scan'][1]['event_id']
   if index==self.done_scan:return
   self.pending=(wall,dict(self.latest))
  began,inputs=self.pending;odom=inputs['odom'][0];path=inputs['path'][0];tr=None;error=None
  try:
   t=self.buffer.lookup_transform('chassis',path.header.frame_id,Time.from_msg(odom.header.stamp)).transform
   tr=[t.translation.x,t.translation.y,t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]
  except Exception as exc:
   error=str(exc)
   if wall-began<.5:return
  now=stamp(inputs['clock'][0].clock)
  row=dict(scan_event_id=inputs['scan'][1]['event_id'],event_ids={k:v[1]['event_id']for k,v in inputs.items()},
   inputs={k:v[1]for k,v in inputs.items()},sample_wall=began,sample_sim=now,
   alignment_wait_wall_s=wall-began,T_chassis_path_at_odom=tr,tf_lookup_stamp=stamp(odom.header.stamp),
   tf_target='chassis',tf_source=path.header.frame_id,tf_error=error,
   wall_ages={k:began-v[1]['received_wall_monotonic']for k,v in inputs.items()},
   sim_ages={k:now-(stamp(v[0].clock)if k=='clock'else stamp(v[0].header.stamp))for k,v in inputs.items()},
   context='latest received four inputs at recorder sampling; not an actual PPO execution',truth_input=False)
  self.aligned.write(json.dumps(row,allow_nan=False)+'\n');self.raw.flush();self.aligned.flush();self.rows+=1;self.tf_missing+=int(tr is None)
  self.done_scan=inputs['scan'][1]['event_id'];self.pending=None
 def close(self):
  self.raw.flush();self.aligned.flush();self.info()
  (self.out/'RESULT.json').write_text(json.dumps(dict(counts=self.counts,aligned_samples=self.rows,missing_tf_samples=self.tf_missing,
   published_topics=[],truth_subscriptions=[],ros_domain_id=__import__('os').environ.get('ROS_DOMAIN_ID'),python=platform.python_version(),
   schema='jetbot.ppo_capture.v1',ranges='original float values; nonfinite null with per-beam invalid_encoding',capture_source='actual sensor_bridge ROS topics; selected controller recorded from CASE',selected_control_source=json.loads((self.case/'CASE.json').read_text()).get('navigation',{}).get('extensions',{}).get('control_source','nav2')),indent=2))
  self.raw.close();self.aligned.close()

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);p.add_argument('--max-wall-s',type=float,default=1800);a=p.parse_args()
 rclpy.init();node=Recorder(a.case);start=time.monotonic()
 try:
  while rclpy.ok()and time.monotonic()-start<a.max_wall_s and not(a.case/'RUNNER_RESULT.json').exists() and not(a.case/'CAPTURE_STOP.json').exists():rclpy.spin_once(node,timeout_sec=.1)
 except KeyboardInterrupt:pass
 finally:
  node.close();node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
