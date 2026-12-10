#!/usr/bin/env python3
"""Read-only, exact-stamp RGB-D evidence collector; no control/TF publication."""
import argparse,json,time
from pathlib import Path
import rclpy,cv2,numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
parser=argparse.ArgumentParser();parser.add_argument('--case',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);parser.add_argument('--duration-wall-s',type=float,default=360.);args=parser.parse_args()
out=args.output;out.mkdir(exist_ok=False);case=args.case
rclpy.init();node=Node('crossview_evidence_only');rgb={};depth={};last=-1.;count=0;unmatched=0
log=(out/'frames.jsonl').open('x')
def decode(m, color=False):
 if color:
  a=np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
  if m.encoding=='rgb8':return cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
  if m.encoding=='bgr8':return a
  raise ValueError('Unexpected RGB encoding '+m.encoding)
 dtype=np.dtype('>f4' if m.is_bigendian else '<f4') if m.encoding=='32FC1' else np.dtype('>u2' if m.is_bigendian else '<u2') if m.encoding=='16UC1' else None
 if dtype is None:raise ValueError('Unexpected depth encoding '+m.encoding)
 return np.frombuffer(m.data,dtype=dtype).reshape(m.height,m.step//dtype.itemsize)[:,:m.width]
def store(cache,m):
 key=round(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,6);cache[key]=m
 while len(cache)>100:cache.pop(next(iter(cache)))
def packet(m):
 global last,count,unmatched
 p=json.loads(m.data);stamp=p['stamp']
 if stamp-last<.5:return
 key=round(stamp,6)
 if key not in rgb or key not in depth:unmatched+=1;return
 count+=1;last=stamp;name='%04d'%count
 cv2.imwrite(str(out/(name+'.png')),decode(rgb[key], True))
 np.savez_compressed(out/(name+'.npz'),depth=decode(depth[key]))
 log.write(json.dumps(dict(file=name,packet=p,rgb_stamp=key,depth_stamp=key,depth_encoding=depth[key].encoding,rgb_frame_id=rgb[key].header.frame_id,depth_frame_id=depth[key].header.frame_id))+'\n');log.flush()
node.create_subscription(Image,'/jetbot/image_raw',lambda m:store(rgb,m),qos_profile_sensor_data)
node.create_subscription(Image,'/jetbot/depth/image_rect_raw',lambda m:store(depth,m),qos_profile_sensor_data)
node.create_subscription(String,'/perception/objects_2d',packet,10)
start=time.monotonic()
while time.monotonic()-start<args.duration_wall_s and not(case/'RUNNER_RESULT.json').exists():rclpy.spin_once(node,timeout_sec=.1)
log.close();(out/'RESULT.json').write_text(json.dumps(dict(frames=count,unmatched=unmatched,read_only=True)))
node.destroy_node();rclpy.shutdown()
