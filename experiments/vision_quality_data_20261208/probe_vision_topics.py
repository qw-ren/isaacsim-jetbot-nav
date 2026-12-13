"""Check live detection diagnostics and annotated image share a capture header."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

ap=argparse.ArgumentParser(description=__doc__)
ap.add_argument('--output',required=True)
ap.add_argument('--timeout',type=float,default=90.)
args=ap.parse_args()
rclpy.init()
node=Node('vision_topic_probe')
frames={}
result=dict(annotated_messages=0,diagnostic_messages=0,matched=False)

def stamp(msg):
    return (msg.header.stamp.sec,msg.header.stamp.nanosec)

def on_image(msg):
    result['annotated_messages']+=1
    frames[stamp(msg)]=dict(frame_id=msg.header.frame_id,width=msg.width,height=msg.height,encoding=msg.encoding)

def on_detection(msg):
    result['diagnostic_messages']+=1
    data=json.loads(msg.data)
    for key in ('stamp','frame_id','image_size','detections'):
        if key not in data:
            result['error']='missing detection field '+key;return
    if data['detections'] and not all('detection_id' in d and 'track_confirmed' in d
                                      and 'localization_method' in d and 'quality_flags' in d
                                      for d in data['detections']):
        result['error']='missing per-detection diagnostics';return
    sec=int(data['stamp']);nsec=round((data['stamp']-sec)*1e9)
    for key in ((sec,nsec),(sec,nsec-1),(sec,nsec+1)):
        frame=frames.get(key)
        if frame and frame['frame_id']==data['frame_id'] and [frame['width'],frame['height']]==data['image_size']:
            result.update(matched=True,frame_id=frame['frame_id'],image_size=data['image_size'],
                          diagnostic_fields=sorted(data['detections'][0]) if data['detections'] else [])

node.create_subscription(Image,'/perception/annotated_image',on_image,10)
node.create_subscription(String,'/perception/detections',on_detection,10)
end=time.monotonic()+args.timeout
while time.monotonic()<end and not result['matched'] and 'error' not in result:
    rclpy.spin_once(node,timeout_sec=.2)
with open(args.output,'w') as stream: json.dump(result,stream,indent=2)
node.destroy_node();rclpy.shutdown()
print(json.dumps(result))
raise SystemExit(0 if result['matched'] else 1)
