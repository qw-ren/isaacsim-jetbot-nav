"""Experimental RGB-D surface identity mapper. No navigation or TF publication.

Consumes the perception node's actual acquisition-time estimated camera pose.
Publish a separate experimental topic; the task manager cannot consume it as a
qualified physical-object map. Tools path must be supplied by the deployment.
"""
import argparse
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from surface_object_map import SurfaceMap, depth_component


def decode(message, color=False):
    if color:
        raw=np.frombuffer(message.data,np.uint8).reshape(message.height,message.step)
        raw=raw[:,:message.width*3].reshape(message.height,message.width,3)
        if message.encoding=='rgb8':return raw.copy()
        if message.encoding=='bgr8':return cv2.cvtColor(raw,cv2.COLOR_BGR2RGB)
        raise ValueError('RGB8/BGR8 required')
    if message.encoding not in ('32FC1','16UC1'):raise ValueError('Optical Z depth required')
    dtype=np.dtype(('>' if message.is_bigendian else '<')+('f4' if message.encoding=='32FC1' else 'u2'))
    depth=np.frombuffer(message.data,dtype).reshape(message.height,message.step//dtype.itemsize)[:,:message.width]
    return depth.astype(np.float32)*(.001 if message.encoding=='16UC1' else 1.)


class SurfaceMapper(Node):
    def __init__(self, case, output):
        super().__init__('experimental_surface_mapper',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.case=Path(case);self.output=Path(output)
        cfg=json.loads((self.case/'CASE.json').read_text())
        if cfg.get('simulation_only') is not True or int(os.environ.get('ROS_DOMAIN_ID','0'))!=cfg['ros_domain_id']:
            raise ValueError('Explicit simulation CASE/domain required')
        if self.output.exists():raise FileExistsError(self.output)
        contract=json.loads((self.case/'camera_contract.json').read_text());self.k=np.array(contract['k'])
        self.rgb={};self.depth={};self.pending=[];self.last=0.;self.store=SurfaceMap();self.errors=[];self.processed=0
        self.log=(self.case/'surface_mapper_events.jsonl').open('x')
        self.pub=self.create_publisher(String,'/semantic/objects/surface_map',10)
        self.create_subscription(Image,'/jetbot/image_raw',lambda m:self.cache(self.rgb,m),qos_profile_sensor_data)
        self.create_subscription(Image,'/jetbot/depth/image_rect_raw',lambda m:self.cache(self.depth,m),qos_profile_sensor_data)
        self.create_subscription(String,'/perception/objects_2d',self.receive,10)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def cache(self, target, message):
        stamp=round(message.header.stamp.sec+message.header.stamp.nanosec*1e-9,6)
        target[stamp]=message
        while len(target)>100:target.pop(next(iter(target)))

    def receive(self, message):
        try:
            packet=json.loads(message.data)
            if packet['stamp']<=self.last:return
            self.pending.append((packet,time.monotonic()))
            if len(self.pending)>10:
                self.pending.pop(0);raise ValueError('Mapper input queue overflow')
        except Exception as exc:self.errors.append(str(exc))

    def tick(self):
        waiting=[]
        queue=sorted(self.pending,key=lambda item:item[0]['stamp'])
        for index,(packet, received) in enumerate(queue):
            stamp=packet['stamp'];key=round(stamp,6)
            if stamp<=self.last:continue
            if key not in self.rgb or key not in self.depth:
                # Later complete frames must not overtake an earlier RGB-D pair
                # still arriving over DDS and silently advance last_stamp past it.
                if time.monotonic()-received<.8:
                    waiting.extend(queue[index:]);break
                else:self.errors.append('Missing synchronized RGB-D')
                continue
            try:
                d=packet['diagnostics']
                if (packet['frame_id']!='map' or d.get('pose_source')!='acquisition_time_estimated_tf' or
                        d.get('pose_frame_id')!='map' or d.get('pose_stamp')!=stamp or
                        self.rgb[key].header.frame_id!='jetbot/camera_optical' or
                        self.depth[key].header.frame_id!=self.rgb[key].header.frame_id):
                    raise ValueError('Exact estimated optical acquisition pose required')
                rgb=decode(self.rgb[key],True);depth=decode(self.depth[key]);patches=[]
                for detection in d['detections']:
                    if detection['class_name'] not in ('box','pallet','barrier','sign')or detection['confidence']<.65:continue
                    try:patches.append(depth_component(rgb,depth,self.k,d['T_output_camera_optical'],detection))
                    except ValueError:continue
                events=self.store.update(patches,stamp);self.last=stamp;self.processed+=1
                self.log.write(json.dumps(dict(stamp=stamp,events=events))+'\n');self.log.flush()
                objects=[dict(object_id=k,class_name=o['class_name'],observations=len(o['views']),
                    observed_surface_anchor=np.median(o['points'],axis=0).tolist())for k,o in self.store.objects.items()]
                self.pub.publish(String(data=json.dumps(dict(schema='jetbot.experimental_surface_object_map',version=1,
                    frame_id='map',stamp=stamp,objects=objects,navigation_input=False,validated_physical_identity=False))))
            except Exception as exc:self.errors.append(str(exc))
        self.pending=waiting

    def persist(self):
        self.log.close()
        self.store.save(self.output,dict(source_dataset=str(self.case),uses_robot_truth=False,uses_usd_object_labels=False,
            pose_source='per-message acquisition_time_estimated_tf',experimental_navigation_consumer=False))
        (self.output/'ROS_RESULT.json').write_text(json.dumps(dict(processed=self.processed,errors=self.errors,
            published_topics=['/semantic/objects/surface_map'],actuator_topics=[],tf_publisher=False,
            navigation_input=False),indent=2))


def main():
    p=argparse.ArgumentParser();p.add_argument('--case',required=True);p.add_argument('--output',required=True)
    args=p.parse_args(rclpy.utilities.remove_ros_args()[1:]);rclpy.init();node=SurfaceMapper(args.case,args.output)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.persist();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
