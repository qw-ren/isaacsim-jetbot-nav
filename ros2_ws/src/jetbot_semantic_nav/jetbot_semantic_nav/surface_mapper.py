"""RGB-D surface region mapper. No velocity or TF publication.

Consumes the perception node's actual acquisition-time estimated camera pose.
Default output is experimental. Explicit surface_region CASEs publish measured
semantic regions for the existing task manager; individual-box identity is not
claimed. Tools path must be supplied by the deployment.
"""
import argparse
import hashlib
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
        self.semantic=cfg.get('navigation',{}).get('semantic',cfg.get('navigation',{}).get('surface_mapping',{}))
        self.region_mode=self.semantic.get('map_backend')=='surface_region'
        self.persistent=self.region_mode and self.semantic.get('persistent_regions',False)
        self.max_observation_hz=float(self.semantic.get('max_observation_hz',10.))
        if not 0<self.max_observation_hz<=10:raise ValueError('Invalid mapping update rate')
        self.last_queued_stamp=None;self.throttled_frames=0
        self.loaded_from=self.semantic.get('load_region_map')
        if self.persistent:
            actual=hashlib.sha256((self.case/'map/map.pgm').read_bytes()).hexdigest()
            if actual!=self.semantic['world_to_map']['planning_map_sha256']:
                raise ValueError('Active planning image differs from region map binding')
        if self.loaded_from:
            if not self.persistent:raise ValueError('Reload requires persistent region mode')
            self.store=SurfaceMap.load_bound(self.loaded_from,self.semantic['world_to_map'],self.case.name)
        else:self.store.session_id=self.case.name
        self.topic=self.semantic['topics']['objects'] if self.region_mode else '/semantic/objects/surface_map'
        self.pub=self.create_publisher(String,self.topic,10)
        self.create_subscription(Image,'/jetbot/image_raw',lambda m:self.cache(self.rgb,m),qos_profile_sensor_data)
        self.create_subscription(Image,'/jetbot/depth/image_rect_raw',lambda m:self.cache(self.depth,m),qos_profile_sensor_data)
        self.create_subscription(String,'/perception/objects_2d',self.receive,10)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        if self.persistent:self.create_timer(.5,self.publish_stored,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def cache(self, target, message):
        stamp=round(message.header.stamp.sec+message.header.stamp.nanosec*1e-9,6)
        target[stamp]=message
        while len(target)>100:target.pop(next(iter(target)))

    def receive(self, message):
        if self.semantic.get('mapping_updates_enabled',True)is False:return
        try:
            packet=json.loads(message.data)
            if packet['stamp']<=self.last:return
            if self.last_queued_stamp is not None and packet['stamp']-self.last_queued_stamp<1./self.max_observation_hz:
                self.throttled_frames+=1;return
            self.last_queued_stamp=packet['stamp']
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
                packet_out=dict(schema='jetbot.experimental_surface_object_map',version=1,
                    frame_id='map',stamp=stamp,objects=objects,navigation_input=False,validated_physical_identity=False)
                if self.region_mode:
                    packet_out.update(schema='jetbot.visual_object_map',source='vision',navigation_input=True,
                        identity_scope='semantic_region',objects=self.store.navigation_rows(stamp,
                        max_age=self.semantic['object_ttl_s'],persistent=self.persistent),
                        map_binding=self.semantic['world_to_map'])
                self.pub.publish(String(data=json.dumps(packet_out)))
            except Exception as exc:self.errors.append(str(exc))
        self.pending=waiting

    def publish_stored(self):
        now=self.get_clock().now().nanoseconds*1e-9
        if now<=0:return
        self.pub.publish(String(data=json.dumps(dict(schema='jetbot.visual_object_map',version=1,
            frame_id='map',source='vision',stamp=now,identity_scope='semantic_region',
            map_binding=self.semantic['world_to_map'],navigation_input=True,
            objects=self.store.navigation_rows(now,persistent=True)))))

    def persist(self):
        self.log.close()
        self.store.save(self.output,dict(source_dataset=str(self.case),uses_robot_truth=False,uses_usd_object_labels=False,
            pose_source='per-message acquisition_time_estimated_tf',experimental_navigation_consumer=False,
            map_binding=self.semantic.get('world_to_map'),session_id=self.case.name,loaded_from=self.loaded_from))
        if self.region_mode:
            (self.output/'NAVIGATION_REGIONS.json').write_text(json.dumps(dict(
                schema='jetbot.visual_object_map',version=1,source='vision',frame_id='map',
                stamp=self.last,identity_scope='semantic_region',
                world_to_map=self.semantic['world_to_map'],
                objects=self.store.navigation_rows(self.last,persistent=self.persistent)),indent=2))
        (self.output/'ROS_RESULT.json').write_text(json.dumps(dict(processed=self.processed,errors=self.errors,
            published_topics=[self.topic],actuator_topics=[],tf_publisher=False,
            navigation_input=self.region_mode,persistent_regions=self.persistent,loaded_from=self.loaded_from,
            max_observation_hz=self.max_observation_hz,throttled_frames=self.throttled_frames),indent=2))


def main():
    p=argparse.ArgumentParser();p.add_argument('--case',required=True);p.add_argument('--output',required=True)
    args=p.parse_args(rclpy.utilities.remove_ros_args()[1:]);rclpy.init();node=SurfaceMapper(args.case,args.output)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.persist();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
