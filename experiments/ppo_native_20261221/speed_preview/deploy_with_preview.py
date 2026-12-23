#!/usr/bin/env python3
"""V6 experimental simulation PPO candidate -> /jetbot/policy_proposal. Never publishes cmd_vel."""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/"deployment"/"rl"))
from speed_preview import preview
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from deployment.policy_transport import PolicyHold
from deployment.native_scan_contract import scan_fault
from deployment.visibility import Visibility
from deployment.terminal import Terminal
from deployment.v6 import (History, infer, load_candidate, command, pose_from_tf,
                           goal_yaw, CONTRACT_ID)
from deployment.ppo_policy_core import EXPECTED_MAP_SHA256, validate_case_limits

def stamp_seconds(stamp) -> float:
    return float(stamp.sec)+float(stamp.nanosec)*1e-9


class JetBotPpoPolicy(Node):
    def __init__(self):
        super().__init__("jetbot_ppo_policy")
        self.declare_parameter("checkpoint", "")
        self.declare_parameter("candidate_sha256", "")
        self.declare_parameter("case_path", "")
        self.declare_parameter("scan_topic", "/jetbot/scan")
        self.declare_parameter("odom_topic", "/jetbot/odom")
        self.declare_parameter("path_topic", "/plan")
        self.declare_parameter("clock_topic", "/clock")
        self.declare_parameter("proposal_topic", "/jetbot/policy_proposal")
        self.declare_parameter("control_hz", 5.0)
        checkpoint = Path(self.get_parameter("checkpoint").value).expanduser()
        case_path = Path(self.get_parameter("case_path").value).expanduser()
        if not checkpoint.is_file():
            raise FileNotFoundError(f"checkpoint not found: {checkpoint}")
        if not case_path.is_file():
            raise FileNotFoundError(f"CASE.json not found: {case_path}")
        self.case_path = case_path
        self.case = json.loads(case_path.read_text(encoding="utf-8"))
        if "ros_domain_id" in self.case:
            active_domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
            if active_domain != int(self.case["ros_domain_id"]):
                raise ValueError(f"ROS_DOMAIN_ID={active_domain} differs from CASE={self.case['ros_domain_id']}")
        if self.case.get("simulation_only") is not True:
            raise ValueError("PPO deployment is simulation-only")
        extension = self.case.get("navigation", {}).get("extensions", {})
        if extension.get("command_mux") is not True or extension.get("control_source") != "ppo":
            raise ValueError("CASE must enable command_mux and freeze control_source=ppo")
        self.limits = self.case.get("motion_limits", {})
        validate_case_limits(self.limits)
        self.checkpoint_sha256 = str(self.get_parameter("candidate_sha256").value)
        self.model, self.payload = load_candidate(checkpoint, self.checkpoint_sha256,deployment=True)
        self.checkpoint_path = checkpoint
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_msg = self.odom_msg = self.path_msg = self.clock_msg = None
        self.received_wall = {}
        self.fault = None
        self.last_fault = None
        self.hold = PolicyHold()
        self.history = History()
        self.terminal=Terminal()
        self.visibility=Visibility()
        if self.get_parameter("proposal_topic").value != "/jetbot/policy_proposal":
            raise ValueError("V6 requires the gated proposal topic")
        self.inferences = self.proposals = 0
        self.last_status_wall = 0.
        qos = 10
        self.create_subscription(LaserScan, self.get_parameter("scan_topic").value,
                                 lambda m: self._receive("scan", m), qos)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value,
                                 lambda m: self._receive("odom", m), qos)
        self.create_subscription(PathMsg, self.get_parameter("path_topic").value,
                                 lambda m: self._receive("path", m), qos)
        self.create_subscription(Clock, self.get_parameter("clock_topic").value,
                                 lambda m: self._receive("clock", m), qos)
        self.publisher = self.create_publisher(TwistStamped,
                                                self.get_parameter("proposal_topic").value, 10)
        hz = float(self.get_parameter("control_hz").value)
        if not math.isfinite(hz) or abs(hz-5.0)>1e-9:
            raise ValueError("Frozen policy requires 5 Hz in simulation time")
        # Check liveness and transmit at 20 wall Hz; infer only every 0.2 sim seconds.
        self.timer = self.create_timer(.05, self._tick,
                                      clock=RclClock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"Loaded {checkpoint.name} sha256={self.checkpoint_sha256}; contract={CONTRACT_ID}; "
            f"map={EXPECTED_MAP_SHA256}; publishes only {self.get_parameter('proposal_topic').value}")

    def _receive(self, name, message):
        setattr(self, f"{name}_msg", message)
        self.received_wall[name] = time.monotonic()

    def _zero(self, reason: str):
        self.fault = reason
        self.hold.invalidate()
        self.history=History()
        self.terminal=Terminal()
        self.visibility=Visibility()
        now_wall = time.monotonic()
        if reason != self.last_fault or now_wall-self.received_wall.get("fault_log", 0) > 5:
            self.get_logger().warning(f"PPO proposal held at zero: {reason}")
            self.last_fault = reason
            self.received_wall["fault_log"] = now_wall
        # A zero-stamped startup packet would poison the mux lease before /clock
        # discovery. With no valid clock there is no proposal to renew.
        if self.clock_msg is None or self.get_clock().now().nanoseconds<=0:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "chassis"
        # Explicit physical zero. A normalized action of [0,0] would move forward.
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = 0.0
        self.publisher.publish(msg)

    def _check_fresh(self, name, msg, max_wall, max_sim):
        if msg is None or name not in self.received_wall:
            raise ValueError(f"waiting for {name}")
        wall_age = time.monotonic()-self.received_wall[name]
        now_sim = self.get_clock().now().nanoseconds*1e-9
        if name == "clock":
            clock_sec = stamp_seconds(msg.clock)
            if not math.isfinite(clock_sec) or clock_sec <= 0 or abs(now_sim-clock_sec) > .1:
                raise ValueError("/clock is invalid or differs from node simulation time")
            sim_age = 0.0
        else:
            sim_age = now_sim-stamp_seconds(msg.header.stamp)
        if not math.isfinite(wall_age) or wall_age < 0 or (max_wall is not None and wall_age > max_wall):
            raise ValueError(f"{name} wall age {wall_age:.3f}s exceeds {max_wall:.3f}s")
        if name != "clock" and (not math.isfinite(sim_age) or sim_age < -.025 or sim_age > max_sim):
            raise ValueError(f"{name} simulation age {sim_age:.3f}s exceeds {max_sim:.3f}s")

    def _tick(self):
        try:
            now_sim=self.get_clock().now().nanoseconds*1e-9
            now_wall=time.monotonic()
            self.hold.observe_clock(now_sim,now_wall)
            self._check_fresh("clock", self.clock_msg, .5, .5)
            self._check_fresh("scan", self.scan_msg, .8, .30)
            self._check_fresh("odom", self.odom_msg, .5, .30)
            # A global path is geometry, not a wall-rate sensor. Keep its original
            # two-sim-second lifetime; clock/sensor wall watchdogs still apply.
            self._check_fresh("path", self.path_msg, None, 2.0)
            if not self.path_msg.header.frame_id or self.odom_msg.child_frame_id != "chassis":
                raise ValueError("path frame is empty or odom child is not chassis")
            if len(self.path_msg.poses)<2:
                raise ValueError("path has fewer than two poses")
            if self.scan_msg.header.frame_id != "chassis":
                raise ValueError("scan frame must be chassis")
            # Recheck raw partial scan and radial stop every heartbeat.
            input_fault = scan_fault(self.scan_msg.ranges, self.scan_msg.angle_min,
                self.scan_msg.angle_increment, self.scan_msg.range_min, self.scan_msg.range_max)
            if input_fault:
                raise ValueError(input_fault)
            if self.hold.due(now_sim):
                transform = self.tf_buffer.lookup_transform(
                    "chassis", self.path_msg.header.frame_id,
                    Time.from_msg(self.odom_msg.header.stamp), timeout=Duration(seconds=.04))
                tr, rot = transform.transform.translation, transform.transform.rotation
                map_to_chassis = (tr.x, tr.y, rot.x, rot.y, rot.z, rot.w)
                local_points = [(pose.pose.position.x, pose.pose.position.y) for pose in self.path_msg.poses]
                if self.path_msg.header.frame_id != "map":
                    raise ValueError("CASE goals require map frame")
                pose=pose_from_tf(map_to_chassis)
                yaw=goal_yaw(local_points,self.case["navigation"]["goals"])
                tw=self.odom_msg.twist.twist
                geometry={k:getattr(self.scan_msg,k) for k in
                          ("angle_min","angle_increment","range_min","range_max")}
                obs=self.history.encode(self.scan_msg.ranges,geometry,local_points,pose,
                                        (tw.linear.x,tw.angular.z),yaw,now_sim)
                terminal=self.terminal.decide(self.history,obs,local_points,pose,yaw)
                linear,angular=command(infer(self.model,obs)) if terminal is None else terminal
                linear,angular=self.visibility.limit(obs,self.history.points,pose,now_sim,linear,angular)
                self.history.action=(linear,angular)
                self.hold.store((linear,angular),now_sim,now_wall)
                self.inferences+=1
            value,computed_sim=self.hold.output(now_sim,now_wall)
            raw_value=value
            value,self.preview_meta=preview(self.scan_msg.ranges,self.scan_msg.angle_min,
                self.scan_msg.angle_increment,self.scan_msg.range_min,self.scan_msg.range_max,*value)
            self.history.action=value
            if self.preview_meta['reduced']:
                with (self.case_path.parent/'PPO_SPEED_PREVIEW.jsonl').open('a') as log:
                    log.write(json.dumps(dict(sim=now_sim,computation_stamp=computed_sim,
                        scan_stamp=stamp_seconds(self.scan_msg.header.stamp),raw=raw_value,
                        output=value,**self.preview_meta))+'\n')
            msg=TwistStamped()
            # Repeated transport does NOT give an old computation a new timestamp.
            msg.header.stamp=Time(seconds=computed_sim).to_msg()
            msg.header.frame_id="chassis"
            msg.twist.linear.x,msg.twist.angular.z=value
            self.publisher.publish(msg)
            self.proposals+=1
            self.fault=None
        except Exception as exc:
            self._zero(str(exc))
        self._status()

    def _status(self):
        wall=time.monotonic()
        if wall-self.last_status_wall<.5:return
        self.last_status_wall=wall
        # Status belongs to the CASE directory, never the checkpoint tree.
        target=self.case_path.parent/'PPO_NATIVE_CANDIDATE_STATUS.json'
        row=dict(speed_preview=getattr(self,'preview_meta',None),visibility=self.visibility.mode,controller=self.terminal.mode,fault=self.fault,inferences=self.inferences,proposals=self.proposals,
                 computation_stamp=self.hold.computed_sim,heartbeat_wall_hz=20.,
                 inference_sim_hz=5.,path_max_age_sim_s=2.,wall=wall,
                 checkpoint_sha256=self.checkpoint_sha256,contract_id=CONTRACT_ID,experimental_simulation_candidate=True)
        temporary=target.with_suffix('.tmp')
        temporary.write_text(json.dumps(row,indent=2))
        temporary.replace(target)

    def stop(self):
        self._zero("node shutdown")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JetBotPpoPolicy()
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.context.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
