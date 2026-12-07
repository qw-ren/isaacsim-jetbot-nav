#!/usr/bin/env python3
"""Frozen Isaac-trained PPO actor -> /jetbot/policy_proposal. Never publishes cmd_vel."""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from deployment.ppo_policy_core import (EXPECTED_LIMITS, EXPECTED_MAP_SHA256, EXPECTED_CHECKPOINT_SHA256,
    goal_approach_action, load_policy, normalized_action, observation, path_target_in_chassis, point_in_chassis,
    physical_action, scan_to_sectors, validate_case_limits)


def stamp_seconds(stamp) -> float:
    return float(stamp.sec)+float(stamp.nanosec)*1e-9


class JetBotPpoPolicy(Node):
    def __init__(self):
        super().__init__("jetbot_ppo_policy")
        self.declare_parameter("checkpoint", "")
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
        self.model, self.payload = load_policy(checkpoint)
        self.checkpoint_path = checkpoint
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_msg = self.odom_msg = self.path_msg = self.clock_msg = None
        self.received_wall = {}
        self.fault = None
        self.last_fault = None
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
        if not math.isfinite(hz) or not 1 <= hz <= 20:
            raise ValueError("control_hz must be in [1,20]")
        self.timer = self.create_timer(1.0/hz, self._tick)
        self.get_logger().info(
            f"Loaded {checkpoint.name} sha256={EXPECTED_CHECKPOINT_SHA256}; "
            f"map={EXPECTED_MAP_SHA256}; publishes only {self.get_parameter('proposal_topic').value}")

    def _receive(self, name, message):
        setattr(self, f"{name}_msg", message)
        self.received_wall[name] = time.monotonic()

    def _zero(self, reason: str):
        self.fault = reason
        now_wall = time.monotonic()
        if reason != self.last_fault or now_wall-self.received_wall.get("fault_log", 0) > 5:
            self.get_logger().warning(f"PPO proposal held at zero: {reason}")
            self.last_fault = reason
            self.received_wall["fault_log"] = now_wall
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
        if not math.isfinite(wall_age) or wall_age < 0 or wall_age > max_wall:
            raise ValueError(f"{name} wall age {wall_age:.3f}s exceeds {max_wall:.3f}s")
        if name != "clock" and (not math.isfinite(sim_age) or sim_age < -.025 or sim_age > max_sim):
            raise ValueError(f"{name} simulation age {sim_age:.3f}s exceeds {max_sim:.3f}s")

    def _tick(self):
        try:
            self._check_fresh("clock", self.clock_msg, .5, .5)
            self._check_fresh("scan", self.scan_msg, .8, .30)
            self._check_fresh("odom", self.odom_msg, .5, .30)
            self._check_fresh("path", self.path_msg, 2.0, 2.0)
            if not self.path_msg.header.frame_id or not self.odom_msg.child_frame_id:
                raise ValueError("path/odom frame_id is empty")
            transform = self.tf_buffer.lookup_transform(
                "chassis", self.path_msg.header.frame_id,
                Time.from_msg(self.odom_msg.header.stamp), timeout=Duration(seconds=.04))
            tr, rot = transform.transform.translation, transform.transform.rotation
            map_to_chassis = (tr.x, tr.y, rot.x, rot.y, rot.z, rot.w)
            local_points = [(pose.pose.position.x, pose.pose.position.y) for pose in self.path_msg.poses]
            target, remaining = path_target_in_chassis(local_points,
                map_to_chassis)
            goal = point_in_chassis(local_points[-1], map_to_chassis)
            normalized, coverage = scan_to_sectors(self.scan_msg.ranges,
                self.scan_msg.angle_min, self.scan_msg.angle_increment,
                self.scan_msg.range_min, self.scan_msg.range_max)
            # The training observations used complete ideal scans. Missing/invalid sectors
            # are out of distribution, so do not reinterpret them as free space.
            if not np_all_one(coverage):
                raise ValueError("scan has unknown sectors; checkpoint was trained on complete scans")
            velocity = (self.odom_msg.twist.twist.linear.x, self.odom_msg.twist.twist.angular.z)
            obs = observation(normalized, coverage, target, velocity)
            # Match the training adapter's action conversion. The real CASE-specific
            # wheel coupling and limits are still enforced by the downstream velocity gate.
            goal_action = goal_approach_action(obs, goal, remaining, EXPECTED_LIMITS,
                                               float(self.payload.get("goal_tolerance_m", .05)))
            action = goal_action if goal_action is not None else normalized_action(self.model, obs)
            linear, angular = physical_action(action, EXPECTED_LIMITS)
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "chassis"
            msg.twist.linear.x = float(linear)
            msg.twist.angular.z = float(angular)
            self.publisher.publish(msg)
            self.fault = None
        except Exception as exc:
            self._zero(str(exc))

    def stop(self):
        self._zero("node shutdown")


def np_all_one(values) -> bool:
    return len(values) == 72 and all(float(v) >= 1.0-1e-6 for v in values)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JetBotPpoPolicy()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
