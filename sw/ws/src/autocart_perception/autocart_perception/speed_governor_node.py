"""speed_governor: tip-over crawl (and optional people zones) -> /speed_limit (nav2_msgs/SpeedLimit, absolute m/s).

Inputs:
  /joint_states       lift_joint > lift_crawl_z (0.45 m) or arm_joint > 0.02 m -> crawl at lift_crawl_v (0.10 m/s)
                      (integration_report: <= 0.1 g above 0.45 m). The mission should not send nav goals at all unless
                      stowed and low (change request); this is the second layer.
  /perception/people  geometry_msgs/PoseArray (optional; no detector in the demo baseline - the YOLO hook is parked):
                      <= 1.0 m -> 0.10 m/s, <= 2.0 m -> 0.20 m/s, held 2 s.
Publishes /speed_limit at 5 Hz only WHILE a limit is active, plus one 'no limit' (0.0, Nav2 convention) message when it
clears, so it does not overwrite other publishers of /speed_limit in between. /perception/speed_zone (String) says why.
"""
import json

import numpy as np
from geometry_msgs.msg import PoseArray
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ._main import run
from .core import NO_LIMIT, SpeedGovernor
from .rosutil import lookup_T


class SpeedGovernorNode(Node):
    def __init__(self):
        super().__init__('speed_governor')
        dp = self.declare_parameter
        dists = list(dp('people_zone_dist', [1.0, 2.0]).value)
        speeds = list(dp('people_zone_speed', [0.10, 0.20]).value)
        self.gov = SpeedGovernor(people_zones=list(zip(dists, speeds)), hold_s=float(dp('hold_s', 2.0).value),
                                 lift_crawl_z=float(dp('lift_crawl_z', 0.45).value),
                                 lift_crawl_v=float(dp('lift_crawl_v', 0.10).value),
                                 arm_crawl_reach=float(dp('arm_crawl_reach', 0.02).value),
                                 corridor_slow=float(dp('corridor_slow', 1.5).value),
                                 corridor_hold=float(dp('corridor_hold', 0.6).value),
                                 corridor_slow_v=float(dp('corridor_slow_v', 0.14).value))
        self.corridor_args = dict(laser_xy=tuple(dp('laser_xy', [0.234, 0.0]).value),
                                  front_x=float(dp('corridor_front_x', 0.245).value),
                                  half_width=float(dp('corridor_half_width', 0.25).value))
        self.create_subscription(LaserScan, dp('scan_topic', '/scan_filtered').value, self.on_scan,
                                 qos_profile_sensor_data)
        self.base = dp('base_frame', 'base_footprint').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.pub_zone = self.create_publisher(String, '/perception/speed_zone', 10)
        self.create_subscription(PoseArray, '/perception/people', self.on_people, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.last = None
        self.create_timer(0.2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_people(self, msg):
        T = np.eye(4) if msg.header.frame_id in ('', self.base) else lookup_T(self.tf_buffer, self.base,
                                                                              msg.header.frame_id)
        if T is None:
            return
        d = []
        for p in msg.poses:
            v = T @ np.array([p.position.x, p.position.y, p.position.z, 1.0])
            d.append(float(np.hypot(v[0], v[1])))
        self.gov.add_people(self.now(), d)

    def on_scan(self, m):
        from .core import corridor_distance
        self.gov.add_corridor(self.now(), corridor_distance(m.ranges, m.angle_min, m.angle_increment,
                                                            range_min=m.range_min, range_max=m.range_max,
                                                            **self.corridor_args))

    def on_joints(self, msg):
        if 'lift_joint' in msg.name:
            self.gov.set_lift(msg.position[msg.name.index('lift_joint')])
        if 'arm_joint' in msg.name:
            self.gov.set_arm(msg.position[msg.name.index('arm_joint')])

    def tick(self):
        lim, why = self.gov.compute(self.now())
        changed = (lim, tuple(why)) != self.last
        if lim != NO_LIMIT or changed:
            m = SpeedLimit()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.base
            m.percentage = False
            m.speed_limit = float(lim)
            self.pub.publish(m)
        if changed:
            self.last = (lim, tuple(why))
            self.pub_zone.publish(String(data=json.dumps({'speed_limit': lim if lim != NO_LIMIT else None,
                                                          'reasons': why})))
            self.get_logger().info('speed limit: %s %s' % ('none' if lim == NO_LIMIT else '%.2f m/s' % lim, why))


def main(args=None):
    run(SpeedGovernorNode, args)
