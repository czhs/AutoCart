"""scan_stub (BENCH ONLY, never on the robot): ray-casts a rectangular room with box obstacles from the odom pose of
`laser` and publishes /scan (frame laser, 10 Hz, 360 beams, C1-like limits) so slam_toolbox and Nav2 can be exercised
with fake_esp32 before the MuJoCo simulator exists. Node name `lidar` to match the hardware node name."""
import math

import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from ._main import run
from .core import raycast_room
from .rosutil import lookup_T


class ScanStub(Node):
    def __init__(self):
        super().__init__('lidar')
        dp = self.declare_parameter
        self.room = list(dp('room', [-2.0, 6.0, -2.5, 2.5]).value)
        flat = list(dp('boxes', [1.5, 1.9, 0.8, 2.5, 3.0, 3.4, -2.5, -0.6, 4.2, 4.6, 0.3, 1.0]).value)
        self.boxes = [flat[i:i + 4] for i in range(0, len(flat) - 3, 4)]
        self.n = int(dp('beams', 360).value)
        self.world = dp('world_frame', 'odom').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(0.1, self.tick)

    def tick(self):
        T = lookup_T(self.tf_buffer, self.world, 'laser')
        if T is None:
            return
        R = T[:3, :3]
        yaw = math.atan2(R[1, 0], R[0, 0])
        r = raycast_room(T[0, 3], T[1, 3], yaw, self.n, self.room, self.boxes)
        r = np.where(r > 12.0, np.inf, r)
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'laser'
        m.angle_min = -math.pi
        m.angle_increment = 2 * math.pi / self.n
        m.angle_max = m.angle_min + (self.n - 1) * m.angle_increment
        m.scan_time, m.time_increment = 0.1, 0.1 / self.n
        m.range_min, m.range_max = 0.05, 12.0
        m.ranges = [float(v) for v in r]
        self.pub.publish(m)




def main(args=None):
    run(ScanStub, args)
