"""scan_mask (CONTRACT 2.8): /scan -> /scan_filtered with the robot's own body sectors removed.

Param `sectors_deg`: flat list [start0, end0, start1, end1, ...] in the `laser` frame, degrees, CCW, may wrap
through +-180. `margin_deg` widens each sector. `mask_mode`: nan (masked beams = NaN) | crop (publish only the
largest contiguous clear arc; an interior notch is filled with `notch_value`: nan or below_min).
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def in_sector(a_deg, s, e):
    """True if angle a (deg) lies in the CCW sector from s to e (deg), wrapping allowed."""
    a = (a_deg - s) % 360.0
    return a <= (e - s) % 360.0


def build_mask(n, angle_min, inc, sectors, margin):
    out = []
    for i in range(n):
        a = math.degrees(angle_min + i * inc)
        out.append(any(in_sector(a, s - margin, e + margin) for s, e in sectors))
    return out


def largest_clear_arc(mask):
    """Indices (start, length) of the largest circular run of False in mask."""
    n = len(mask)
    if not any(mask):
        return 0, n
    best = (0, 0)
    start = next(i for i in range(n) if mask[i])   # begin scanning just after a blocked beam
    run_s, run_l = None, 0
    for k in range(1, n + 1):
        i = (start + k) % n
        if not mask[i]:
            if run_s is None:
                run_s, run_l = i, 0
            run_l += 1
            if run_l > best[1]:
                best = (run_s, run_l)
        else:
            run_s, run_l = None, 0
    return best


class ScanMask(Node):
    def __init__(self):
        super().__init__('scan_mask')
        # defaults: cad/out/base_report.json merged blocked intervals [[-128.3,-107.3],[-90.2,-38.7]] deg from CAD
        # +X, converted to the laser frame (x forward = CAD +Y): ros = cad - 90.
        self.sectors_flat = list(self.declare_parameter('sectors_deg', [141.7, 162.7, 179.8, -128.7]).value)
        self.margin = float(self.declare_parameter('margin_deg', 2.0).value)
        self.mode = self.declare_parameter('mask_mode', 'nan').value
        self.notch = self.declare_parameter('notch_value', 'nan').value
        self.sectors = [(self.sectors_flat[i], self.sectors_flat[i + 1]) for i in range(0, len(self.sectors_flat), 2)]
        self.cache_key = None
        self.mask = []
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.create_subscription(LaserScan, '/scan', self.cb, rclpy.qos.qos_profile_sensor_data)
        self.get_logger().info('scan_mask mode=%s sectors=%s margin=%.1f' % (self.mode, self.sectors, self.margin))

    def cb(self, msg):
        n = len(msg.ranges)
        key = (n, msg.angle_min, msg.angle_increment)
        if key != self.cache_key:
            self.cache_key = key
            self.mask = build_mask(n, msg.angle_min, msg.angle_increment, self.sectors, self.margin)
            self.arc = largest_clear_arc(self.mask)
        out = LaserScan()
        out.header = msg.header
        out.time_increment, out.scan_time = msg.time_increment, msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.angle_increment = msg.angle_increment
        if self.mode == 'crop':
            s, length = self.arc
            idx = [(s + k) % n for k in range(length)]
            out.angle_min = msg.angle_min + s * msg.angle_increment
            out.angle_max = out.angle_min + (length - 1) * msg.angle_increment
            fill = float('nan') if self.notch == 'nan' else max(0.0, msg.range_min * 0.5)
            out.ranges = [fill if self.mask[i] else msg.ranges[i] for i in idx]
            if msg.intensities:
                out.intensities = [msg.intensities[i] for i in idx]
        else:
            out.angle_min, out.angle_max = msg.angle_min, msg.angle_max
            out.ranges = [float('nan') if m else r for m, r in zip(self.mask, msg.ranges)]
            out.intensities = list(msg.intensities)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanMask()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
