"""tof_align: final grasp alignment from the gripper VL53L5CX (8x8 zones, /gripper/tof/depth, 32FC1 m, NaN invalid).

Publishes
  /perception/grasp_align       geometry_msgs/PoseStamped in gripper_tcp: position = target-face centroid relative to
                                the TCP (x = distance still to travel, y = left, z = up), orientation = face normal
                                (yaw/pitch, 0 = square to the gripper). Only published when valid.
  /perception/grasp_align_info  std_msgs/String JSON: valid, n_valid, n_near, range, forward, lateral, vertical, yaw,
                                pitch, aligned (|lateral|, |vertical| <= tol_xy and |yaw| <= tol_yaw), in_grasp_range.
The grasp app closes the loop: lateral -> base creep / head, vertical -> lift, forward -> arm reach.
Params flip_x / flip_y: set on day 2 by holding a card at the left/top of the sensor (zone order of the mounting).
"""
import json
import math

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ._main import run
from .core import quat_from_matrix, rpy_matrix, tof_align
from .rosutil import image_to_numpy


class TofAlign(Node):
    def __init__(self):
        super().__init__('tof_align')
        dp = self.declare_parameter
        self.fov = float(dp('fov_deg', 45.0).value)
        self.band = float(dp('near_band', 0.03).value)
        self.min_zones = int(dp('min_zones', 3).value)
        self.flip_x = bool(dp('flip_x', False).value)
        self.flip_y = bool(dp('flip_y', False).value)
        self.sensor_to_tcp = float(dp('sensor_to_tcp', 0.040).value)
        self.tol_xy = float(dp('tol_xy', 0.006).value)
        self.tol_yaw = float(dp('tol_yaw', math.radians(8.0)).value)
        self.grasp_range = list(dp('grasp_range', [-0.010, 0.030]).value)   # forward window to close the fingers
        self.frame = dp('tcp_frame', 'gripper_tcp').value
        self.pub = self.create_publisher(PoseStamped, '/perception/grasp_align', 10)
        self.pub_info = self.create_publisher(String, '/perception/grasp_align_info', 10)
        self.create_subscription(Image, dp('depth_topic', '/gripper/tof/depth').value, self.cb,
                                 qos_profile_sensor_data)

    def cb(self, msg):
        try:
            d = image_to_numpy(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        r = tof_align(d, self.fov, self.band, self.min_zones, self.flip_x, self.flip_y, self.sensor_to_tcp)
        if r['valid']:
            r['aligned'] = (abs(r['lateral']) <= self.tol_xy and abs(r['vertical']) <= self.tol_xy
                            and abs(r['yaw']) <= self.tol_yaw)
            r['in_grasp_range'] = self.grasp_range[0] <= r['forward'] <= self.grasp_range[1]
            p = PoseStamped()
            p.header.stamp, p.header.frame_id = msg.header.stamp, self.frame
            p.pose.position.x, p.pose.position.y, p.pose.position.z = r['forward'], r['lateral'], r['vertical']
            # optical yaw (+x right for +z) -> tcp yaw about z (left +): face normal rotation
            q = quat_from_matrix(rpy_matrix(0.0, r['pitch'], -r['yaw']))
            p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = q
            self.pub.publish(p)
        self.pub_info.publish(String(data=json.dumps(r)))


def main(args=None):
    run(TofAlign, args)
