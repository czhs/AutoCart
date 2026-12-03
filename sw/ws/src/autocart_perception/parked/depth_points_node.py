"""depth_points (OPTIONAL): depth image + camera_info -> PointCloud2 for the Nav2 voxel layer
(/head_camera/depth/points). For the optional iPhone (Record3D) or Go1-stereo depth upgrade; depth_image_proc is not in
the dev env. Accepts 32FC1 (m) or 16UC1 (mm)."""
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from ._main import run
from .core import depth_to_points
from .rosutil import image_to_numpy


class DepthPoints(Node):
    def __init__(self):
        super().__init__('depth_points')
        dp = self.declare_parameter
        self.stride = int(dp('stride', 4).value)
        self.min_r = float(dp('min_range', 0.2).value)
        self.max_r = float(dp('max_range', 3.0).value)
        self.K = None
        self.pub = self.create_publisher(PointCloud2, dp('points_topic', '/head_camera/depth/points').value, 5)
        self.create_subscription(CameraInfo, dp('camera_info_topic', '/head_camera/depth/camera_info').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, dp('depth_topic', '/head_camera/depth/image_raw').value, self.on_depth,
                                 qos_profile_sensor_data)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def on_depth(self, msg):
        if self.K is None:
            return
        d = image_to_numpy(msg)
        scale = 0.001 if d.dtype == np.uint16 else 1.0
        pts = depth_to_points(d.astype(np.float32), self.K, self.stride, self.min_r, self.max_r, scale)
        pc = PointCloud2()
        pc.header = msg.header
        pc.height, pc.width = 1, len(pts)
        pc.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                     for i, n in enumerate('xyz')]
        pc.is_bigendian, pc.point_step, pc.row_step, pc.is_dense = False, 12, 12 * len(pts), True
        pc.data = pts.tobytes()
        self.pub.publish(pc)


def main(args=None):
    run(DepthPoints, args)
