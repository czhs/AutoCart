"""mono_rectify: /head_camera/image_raw + camera_info -> /head_camera/image_rect (mono8). Needed only for
tag backend:=apriltag_ros (image_proc is not in the dev env); the default opencv tag backend uses the raw image."""
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from ._main import run
from .rosutil import image_to_numpy, to_gray


class MonoRectify(Node):
    def __init__(self):
        super().__init__('mono_rectify')
        import cv2
        self.cv2 = cv2
        self.maps = None
        self.key = None
        self.info = None
        self.pub = self.create_publisher(Image, '/head_camera/image_rect', qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/head_camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/head_camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        if self.info is None:
            return
        cv2, i = self.cv2, self.info
        key = (msg.width, msg.height, tuple(i.k), tuple(i.d))
        if key != self.key:
            K = np.array(i.k).reshape(3, 3)
            P = np.array(i.p).reshape(3, 4)[:, :3]
            self.maps = cv2.initUndistortRectifyMap(K, np.array(i.d), np.array(i.r).reshape(3, 3), P,
                                                    (msg.width, msg.height), cv2.CV_16SC2)
            self.key = key
        g = cv2.remap(to_gray(image_to_numpy(msg)), self.maps[0], self.maps[1], cv2.INTER_LINEAR)
        out = Image()
        out.header, out.height, out.width, out.encoding, out.step = msg.header, g.shape[0], g.shape[1], 'mono8', g.shape[1]
        out.data = g.tobytes()
        self.pub.publish(out)


def main(args=None):
    run(MonoRectify, args)
