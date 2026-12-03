"""yolo_hook (OPTIONAL): object / person detection on the head camera.

Backends (param `backend`): `ultralytics` (pip install ultralytics; model e.g. yolov8n.pt, GPU if available) or `onnx`
(OpenCV DNN on a YOLOv8 ONNX export, CPU, no extra pip). If the backend cannot be loaded the node logs ONE warning and
stays idle: nothing else in the stack depends on it.
Publishes
  /perception/detections  std_msgs/String JSON {stamp, frame, w, h, detections: [{cls, name, conf, bbox[u0 v0 u1 v1]}]}
                          (vision_msgs is not in the dev env; see change request)
  /perception/people      geometry_msgs/PoseArray in base_footprint: one pose per person (pinhole range from the box
                          height, person_height 1.7 m) -> speed_governor speed zones (replaces the removed AMG8833)
"""
import json

import numpy as np
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ._main import run
from .core import person_ray_point
from .rosutil import image_to_numpy, lookup_T

COCO_PERSON = 0


class _Ultra:
    def __init__(self, model, conf, device):
        from ultralytics import YOLO
        self.m = YOLO(model)
        self.conf, self.device = conf, device
        self.names = self.m.names

    def __call__(self, bgr):
        r = self.m.predict(bgr, conf=self.conf, verbose=False, device=self.device or None)[0]
        b = r.boxes
        return [(int(c), float(p), [float(v) for v in xy]) for c, p, xy in
                zip(b.cls.cpu().numpy(), b.conf.cpu().numpy(), b.xyxy.cpu().numpy())]


class _Onnx:
    """YOLOv8 ONNX (1x84x8400 output) via cv2.dnn."""

    def __init__(self, model, conf, size=640):
        import cv2
        self.cv2, self.conf, self.size = cv2, conf, size
        self.net = cv2.dnn.readNetFromONNX(model)
        self.names = {COCO_PERSON: 'person'}

    def __call__(self, bgr):
        cv2 = self.cv2
        h, w = bgr.shape[:2]
        blob = cv2.dnn.blobFromImage(bgr, 1 / 255.0, (self.size, self.size), swapRB=True)
        self.net.setInput(blob)
        out = self.net.forward()[0].T                      # 8400 x 84
        scores = out[:, 4:]
        cls = scores.argmax(1)
        conf = scores.max(1)
        keep = conf >= self.conf
        boxes, cls, conf = out[keep, :4], cls[keep], conf[keep]
        sx, sy = w / self.size, h / self.size
        xyxy = np.c_[(boxes[:, 0] - boxes[:, 2] / 2) * sx, (boxes[:, 1] - boxes[:, 3] / 2) * sy,
                     (boxes[:, 0] + boxes[:, 2] / 2) * sx, (boxes[:, 1] + boxes[:, 3] / 2) * sy]
        idx = cv2.dnn.NMSBoxes([[float(a), float(b), float(c - a), float(d - b)] for a, b, c, d in xyxy],
                               conf.tolist(), self.conf, 0.45)
        return [(int(cls[i]), float(conf[i]), [float(v) for v in xyxy[i]]) for i in np.array(idx).flatten()]


class YoloHook(Node):
    def __init__(self):
        super().__init__('yolo_hook')
        dp = self.declare_parameter
        self.backend_name = dp('backend', 'ultralytics').value
        self.model = dp('model', 'yolov8n.pt').value
        self.conf = float(dp('conf', 0.4).value)
        self.device = dp('device', '').value
        self.max_hz = float(dp('max_hz', 5.0).value)
        self.person_h = float(dp('person_height', 1.7).value)
        self.base = dp('base_frame', 'base_footprint').value
        self.det = None
        try:
            self.det = (_Ultra(self.model, self.conf, self.device) if self.backend_name == 'ultralytics'
                        else _Onnx(self.model, self.conf))
            self.get_logger().info('yolo_hook: %s %s loaded' % (self.backend_name, self.model))
        except Exception as e:  # noqa: BLE001 - optional component, never crash the stack
            self.get_logger().warn('yolo_hook idle: cannot load %s backend (%s): %s' % (
                self.backend_name, self.model, e))
        self.K = None
        self.last_t = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(String, '/perception/detections', 10)
        self.pub_people = self.create_publisher(PoseArray, '/perception/people', 10)
        if self.det is not None:
            self.create_subscription(CameraInfo, dp('camera_info_topic', '/head_camera/camera_info').value,
                                     self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, dp('image_topic', '/head_camera/image_raw').value, self.on_image,
                                     qos_profile_sensor_data)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def on_image(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.max_hz > 0 and t - self.last_t < 1.0 / self.max_hz:
            return
        self.last_t = t
        try:
            img = image_to_numpy(msg)
            if img.ndim == 2:
                import cv2
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            dets = self.det(np.ascontiguousarray(img))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('yolo_hook: %s' % e, throttle_duration_sec=5.0)
            return
        names = getattr(self.det, 'names', {})
        self.pub.publish(String(data=json.dumps({
            'stamp': [msg.header.stamp.sec, msg.header.stamp.nanosec], 'frame': msg.header.frame_id,
            'w': msg.width, 'h': msg.height,
            'detections': [{'cls': c, 'name': names.get(c, str(c)), 'conf': round(p, 3), 'bbox': b}
                           for c, p, b in dets]})))
        if self.K is None:
            return
        T = lookup_T(self.tf_buffer, self.base, msg.header.frame_id, msg.header.stamp)
        if T is None:
            return
        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = msg.header.stamp, self.base
        for c, p, b in dets:
            if c != COCO_PERSON:
                continue
            pt, _ = person_ray_point(b, self.K, self.person_h)
            v = T @ np.r_[pt, 1.0]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(v[0]), float(v[1]), 0.0
            pose.orientation.w = 1.0
            pa.poses.append(pose)
        self.pub_people.publish(pa)


def main(args=None):
    run(YoloHook, args)
