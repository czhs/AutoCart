"""tag_targets: AprilTag 36h11 on the head camera -> shelf and item-slot POSITIONS.

Scheme (guide rev, head rev3.1): only the 80-100 mm SHELF tags are detected (about 59 x 35 px at ~1 m and 54 deg from
above; 30-40 mm item tags were below reliable detection). Item slots are fixed offsets from their shelf tag
(config/targets.yaml, kind: slot); the gripper VL53L5CX does the final lateral / vertical / forward alignment.

Robustness rules:
  * camera_info with D all zeros = the shipped PLACEHOLDER -> no poses are published (throttled error) unless
    require_calibration:=false (sim, whose camera is ideal).
  * only the tag POSITION is measured (single-solution IPPE flips orientation on small oblique tags). The tag frame
    orientation is rebuilt with its z axis = the shelf's outward normal: normal_yaw_map from targets.yaml when
    map -> output_frame TF exists, else `default_normal` in output_frame (shelf on the robot's right: [0, 1, 0]).
  * TF at the image stamp or nothing (no "latest" fallback).
  * the head pan must have been still for >= pan_still_s; any pan motion clears the averaging buffers.
  * positions are averaged over up to 5 frames within 1 s, outliers (> reject_m from the median) dropped; a target is
    published only with >= min_samples inliers.
Outputs (stamped with the latest image time):
  /perception/targets       std_msgs/String JSON list: id, name, kind, ref, frame, pose [x y z qx qy qz qw] in
                            output_frame, orientation 'assumed', distance, n
  /perception/target_poses  geometry_msgs/PoseArray in output_frame (RViz)
  TF output_frame -> tf_frame_fmt.format(id=...)   (default 'tag36h11:{id}', the frame autocart_mission looks up),
     for shelf tags AND slots
"""
import json
import math
import os

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from ._main import run
from .core import (PositionFilter, T_to_pose, TagDetector, TargetTable, facing_frame, is_placeholder_camera_info)
from .rosutil import T_to_pose_msg, T_to_tf, image_to_numpy, lookup_T, to_gray


class TagTargets(Node):
    def __init__(self):
        super().__init__('tag_targets')
        dp = self.declare_parameter
        self.family = str(dp('family', '36h11').value)
        default_targets = os.path.join(get_package_share_directory('autocart_perception'), 'config', 'targets.yaml')
        self.targets_file = dp('targets_file', default_targets).value
        self.output_frame = dp('output_frame', 'base_footprint').value
        self.map_frame = dp('map_frame', 'map').value
        self.max_hz = float(dp('max_hz', 10.0).value)
        self.max_reproj_px = float(dp('max_reproj_px', 3.0).value)
        self.require_cal = bool(dp('require_calibration', True).value)
        self.default_normal = [float(v) for v in dp('default_normal', [0.0, 1.0, 0.0]).value]
        self.pan_joint = dp('pan_joint', 'head_pan_joint').value
        self.pan_still_s = float(dp('pan_still_s', 0.3).value)
        self.pan_eps = float(dp('pan_eps', 0.005).value)
        self.tf_fmt = dp('tf_frame_fmt', 'tag36h11:{id}').value
        self.publish_tf = bool(dp('publish_tf', True).value)
        self.tf_wait_s = float(dp('tf_wait_s', 0.25).value)
        self.filt = PositionFilter(max_n=int(dp('avg_frames', 5).value), min_n=int(dp('min_samples', 3).value),
                                   window_s=float(dp('avg_window_s', 1.0).value),
                                   reject_m=float(dp('reject_m', 0.02).value))
        image_topic = dp('image_topic', '/head_camera/image_raw').value
        info_topic = dp('camera_info_topic', '/head_camera/camera_info').value

        with open(self.targets_file) as f:
            cfg = yaml.safe_load(f) or {}
        self.table = TargetTable(cfg.get('targets', []), cfg.get('default_size', 0.08))
        for e in self.table.by_id.values():
            if e['kind'] == 'item' and e['size'] < 0.05:
                self.get_logger().warn('targets.yaml: item tag %d is %.0f mm (< 50 mm): unreliable at ~1 m'
                                       % (e['id'], e['size'] * 1e3))
        self.tf_buffer = Buffer()
        # E2E fix 2026-11-22: the head-pan TF (/joint_states -> robot_state_publisher; rev C10: from the head_driver) arrives ~70 ms AFTER the
        # image with the same stamp. With the listener on this single-threaded node the stamped lookup could never
        # wait for it (TF is not processed while on_image blocks) -> every frame was dropped, no tag was ever seen.
        # The listener now lives on its own helper node with its own spin thread, and on_image really waits
        # (tf_wait_s); still no fallback to the latest TF.
        import rclpy
        self._tf_node = rclpy.create_node(self.get_name() + '_tf_listener')
        self.tf_listener = TransformListener(self.tf_buffer, self._tf_node, spin_thread=True)
        self.tf_pub = TransformBroadcaster(self)
        self.pub_json = self.create_publisher(String, '/perception/targets', 10)
        self.pub_poses = self.create_publisher(PoseArray, '/perception/target_poses', 10)
        self.K = self.D = self.cam_frame = None
        self.uncalibrated = True
        self.last_t = 0.0
        self.pan = None
        self.pan_moved_t = None
        self.unknown = set()
        self.det = TagDetector(self.family)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.get_logger().info('tag_targets family=%s targets=%d require_calibration=%s (%s)' % (
            self.family, len(self.table.by_id), self.require_cal, self.targets_file))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)
        self.D = np.array(msg.d, dtype=float)
        self.cam_frame = msg.header.frame_id
        self.uncalibrated = is_placeholder_camera_info(self.D)

    def on_joints(self, msg):
        if self.pan_joint not in msg.name:
            return
        q = msg.position[msg.name.index(self.pan_joint)]
        if self.pan is None or abs(q - self.pan) > self.pan_eps:
            if self.pan is not None:
                self.filt.reset()
            self.pan_moved_t = self.now()
            self.pan = q

    def pan_still(self, t):
        # no head_pan_joint at all (pinned head / bench) counts as still
        return self.pan_moved_t is None or t - self.pan_moved_t >= self.pan_still_s

    def on_image(self, msg):
        if self.K is None:
            return
        if self.uncalibrated and self.require_cal:
            self.get_logger().error('head camera_info is the UNCALIBRATED placeholder (D = 0): no tag poses. Calibrate '
                                    '(autocart_bringup/config/head_camera_info.yaml)', throttle_duration_sec=10.0)
            return
        t = self.now()
        if self.max_hz > 0 and t - self.last_t < 1.0 / self.max_hz:
            return
        self.last_t = t
        if not self.pan_still(t):
            return
        cam = self.cam_frame or msg.header.frame_id
        T_out_cam = lookup_T(self.tf_buffer, self.output_frame, cam, msg.header.stamp, timeout_s=self.tf_wait_s)
        if T_out_cam is None:
            # E2E fix 2026-11-22 (rev 2): fall back to the LATEST TF. Safe here because pan_still() has just
            # confirmed the head has not moved for pan_still_s, and the only joint between the camera and
            # base_footprint is the pan: the latest TF then equals the stamped one. Without this, one late
            # /joint_states (laptop under load) silently drops every frame of a LOOK.
            T_out_cam = lookup_T(self.tf_buffer, self.output_frame, cam, None, timeout_s=0.0)
            if T_out_cam is not None:
                self.get_logger().warn('TF %s -> %s at the image stamp late (> %.2f s): using the latest (head still)'
                                       % (self.output_frame, cam, self.tf_wait_s), throttle_duration_sec=5.0)
        if T_out_cam is None:
            self.get_logger().warn('no TF %s -> %s at the image stamp: frame dropped' % (self.output_frame, cam),
                                   throttle_duration_sec=5.0)
            return
        try:
            gray = to_gray(image_to_numpy(msg))
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        for tag_id, corners in self.det.detect(gray):
            e = self.table.lookup(tag_id)
            if e is None:
                if tag_id not in self.unknown:
                    self.unknown.add(tag_id)
                    self.get_logger().warn('tag %d is not in targets.yaml: ignored' % tag_id)
                continue
            T_cam_tag, err = self.det.solve(corners, e['size'], self.K, self.D)
            if T_cam_tag is None or err > self.max_reproj_px:
                continue
            self.filt.add(tag_id, t, (T_out_cam @ T_cam_tag)[:3, 3])
        self.publish(t, msg.header.stamp, T_out_cam)

    def normal_out(self, e, stamp):
        yaw = e.get('normal_yaw_map')
        if yaw is not None:
            T_out_map = lookup_T(self.tf_buffer, self.output_frame, self.map_frame, stamp)
            if T_out_map is not None:
                return T_out_map[:3, :3] @ np.array([math.cos(yaw), math.sin(yaw), 0.0])
        return np.array(self.default_normal)

    def publish(self, t, stamp, T_out_cam):
        items, tfs = [], []
        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = stamp, self.output_frame
        for tag_id in list(self.filt.buf):
            p = self.filt.get(tag_id, t)
            if p is None:
                continue
            e = self.table.lookup(tag_id)
            T_out_tag = facing_frame(p, self.normal_out(e, stamp))
            for te, T in self.table.targets_for(tag_id, T_out_tag):
                items.append({'id': te['id'], 'name': te['name'], 'kind': te['kind'], 'ref': tag_id,
                              'frame': self.output_frame, 'pose': T_to_pose(T), 'orientation': 'assumed',
                              'distance': float(np.linalg.norm(p - T_out_cam[:3, 3])),
                              'n': len(self.filt.buf.get(tag_id, [])), 'stamp': [stamp.sec, stamp.nanosec]})
                pa.poses.append(T_to_pose_msg(T))
                if self.publish_tf:
                    tfs.append(T_to_tf(T, self.output_frame, self.tf_fmt.format(id=te['id']), stamp))
        if tfs:
            self.tf_pub.sendTransform(tfs)
        self.pub_json.publish(String(data=json.dumps(items)))
        self.pub_poses.publish(pa)


def main(args=None):
    run(TagTargets, args)
