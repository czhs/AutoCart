"""Small rclpy helpers shared by the perception nodes."""
import numpy as np
from geometry_msgs.msg import Pose, TransformStamped

from .core import make_T, matrix_from_quat, quat_from_matrix


def T_to_pose_msg(T):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
    q = quat_from_matrix(T[:3, :3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
    return p


def T_to_tf(T, parent, child, stamp):
    m = TransformStamped()
    m.header.stamp = stamp
    m.header.frame_id = parent
    m.child_frame_id = child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in T[:3, 3])
    q = quat_from_matrix(T[:3, :3])
    r = m.transform.rotation
    r.x, r.y, r.z, r.w = (float(v) for v in q)
    return m


def tf_to_T(tf_msg):
    t, r = tf_msg.transform.translation, tf_msg.transform.rotation
    return make_T(matrix_from_quat((r.x, r.y, r.z, r.w)), (t.x, t.y, t.z))


def lookup_T(buffer, target, source, stamp=None, timeout_s=0.05):
    """T_target_source (maps points in `source` to `target`) at `stamp` (None = latest), or None.
    NO fallback to the latest TF when a stamped lookup fails: with the head panning that silently applied the wrong
    pan angle (guide rev). The caller drops the frame instead."""
    from rclpy.duration import Duration
    from rclpy.time import Time
    try:
        tf = buffer.lookup_transform(target, source, stamp if stamp is not None else Time(),
                                     timeout=Duration(seconds=timeout_s))
    except Exception:  # noqa: BLE001 (tf2 raises several types)
        return None
    return tf_to_T(tf)


def image_to_numpy(msg):
    """sensor_msgs/Image -> numpy (no cv_bridge needed for the encodings we use)."""
    enc = msg.encoding.lower()
    if enc in ('32fc1',):
        a = np.frombuffer(msg.data, dtype=np.float32)
        return a.reshape(msg.height, msg.step // 4)[:, :msg.width]
    if enc in ('16uc1', 'mono16'):
        a = np.frombuffer(msg.data, dtype=np.uint16)
        return a.reshape(msg.height, msg.step // 2)[:, :msg.width]
    if enc in ('mono8', '8uc1'):
        return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
    if enc in ('rgb8', 'bgr8', '8uc3'):
        a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        return a[:, :, ::-1] if enc == 'rgb8' else a          # -> BGR
    if enc in ('yuv422', 'yuyv', 'yuv422_yuy2'):
        import cv2
        a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 2]
        return cv2.cvtColor(a.reshape(msg.height, msg.width, 2), cv2.COLOR_YUV2BGR_YUYV)
    raise ValueError('unsupported encoding ' + msg.encoding)


def to_gray(img):
    if img.ndim == 2:
        return img if img.dtype == np.uint8 else np.clip(img, 0, 255).astype(np.uint8)
    import cv2
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
