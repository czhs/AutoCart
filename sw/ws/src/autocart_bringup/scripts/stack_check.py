#!/usr/bin/env python3
"""AutoCart stack checks (rclpy, no `ros2 node list`: discovery under ROS_LOCALHOST_ONLY misses nodes, so every check
is a topic WITH DATA, a TF, or a lifecycle service answer).

  stack_check.py ready      [--timeout 90]   wait until the stack is up, print one line 'AUTOCART STACK READY' (demo)
  stack_check.py preflight  [--camera]       ready + sensor rates (/scan ~10 Hz, /odom = bridge STATE rate) and
                                             camera_info calibrated; exit 1 with a list of failures
  stack_check.py smoke --x 1.0 --y 0.6 --out result.json
                                             ready + bench checks + arm + one NavigateToPose goal, recording
                                             /cmd_vel_nav, /cmd_vel_smoothed, /cmd_vel, then asserts:
                                             SUCCEEDED, 0 recoveries, nav time < --max-time, final xy error <= tol,
                                             /scan_filtered has NaN sectors
"""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_ros import Buffer, TransformListener

NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother',
             'collision_monitor']
CMD_TOPICS = ['/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel']


class Rate:
    def __init__(self):
        self.t = []
        self.last = None

    def add(self, msg):
        self.t.append(time.monotonic())
        self.last = msg

    def hz(self, window=3.0):
        now = time.monotonic()
        ts = [x for x in self.t if now - x <= window]
        return (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 and ts[-1] > ts[0] else 0.0


class Checker(Node):
    def __init__(self, camera=False):
        super().__init__('autocart_stack_check')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.rates = {k: Rate() for k in ['/scan', '/scan_filtered', '/odom', '/head_camera/camera_info']}
        self.create_subscription(LaserScan, '/scan', self.rates['/scan'].add, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', self.rates['/scan_filtered'].add, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.rates['/odom'].add, 10)
        if camera:
            self.create_subscription(CameraInfo, '/head_camera/camera_info', self.rates['/head_camera/camera_info'].add,
                                     qos_profile_sensor_data)
        self.cmd = {k: [] for k in CMD_TOPICS}
        for k in CMD_TOPICS:
            self.create_subscription(Twist, k, lambda m, k=k: self.cmd[k].append((time.monotonic(), m.linear.x,
                                                                                    m.angular.z)), 50)
        self.lc = {n: self.create_client(GetState, '/%s/get_state' % n) for n in NAV_NODES}

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def lifecycle(self):
        out = {}
        for n, c in self.lc.items():
            if not c.wait_for_service(timeout_sec=0.5):
                out[n] = 'no service'
                continue
            f = c.call_async(GetState.Request())
            end = time.monotonic() + 3.0
            while not f.done() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            out[n] = f.result().current_state.label if f.done() and f.result() else 'timeout'
        return out

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def wait_ready(self, timeout):
        end = time.monotonic() + timeout
        lc = {}
        while time.monotonic() < end:
            self.spin_for(1.0)
            if self.rates['/scan_filtered'].last is None or self.pose() is None:
                continue
            lc = self.lifecycle()
            if all(v == 'active' for v in lc.values()):
                return True, lc
        return False, lc


def nan_sectors(scan):
    return sum(1 for r in scan.ranges if math.isnan(r))


def cmd_stats(samples, t0):
    if not samples:
        return {'n': 0}
    vx = [v for _, v, _ in samples]
    small = [t - t0 for t, v, w in samples if 0.0 < abs(v) < 0.05 and abs(w) < 0.05]
    return {'n': len(samples), 'vx_max': round(max(vx), 3), 'vx_min': round(min(vx), 3),
            'vx_last': round(vx[-1], 3), 'n_zero': sum(1 for _, v, w in samples if v == 0.0 and w == 0.0),
            'n_creep_lt_0.05': len(small), 'creep_first_s': round(small[0], 2) if small else None}


def smoke(node, a):
    from nav2_msgs.action import NavigateToPose
    from std_srvs.srv import SetBool
    res = {'checks': {}, 'pass': False}
    ok, lc = node.wait_ready(a.timeout)
    res['lifecycle'] = lc
    res['checks']['stack_ready'] = ok
    if not ok:
        return res
    scan = node.rates['/scan_filtered'].last
    res['scan_filtered_nan'] = nan_sectors(scan)
    res['checks']['scan_filtered_has_nan_sectors'] = res['scan_filtered_nan'] > 0
    arm = node.create_client(SetBool, '/autocart/arm')
    if arm.wait_for_service(timeout_sec=5.0):
        f = arm.call_async(SetBool.Request(data=True))
        while not f.done():
            rclpy.spin_once(node, timeout_sec=0.05)
    node.spin_for(2.0)
    ac = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not ac.wait_for_server(timeout_sec=10.0):
        res['checks']['action_server'] = False
        return res
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = a.x, a.y
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a.yaw / 2), math.cos(a.yaw / 2)
    fb = {}
    for k in node.cmd:
        node.cmd[k].clear()
    t0 = time.monotonic()
    sf = ac.send_goal_async(g, feedback_callback=lambda m: fb.update(rec=m.feedback.number_of_recoveries,
                                                                      dist=m.feedback.distance_remaining))
    while not sf.done():
        rclpy.spin_once(node, timeout_sec=0.05)
    gh = sf.result()
    rf = gh.get_result_async()
    while not rf.done() and time.monotonic() - t0 < a.goal_timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
    dt = time.monotonic() - t0
    node.spin_for(1.0)
    status = rf.result().status if rf.done() else -1
    p = node.pose()
    err_xy = math.hypot(p[0] - a.x, p[1] - a.y) if p else None
    err_yaw = abs(math.atan2(math.sin(p[2] - a.yaw), math.cos(p[2] - a.yaw))) if p else None
    res.update(status=status, nav_time_s=round(dt, 2), recoveries=fb.get('rec'), final_pose=p,
               err_xy=err_xy and round(err_xy, 3), err_yaw=err_yaw and round(err_yaw, 3),
               cmd={k: cmd_stats(v, t0) for k, v in node.cmd.items()})
    c = res['checks']
    c['succeeded'] = status == 4
    c['zero_recoveries'] = fb.get('rec') == 0
    c['nav_time_lt_max'] = dt < a.max_time
    c['final_xy_within_tol'] = err_xy is not None and err_xy <= a.xy_tol + 0.02
    c['final_yaw_within_tol'] = err_yaw is not None and err_yaw <= a.yaw_tol + 0.05
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['ready', 'preflight', 'smoke'])
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--camera', action='store_true')
    ap.add_argument('--min-odom-hz', type=float, default=40.0, help='bridge publishes /odom per STATE frame (50 Hz)')
    ap.add_argument('--x', type=float, default=1.0)
    ap.add_argument('--y', type=float, default=0.6)
    ap.add_argument('--yaw', type=float, default=0.0)
    ap.add_argument('--max-time', type=float, default=12.0)
    ap.add_argument('--goal-timeout', type=float, default=60.0)
    ap.add_argument('--xy-tol', type=float, default=0.10)
    ap.add_argument('--yaw-tol', type=float, default=0.15)
    ap.add_argument('--out', default='')
    a, _ = ap.parse_known_args()
    rclpy.init()
    node = Checker(camera=a.camera)
    rc = 1
    try:
        if a.mode == 'ready':
            ok, lc = node.wait_ready(a.timeout)
            print('AUTOCART STACK READY' if ok else 'AUTOCART STACK NOT READY: %s' % json.dumps(lc), flush=True)
            rc = 0 if ok else 1
        elif a.mode == 'preflight':
            ok, lc = node.wait_ready(a.timeout)
            node.spin_for(3.0)
            fails = [] if ok else ['stack not ready: %s' % json.dumps(lc)]
            hz = {k: round(r.hz(), 1) for k, r in node.rates.items()}
            if not 7.0 <= hz['/scan'] <= 13.0:
                fails.append('/scan at %.1f Hz (expect ~10)' % hz['/scan'])
            if hz['/odom'] < a.min_odom_hz:
                fails.append('/odom at %.1f Hz (< %.0f: bridge STATE rate / USB link)' % (hz['/odom'], a.min_odom_hz))
            if a.camera:
                ci = node.rates['/head_camera/camera_info'].last
                if ci is None:
                    fails.append('no /head_camera/camera_info')
                elif all(abs(v) < 1e-12 for v in ci.d):
                    fails.append('head camera NOT calibrated (D = 0 placeholder): tag poses are disabled')
            print(json.dumps({'rates_hz': hz, 'failures': fails}), flush=True)
            print('PREFLIGHT OK' if not fails else 'PREFLIGHT FAILED', flush=True)
            rc = 0 if not fails else 1
        else:
            res = smoke(node, a)
            res['pass'] = bool(res['checks']) and all(res['checks'].values())
            s = json.dumps(res, indent=1, default=str)
            if a.out:
                with open(a.out, 'w') as f:
                    f.write(s)
            print(s, flush=True)
            rc = 0 if res['pass'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
