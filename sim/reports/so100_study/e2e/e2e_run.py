#!/usr/bin/env python3
"""E2E driver: starts e2e.launch.py in its own process group, waits for the stack, runs one job, judges it, stops.

  e2e_run.py map       --out DIR                    # slam_toolbox mapping drive (teleop stand-in), save the map
  e2e_run.py <scenario> --out DIR --map MAPBASE     # full_order | person | estop | missed_grasp | not_found
Use a separate ROS_DOMAIN_ID per parallel run (the caller sets it). Writes DIR/result.json, DIR/status.jsonl,
DIR/truth.jsonl, DIR/launch.log and DIR/<job>.mp4.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import e2e_world  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from lifecycle_msgs.srv import GetState  # noqa: E402
import tf2_ros  # noqa: E402

AIM_DX = 0.0          # item centre target along base +x from the TCP (limits.yaml aim)
ITEM = {s: dict(shelf_id=e2e_world.shelf_of(s), tag_id=s, name=e2e_world.SLOTS[s][6], width=e2e_world.SLOTS[s][2])
        for s in e2e_world.SLOTS}
ORDERS = {
    'full_order': [ITEM[10], ITEM[13], ITEM[12]],          # A low, A high, B low: both shelves, both heights
    'person': [ITEM[14]],                                  # B high: drives past shelf A, person steps in front
    'estop': [ITEM[13]],                                   # A high: e-stop while reaching
    'missed_grasp': [ITEM[10]],                            # A low: item knocked away during the first close
    'not_found': [dict(shelf_id='B', tag_id=5, name='ghost (no tag 5 in the store)', width=0.05), ITEM[14]],
}


def so100_item(slot, declared_kg):
    """SO-100 order line: the ordered tag is the board's shelf (lip) tag; grasp_offset moves x to the item; depth, size and
    mass are the stocking metadata (declared = the R5 cap; the physical mass is set in sample_pert)."""
    ref, right, w, d, h, kind, name = e2e_world.SLOTS[slot]
    return dict(shelf_id=e2e_world.shelf_of(slot), tag_id=ref, name='%s (slot %d)' % (name, slot), width=w,
                grasp_offset=[round(-(e2e_world.tag_side(ref) + right), 4), 0.0, 0.0], tag_on='lip',
                depth=round(e2e_world.SETBACKS.get(slot, e2e_world.SETBACK) + d / 2, 4), size=[w, d, h], mass=declared_kg,
                slot=slot)


# A low front (soup can), A high front (juice can), B high DEEP row (snack box 130 mm deep): both shelves, both heights,
# both rows; the mission cycles drop x 150 / 220 / 290 -> the three items land across the basket
ORDERS['so100_order'] = [so100_item(10, 0.25), so100_item(13, 0.25), so100_item(14, 0.05)]
SO100_PHYS_KG = {10: 0.30, 13: 0.30, 14: 0.08}     # physical masses (task: 0.30 kg front row, 0.08 kg deep row)

# mapping drive: world waypoints (x, y); the robot starts at the dock (0, 0, 0)
MAP_ROUTE = [(1.0, -0.35), (2.3, -0.35), (4.3, -0.35), (4.3, 1.2), (2.0, 1.2), (-0.5, 1.2), (-2.6, 1.2),
             (-2.6, -1.2), (0.4, -1.2), (0.4, -0.35), (2.2, -0.35), (2.2, 0.6), (0.0, 0.3), (0.0, 0.0)]


def sample_pert(seed, job):
    """Monte Carlo draw for one run (guide: item lateral +-20 mm / depth +-15 mm / yaw; tag +-5 mm, +-3 deg; start
    pose +-50 mm, +-5 deg; wheel radius and track +-2 %; wheel / pad / item friction; screw friction; lidar dropout;
    camera gain +-30 %, blur, noise). The targets / shelves yaml stay nominal: everything here is an ERROR."""
    import random
    R = random.Random(seed)
    U = R.uniform
    world = dict(items={}, tags={}, mass={}, item_mu=U(0.3, 0.6))
    for slot, (ref, right, w, d, h, kind, name) in e2e_world.SLOTS.items():
        # lateral +-10 mm: demo rule = taped outline per item on the shelf (mechanisms rev B, grasp capture)
        world['items'][slot] = [U(-0.010, 0.010), U(-0.015, 0.015), 0.0 if kind == 'cyl' else math.radians(U(-15, 15))]
    for tid in e2e_world.SHELF_TAGS:
        world['tags'][tid] = [U(-0.005, 0.005), U(-0.005, 0.005), math.radians(U(-3, 3))]
    if job == 'full_order':
        world['mass'][13] = 0.5                       # LOAD_REQ payload on the high shelf (worst moment)
    if job == 'so100_order':
        world['mass'].update({k: float(os.environ.get('E2E_SO100_KG_%d' % k, v)) for k, v in SO100_PHYS_KG.items()})
    return dict(seed=seed, world=world,
                robot=dict(wheel_radius_err=U(-0.02, 0.02), track_err=U(-0.02, 0.02), wheel_mu=U(0.7, 1.2),
                           pad_mu=U(0.6, 1.2)),
                mu_screw=U(0.10, 0.20), lidar_dropout=U(0.0, 0.05),
                camera=dict(gain=U(0.7, 1.3), blur_px=U(0.0, 1.5), noise=U(2.0, 8.0)),
                spawn=[U(-0.05, 0.05), U(-0.05, 0.05), math.radians(U(-5, 5))])


class Drv(Node):
    def __init__(self, out):
        super().__init__('e2e_driver', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.out = out
        self.truth = None
        self.truth_log = []
        self.status = None
        self.report = None
        self.events = []
        self._seen = set()
        self.fs = open(os.path.join(out, 'status.jsonl'), 'w')
        self.ft = open(os.path.join(out, 'truth.jsonl'), 'w')
        self.create_subscription(String, '/e2e/truth', self._on_truth, 10)
        self.create_subscription(String, '/mission/status', self._on_status, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/mission/report', self._on_report, latched)
        self.pub_set = self.create_publisher(String, '/e2e/set_body', 10)
        self.pub_rec = self.create_publisher(String, '/e2e/record', 10)
        self.pub_tel = self.create_publisher(Twist, '/teleop/cmd_vel', 10)
        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self)

    def _on_truth(self, m):
        tr = json.loads(m.data)
        mp = self.map_pose()
        if mp is not None:
            tr['map_pose'] = [round(v, 4) for v in mp]
            tr['loc_err'] = round(math.hypot(mp[0] - tr['x'], mp[1] - tr['y']), 4)
        self.truth = tr
        self.truth_log.append({'t': tr['t'], 'loc_err': tr.get('loc_err')})
        self.ft.write(json.dumps(tr) + '\n')

    def _on_status(self, m):
        s = json.loads(m.data)
        self.status = s
        for e in s.get('events', []):
            k = (e['t'], e['msg'])
            if k not in self._seen:
                self._seen.add(k)
                self.events.append(e)
        s2 = dict(s)
        s2.pop('events', None)
        s2['sim_t'] = self.truth['t'] if self.truth else None
        self.fs.write(json.dumps(s2) + '\n')

    def _on_report(self, m):
        self.report = json.loads(m.data)

    # helpers
    def set_body(self, body, pos):
        self.pub_set.publish(String(data=json.dumps({'body': body, 'pos': list(pos)})))

    def label(self, text):
        self.pub_set.publish(String(data=json.dumps({'label': text})))

    def call(self, srv_type, name, req, timeout=10.0):
        c = self.create_client(srv_type, name)
        if not c.wait_for_service(timeout_sec=timeout):
            return None
        f = c.call_async(req)
        t0 = time.time()
        while not f.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        return f.result() if f.done() else None

    def sim_t(self):
        return self.truth['t'] if self.truth else 0.0

    def map_pose(self):
        try:
            t = self.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def wait(cond, timeout, period=0.1):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(period)
    return False


def http_post(port, path, body):
    req = urllib.request.Request('http://127.0.0.1:%d%s' % (port, path), data=json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'}, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read().decode() or '{}')
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode()


def nav_active(drv):
    r = drv.call(GetState, '/bt_navigator/get_state', GetState.Request(), timeout=2.0)
    return r is not None and r.current_state.label == 'active'


# ---------------------------------------------------------------------------------------------------------- mapping
def drive_route(drv, route, v=0.25):
    """Teleop stand-in: an operator driving the route by eye (ground-truth pose), rotate-then-go."""
    for (gx, gy) in route:
        t_end = time.time() + 120
        while time.time() < t_end:
            tr = drv.truth
            dx, dy = gx - tr['x'], gy - tr['y']
            dist = math.hypot(dx, dy)
            if dist < 0.08:
                break
            err = math.atan2(math.sin(math.atan2(dy, dx) - tr['yaw']), math.cos(math.atan2(dy, dx) - tr['yaw']))
            cmd = Twist()
            if abs(err) > 0.25:
                cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))
            else:
                cmd.linear.x = min(v, 0.6 * dist + 0.05)
                cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))
            drv.pub_tel.publish(cmd)
            time.sleep(0.05)
    # final heading 0
    t_end = time.time() + 20
    while time.time() < t_end and abs(drv.truth['yaw']) > 0.03:
        cmd = Twist()
        cmd.angular.z = max(-0.4, min(0.4, -1.5 * drv.truth['yaw']))
        drv.pub_tel.publish(cmd)
        time.sleep(0.05)
    drv.pub_tel.publish(Twist())


def job_map(drv, a, res):
    from slam_toolbox.srv import SerializePoseGraph
    drv.label('MAPPING (slam_toolbox, teleop route)')
    r = drv.call(SetBool, '/autocart/arm', SetBool.Request(data=True))
    res['arm'] = None if r is None else [r.success, r.message]
    time.sleep(1.0)
    t0 = drv.sim_t()
    drive_route(drv, MAP_ROUTE)
    time.sleep(3.0)
    res['drive_s'] = round(drv.sim_t() - t0, 1)
    base = os.path.join(a.out, 'map', 'store')
    os.makedirs(os.path.dirname(base), exist_ok=True)
    rq = SerializePoseGraph.Request()
    rq.filename = base
    r = drv.call(SerializePoseGraph, '/slam_toolbox/serialize_map', rq, timeout=30)
    res['serialize'] = None if r is None else int(r.result)
    p = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base, '--ros-args',
                        '-p', 'use_sim_time:=true'], capture_output=True, text=True, timeout=60)
    res['map_saver_rc'] = p.returncode
    mp = drv.map_pose()
    tr = drv.truth
    res['final_map_pose'] = mp
    res['final_true_pose'] = [tr['x'], tr['y'], tr['yaw']]
    if mp:
        res['map_vs_truth_m'] = round(math.hypot(mp[0] - tr['x'], mp[1] - tr['y']), 3)
        res['map_vs_truth_yaw'] = round(abs(mp[2] - tr['yaw']), 3)
    res['files'] = sorted(f for f in os.listdir(os.path.dirname(base)))
    res['pass'] = bool(res['serialize'] == 0 and p.returncode == 0 and mp and res['map_vs_truth_m'] < 0.10)


# ---------------------------------------------------------------------------------------------------------- scenarios
def in_basket(tr, pos):
    x, y, yaw = tr['x'], tr['y'], tr['yaw']
    dx, dy = pos[0] - x, pos[1] - y
    bx = math.cos(yaw) * dx + math.sin(yaw) * dy
    by = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return -0.206 < bx < -0.030 and -0.328 < by < -0.082 and pos[2] < 0.30      # CAD storage_bin (rev B)


def judge_common(drv, res, order):
    rep = drv.report or {}
    tr = drv.truth
    res['report'] = rep
    res['outcome'] = rep.get('outcome')
    res['picked'] = rep.get('picked')
    res['items'] = [{k: it.get(k) for k in ('name', 'tag_id', 'status', 'reason', 'detail', 'grip_attempts',
                                             'interruptions', 'holds', 'started', 'finished')}
                    for it in rep.get('items', [])]
    for it in res['items']:
        if it['started'] is not None and it['finished'] is not None:
            it['duration_s'] = round(it['finished'] - it['started'], 1)
    res['in_basket'] = {n: in_basket(tr, p) for n, p in tr['items'].items()}
    res['home_err_m'] = round(math.hypot(tr['x'], tr['y']), 3)
    errs = [r.get('loc_err') for r in drv.truth_log if r.get('loc_err') is not None]
    res['loc_err_max_m'] = round(max(errs), 3) if errs else None
    res['loc_err_mean_m'] = round(sum(errs) / len(errs), 3) if errs else None
    res['home_err_yaw'] = round(abs(tr['yaw']), 3)
    # phase durations from the event stream
    ph = []
    last = None
    for e in drv.events:
        m = e['msg']
        if m.startswith('item ') and ': ' in m and m.split(': ')[1] in ('NAVIGATE', 'LOOK', 'LIFT', 'REACH', 'ALIGN',
                                                                         'GRIP', 'VERIFY', 'RETRACT', 'LOWER',
                                                                         'DROP'):
            if last:
                ph.append(dict(item=last[0], phase=last[1], t=last[2], dur=round(e['t'] - last[2], 1)))
            last = (int(m.split()[1].rstrip(':')), m.split(': ')[1], e['t'])
        elif m.startswith('state ') and last:
            ph.append(dict(item=last[0], phase=last[1], t=last[2], dur=round(e['t'] - last[2], 1)))
            last = None
    res['phases'] = ph
    res['events'] = drv.events


def run_order(drv, a, res, name):
    order = ORDERS[name]
    res['order'] = order
    inj = INJECT.get(name)
    st = {'t_order': None}
    code, body = http_post(a.web_port, '/api/order', {'items': [{k: v for k, v in o.items() if k != 'slot'}
                                                                  for o in order]})
    res['post'] = [code, body]
    if code != 202:
        res['pass'] = False
        return
    st['t_order'] = drv.sim_t()
    oid = body.get('order_id')
    t_wall_end = time.time() + a.timeout
    while time.time() < t_wall_end:
        if drv.report and drv.report.get('order_id') == oid:
            break
        if inj:
            inj(drv, st, res)
        if name == 'so100_order':
            dock_assist(drv, st, res)
            grasp_monitor_so100(drv, st, res, order)
        else:
            grasp_monitor(drv, st, res, order)
        time.sleep(0.05)
    time.sleep(2.0)
    res['order_sim_s'] = round(drv.sim_t() - st['t_order'], 1)
    judge_common(drv, res, order)
    CHECK[name](drv, st, res)


DOCK_ASSIST = False


def dock_assist(drv, st, res):
    """HARNESS docking stand-in (--dock-assist): the shipped mission re-docks by re-running Nav2 (xy_goal_tolerance
    0.10 m), which parks the twin ~70 mm wide of the 420 mm standoff every time, outside the R8 band -10..+5 mm. To
    exercise the SO-100 pipeline beyond docking, the base is moved (standoff only: x and yaw as Nav2 left them) to
    420 +- 2 mm from the shelf face at the first LOOK sample after each NAVIGATE, i.e. what a docking manoeuvre would
    deliver. Logged per item in res['dock_assist']."""
    s, tr = drv.status or {}, drv.truth
    ph = s.get('phase')
    prev = st.get('dock_prev')
    st['dock_prev'] = ph
    if not DOCK_ASSIST or ph != 'LOOK' or prev == 'LOOK' or not tr or abs(tr.get('vx', 0.0)) > 0.01:
        return
    import random
    standoff = tr['y'] - e2e_world.FACE_Y
    if 0.413 <= standoff <= 0.423:
        res.setdefault('dock_assist', []).append(dict(t=tr['t'], standoff=round(standoff, 4), moved=False))
        return
    new = e2e_world.FACE_Y + 0.420 + random.uniform(-0.002, 0.002)
    yaw = tr['yaw']
    drv.pub_set.publish(String(data=json.dumps({'shift_robot': [0.0, new - tr['y']]})))
    res.setdefault('dock_assist', []).append(dict(t=tr['t'], standoff=round(standoff, 4), moved=True,
                                                  to=round(new - e2e_world.FACE_Y, 4), yaw=round(yaw, 4)))


def grasp_monitor_so100(drv, st, res, order):
    """SO-100: at the start of VERIFY (jaws closed on the item) record the item centre relative to the TCP in base axes
    (x = along the shelf face = the jaw-closing axis, y = depth)."""
    s, tr = drv.status or {}, drv.truth
    ph = s.get('phase')
    if ph == 'GRIP' and tr:
        st['grip_truth'] = tr
    if ph == 'VERIFY' and st.get('last_ph') == 'GRIP' and st.get('grip_truth'):
        tr0 = st['grip_truth']
        idx = s.get('item_index', -1)
        if isinstance(idx, int) and 0 <= idx < len(order):
            name = 'item%d' % order[idx]['slot']
            p = tr0['items'].get(name)
            if p is not None and tr0.get('tcp'):
                c, sn = math.cos(tr0['yaw']), math.sin(tr0['yaw'])
                dx, dy = p[0] - tr0['tcp'][0], p[1] - tr0['tcp'][1]
                res.setdefault('grasps', []).append(dict(t=tr0['t'], item=name, x_item_minus_tcp=round(c * dx + sn * dy, 4),
                                                         y_item_minus_tcp=round(-sn * dx + c * dy, 4),
                                                         so100=tr0.get('so100')))
    st['last_ph'] = ph


def grasp_monitor(drv, st, res, order):
    """At every entry into GRIP: where is the item relative to the TCP (base axes) and to the open-gap centre?
    lateral = along base +x (the gripper closing axis), depth = along the reach (-y_base, + = beyond the TCP)."""
    s, tr = drv.status or {}, drv.truth
    ph = s.get('phase')
    prev = st.get('prev_truth')
    st['prev_truth'] = tr
    if ph != 'GRIP':
        st['closing'] = False
    # the moment the fingers start to close (GRIP includes the last part of the reach): use the sample before it
    if ph == 'GRIP' and not st.get('closing') and prev and tr and tr.get('tcp') and prev.get('gap', 0) - tr['gap'] > 0.0015:
        st['closing'] = True
        tr = prev
        idx = s.get('item_index', -1)
        if isinstance(idx, int) and 0 <= idx < len(order):
            name = 'item%d' % order[idx]['tag_id']
            p = tr['items'].get(name)
            if p is not None:
                c, sn = math.cos(tr['yaw']), math.sin(tr['yaw'])
                dx, dy = p[0] - tr['tcp'][0], p[1] - tr['tcp'][1]
                lat = c * dx + sn * dy
                dep = -(-sn * dx + c * dy)
                res.setdefault('grasps', []).append(dict(
                    t=tr['t'], item=name, lat_tcp=round(lat, 4), depth_tcp=round(dep, 4),
                    lat_err=round(lat - AIM_DX, 4), dz=round(p[2] - tr['tcp'][2], 4), gap=round(tr['gap'], 4),
                    arm=round(tr['arm'], 4), lift=round(tr['lift'], 4)))


def chk_so100(drv, st, res):
    names = ['item%d' % o['slot'] for o in ORDERS['so100_order']]
    res['checks'] = dict(outcome_completed=res['outcome'] == 'completed', picked_3=res['picked'] == 3,
                         all_in_basket=all(res['in_basket'].get(n) for n in names),
                         home=res['home_err_m'] < 0.15)
    res['basket_losses'] = sum(1 for it, n in zip(res.get('items', []), names)
                               if it.get('status') == 'picked' and not res['in_basket'].get(n))
    res['items_not_in_basket'] = [n for n in names if not res['in_basket'].get(n)]
    res['pass'] = all(res['checks'].values())


def chk_full(drv, st, res):
    names = ['item%d' % o['tag_id'] for o in ORDERS['full_order']]
    res['checks'] = dict(outcome_completed=res['outcome'] == 'completed', picked_3=res['picked'] == 3,
                         all_in_basket=all(res['in_basket'].get(n) for n in names),
                         home=res['home_err_m'] < 0.15)
    res['pass'] = all(res['checks'].values())


# --- person steps in front during the drive to shelf B
def inj_person(drv, st, res):
    tr, s = drv.truth, drv.status or {}
    ph = st.setdefault('person_phase', 0)
    t = drv.sim_t()
    if ph == 0 and s.get('phase') == 'NAVIGATE' and 1.0 < tr['x'] < 2.0 and abs(tr['yaw']) < 0.5 \
            and tr['vx'] > 0.1:
        px, py = tr['x'] + 1.1 * math.cos(tr['yaw']), tr['y'] + 1.1 * math.sin(tr['yaw'])
        drv.set_body('person', (px, py, 0.0))
        drv.label('PERSON steps in front (1.1 m ahead)')
        st.update(person_phase=1, t_person=t, person=(px, py), v_before=tr['vx'])
        res['person_placed'] = dict(t=t, x=px, y=py, robot_x=tr['x'], v_before=round(tr['vx'], 3))
    elif ph == 1:
        st.setdefault('samples', []).append((t, tr['vx'], tr['person_dist'], tr['x'], s.get('safety')))
        if t - st['t_person'] > 12.0:
            drv.set_body('person', e2e_world.PERSON_PARK)
            drv.label('person walked away')
            st.update(person_phase=2, t_clear=t)
    elif ph == 2:
        st.setdefault('after', []).append((t, tr['vx']))


def chk_person(drv, st, res):
    smp = st.get('samples', [])
    t_in = next((t for (t, v, d, x, sf) in smp if d < 1.5), None)       # person enters the 1.5 m SLOW zone
    slow = [v for (t, v, d, x, sf) in smp if 0.6 <= d < 1.5 and t_in is not None and t >= t_in + 1.0]
    t_slowed = next((t for (t, v, d, x, sf) in smp if t_in is not None and t >= t_in and v <= 0.13), None)
    near = [(t, v) for (t, v, d, x, sf) in smp if d < 0.6]
    held = [v for (t, v) in near if t - near[0][0] > 1.5] if near else []
    t_hold = next((t for (t, v, d, x, sf) in smp if d < 0.6), None)
    t_stop = next((t for (t, v, d, x, sf) in smp if t_hold is not None and t >= t_hold and abs(v) < 0.01), None)
    res['person'] = dict(min_dist=round(min((d for (_, _, d, _, _) in smp), default=99), 3),
                         v_before=round(st.get('v_before', 0.0), 3),
                         slow_reaction_s=None if t_slowed is None else round(t_slowed - t_in, 2),
                         stop_reaction_s=None if t_stop is None else round(t_stop - t_hold, 2),
                         max_v_slow_zone=round(max(slow, default=0.0), 3),
                         max_v_hold_zone_after_1_5s=round(max((abs(v) for v in held), default=0.0), 3),
                         safety_seen=sorted({sf for (*_, sf) in smp if sf}),
                         resumed_v=round(max((v for (_, v) in st.get('after', [])), default=0.0), 3))
    p = res['person']
    res['checks'] = dict(placed='person_placed' in res,
                         slowed=p['slow_reaction_s'] is not None and p['slow_reaction_s'] <= 1.0
                         and p['max_v_slow_zone'] <= 0.13,
                         stopped=p['max_v_hold_zone_after_1_5s'] < 0.03 if near else p['min_dist'] > 0.6,
                         no_contact=p['min_dist'] > 0.25, resumed_and_picked=res['picked'] == 1,
                         outcome_completed=res['outcome'] == 'completed', home=res['home_err_m'] < 0.15)
    res['pass'] = all(res['checks'].values())


# --- e-stop while reaching for the item
def inj_estop(drv, st, res):
    tr, s = drv.truth, drv.status or {}
    ph = st.setdefault('es_phase', 0)
    t = drv.sim_t()
    # rev3 + elbow: the pre-grasp reach is only ~0.03 m and REACH lasts ~0.5 s; press anywhere in REACH..GRIP
    if ph == 0 and s.get('phase') in ('REACH', 'ALIGN', 'GRIP') and tr['arm'] > 0.01:
        st.update(es_phase=1, t_press=t, lift0=tr['lift'], arm0=tr['arm'], phase_at=s.get('phase'))
        drv.label('E-STOP pressed (mast button)')
        r = drv.call(SetBool, '/sim/estop', SetBool.Request(data=True))
        res['estop_press'] = dict(t=t, phase=s.get('phase'), lift=round(tr['lift'], 4), arm=round(tr['arm'], 4),
                                  ok=None if r is None else r.success)
    elif ph == 1:
        st.setdefault('pressed', []).append((t, tr))
        if t - st['t_press'] > 8.0:
            drv.label('e-stop released, operator presses Resume')
            drv.call(SetBool, '/sim/estop', SetBool.Request(data=False))
            st.update(es_phase=2, t_release=t)
    elif ph == 2 and t - st['t_release'] > 2.0:
        res['mission_state_before_resume'] = [s.get('state'), s.get('pause_reason'), s.get('safety')]
        r = drv.call(Trigger, '/mission/resume', Trigger.Request())
        res['resume'] = None if r is None else [r.success, r.message]
        st.update(es_phase=3, t_resume=t)
    elif ph == 3 and s.get('state') == 'PICKING' and 't_resumed_ok' not in st:
        st['t_resumed_ok'] = t
    if ph == 3 and s.get('state') == 'PAUSED' and t - st['t_resume'] > 20.0 and st.get('resumes', 1) < 3:
        r = drv.call(Trigger, '/mission/resume', Trigger.Request())
        st['resumes'] = st.get('resumes', 1) + 1
        st['t_resume'] = t
        res.setdefault('extra_resumes', []).append([t, s.get('pause_reason'), None if r is None else r.message])


def chk_estop(drv, st, res):
    pr = st.get('pressed', [])
    after = [tr for (t, tr) in pr if t - st['t_press'] > 0.3]
    res['estop'] = dict(
        wheel_power_any=any(tr['wheel_on'] for tr in after), servo_power_any=any(tr['servo_on'] for tr in after),
        max_base_speed=round(max((abs(tr['vx']) for tr in after), default=0), 4),
        lift_drift_mm=round(1000 * max((abs(tr['lift'] - st['lift0']) for (_, tr) in pr), default=0), 2),
        arm_drift_mm=round(1000 * max((abs(tr['arm'] - st['arm0']) for (_, tr) in pr), default=0), 2),
        resumes_needed=st.get('resumes', 1),
        recovery_s=None if not st.get('t_release') else round(st.get('t_resumed_ok', 0) - st['t_release'], 1),
        pressed_s=round(st.get('t_release', 0) - st.get('t_press', 0), 1))
    e = res['estop']
    paused = any('ESTOP' in str(ev['msg']).upper() or 'e-stop' in str(ev['msg']).lower() for ev in drv.events)
    res['checks'] = dict(pressed_mid_pick='estop_press' in res, drive_cut=not e['wheel_power_any'],
                         servo_cut=not e['servo_power_any'], base_still=e['max_base_speed'] < 0.02,
                         lift_holds=e['lift_drift_mm'] < 2.0, mission_paused=paused,
                         resumed_and_picked=res['picked'] == 1, outcome_completed=res['outcome'] == 'completed',
                         home=res['home_err_m'] < 0.15)
    res['pass'] = all(res['checks'].values())


# --- missed grasp: the item is knocked 0.15 m sideways while the gripper closes the first time
def inj_missed(drv, st, res):
    tr, s = drv.truth, drv.status or {}
    ph = st.setdefault('mg_phase', 0)
    t = drv.sim_t()
    name = 'item%d' % ORDERS['missed_grasp'][0]['tag_id']
    if ph == 0 and s.get('phase') == 'GRIP':
        p0 = tr['items'][name]
        st.update(mg_phase=1, p0=p0, t_knock=t)
        drv.set_body(name, (p0[0] + 0.15, p0[1], p0[2] + 0.002))
        drv.label('item knocked aside during the first close (missed grasp)')
        res['knock'] = dict(t=t, from_=p0)
    elif ph == 1 and any('grip check failed' in e['msg'] for e in drv.events) and tr['arm'] < 0.25 \
            and tr['gap'] > 0.07:     # fingers backed off to the pre-grasp and open again
        drv.set_body(name, (st['p0'][0], st['p0'][1], st['p0'][2] + 0.002))
        drv.label('item back in its slot: retry')
        st.update(mg_phase=2, t_back=t)
        res['restored'] = dict(t=t)


def chk_missed(drv, st, res):
    it = res['items'][0] if res['items'] else {}
    res['checks'] = dict(knocked='knock' in res,
                         failure_detected=any('grip check failed' in e['msg'] for e in drv.events),
                         retried=(it.get('grip_attempts') or 0) >= 2, picked=it.get('status') == 'picked',
                         in_basket=res['in_basket'].get('item%d' % ORDERS['missed_grasp'][0]['tag_id'], False),
                         outcome_completed=res['outcome'] == 'completed', home=res['home_err_m'] < 0.15)
    res['pass'] = all(res['checks'].values())


def chk_notfound(drv, st, res):
    its = res['items']
    res['checks'] = dict(ghost_skipped=len(its) == 2 and its[0]['status'] == 'skipped',
                         reason_tag_not_found=len(its) == 2 and its[0]['reason'] == 'tag_not_found',
                         next_item_picked=len(its) == 2 and its[1]['status'] == 'picked',
                         outcome_completed=res['outcome'] == 'completed', home=res['home_err_m'] < 0.15)
    res['pass'] = all(res['checks'].values())


INJECT = {'person': inj_person, 'estop': inj_estop, 'missed_grasp': inj_missed}
CHECK = {'so100_order': chk_so100, 'full_order': chk_full, 'person': chk_person, 'estop': chk_estop, 'missed_grasp': chk_missed,
         'not_found': chk_notfound}


def job_look(drv, a, res):
    """Debug: robot spawned at park A; ARM, home, pan 0, then report what perception publishes."""
    from rclpy.action import ActionClient
    from autocart_interfaces.action import MoveJoints
    r = drv.call(SetBool, '/autocart/arm', SetBool.Request(data=True))
    r = drv.call(Trigger, '/autocart/home', Trigger.Request(), timeout=60)
    res['home'] = None if r is None else [r.success, r.message]
    time.sleep(12)
    ac = ActionClient(drv, MoveJoints, '/autocart/move_joints')
    ac.wait_for_server(timeout_sec=10)
    g = MoveJoints.Goal()
    g.joint_names, g.positions = ['head_pan_joint'], [0.0]
    ac.send_goal_async(g)
    time.sleep(6)
    got = {}

    def cb(m):
        got['t'] = json.loads(m.data)
    drv.create_subscription(String, '/perception/targets', cb, 10)
    time.sleep(5)
    res['targets'] = got.get('t')
    res['pan'] = drv.truth['pan']
    fr = {}
    for tid in (0, 1, 10, 11, 13):
        try:
            t = drv.tfb.lookup_transform('base_footprint', 'tag36h11:%d' % tid, rclpy.time.Time())
            fr[tid] = [round(t.transform.translation.x, 4), round(t.transform.translation.y, 4),
                       round(t.transform.translation.z, 4)]
        except Exception as e:  # noqa: BLE001
            fr[tid] = repr(e)[:120]
    res['tf'] = fr
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    probe = []

    def icb(m):
        if len(probe) < 6:
            probe.append(m.header)
    drv.create_subscription(Image, '/head_camera/image_raw', icb, qos_profile_sensor_data)
    time.sleep(3)
    out = []
    for h in probe:
        try:
            t = drv.tfb.lookup_transform('base_footprint', h.frame_id, rclpy.time.Time.from_msg(h.stamp),
                                         timeout=rclpy.duration.Duration(seconds=0.5))
            out.append(['ok', h.frame_id, h.stamp.sec + h.stamp.nanosec * 1e-9])
        except Exception as e:  # noqa: BLE001
            out.append([repr(e)[:300], h.frame_id, h.stamp.sec + h.stamp.nanosec * 1e-9])
    res['probe'] = out
    try:
        res['latest'] = str(drv.tfb.lookup_transform('base_footprint', 'head_camera_optical_frame',
                                                     rclpy.time.Time()).header.stamp)
    except Exception as e:  # noqa: BLE001
        res['latest'] = repr(e)[:300]
    x, y, yaw = e2e_world.park_pose('A')
    exp = {}
    for s in (10, 11, 13):
        p = e2e_world.item_pos(s)
        exp[s] = [round(p[0] - x, 4), round(p[1] - y, 4), round(p[2], 4)]
    for t_ in (0, 1):
        p = e2e_world.tag_centre(t_)
        exp[t_] = [round(p[0] - x, 4), round(p[1] - y, 4), round(p[2], 4)]
    res['expected_base_frame'] = exp
    res['pass'] = all(isinstance(fr[k], list) for k in fr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('job')
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', default='')
    ap.add_argument('--web-port', type=int, default=8090)
    ap.add_argument('--timeout', type=float, default=1500.0)
    ap.add_argument('--mode', default='emulator')
    ap.add_argument('--firmware-cmd', default='')
    ap.add_argument('--video', default='')
    ap.add_argument('--spawn', default='')
    ap.add_argument('--seed', type=int, default=None, help='Monte Carlo draw (no seed = nominal world)')
    ap.add_argument('--person', default='ideal', choices=['ideal', 'lag', 'off'])
    ap.add_argument('--robot', default='rev3', choices=['rev3', 'rev2', 'so100'])
    ap.add_argument('--limits', default='')
    ap.add_argument('--no-video', action='store_true')
    ap.add_argument('--dock-assist', action='store_true', help='harness docking stand-in (SO-100 R8 band)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    global AIM_DX, DOCK_ASSIST
    DOCK_ASSIST = a.dock_assist
    import yaml
    lim = yaml.safe_load(open(a.limits or os.path.join(HERE, 'limits.yaml')))
    AIM_DX = lim['grip_fixed_face_x'] + (lim['grip_gap_max'] / 2 if lim.get('aim', 'gap_centre') == 'gap_centre'
                                         else 0.035) if a.robot == 'rev3' else 0.0
    pert_file = ''
    if a.seed is not None:
        pert = sample_pert(a.seed, a.job)
        pert_file = os.path.join(a.out, 'pert.json')
        json.dump(pert, open(pert_file, 'w'), indent=1)
        if not a.spawn:
            a.spawn = '%.4f,%.4f,%.4f' % tuple(pert['spawn'])
    port = '/tmp/autocart_esp32_e2e_%s' % os.environ.get('ROS_DOMAIN_ID', '0')
    cmd = ['ros2', 'launch', os.path.join(HERE, 'e2e.launch.py'), 'out:=' + a.out, 'port:=' + port,
           'web_port:=%d' % a.web_port, 'mode:=' + a.mode]
    if a.firmware_cmd:
        cmd.append('firmware_cmd:=' + a.firmware_cmd)
    if a.spawn:
        cmd.append('spawn:=' + a.spawn)
    cmd += ['robot:=' + a.robot, 'person:=' + a.person] + (['pert:=' + pert_file] if pert_file else [])
    if a.limits:
        cmd.append('limits:=' + a.limits)
    if a.job in ('map', 'look'):
        cmd += ['slam_mode:=mapping']
    else:
        cmd += ['slam_mode:=localization', 'map:=' + a.map, 'mission:=true']
    lf = open(os.path.join(a.out, 'launch.log'), 'w')
    launch = subprocess.Popen(['nice', '-n', '10'] + cmd, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
    res = dict(dock_assist_on=a.dock_assist, overlay=os.environ.get('E2E_SO100_OVERLAY', ''), job=a.job, mode=a.mode, started=time.strftime('%Y-%m-%d %H:%M:%S'), seed=a.seed, robot=a.robot,
               person_mode=a.person, aim_dx=AIM_DX)
    rclpy.init()
    drv = Drv(a.out)
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    ex.add_node(drv)
    threading.Thread(target=ex.spin, daemon=True).start()
    t_wall0 = time.time()
    try:
        ok = wait(lambda: drv.truth is not None, 60)
        ok = ok and wait(lambda: drv.map_pose() is not None, 90)
        ok = ok and wait(lambda: nav_active(drv), 120, period=1.0)
        if a.job not in ('map', 'look'):
            ok = ok and wait(lambda: drv.status is not None, 60)
        res['ready_wall_s'] = round(time.time() - t_wall0, 1)
        res['ready'] = bool(ok)
        if not ok:
            res['pass'] = False
            res['error'] = 'stack not ready (truth %s, map pose %s, status %s)' % (
                drv.truth is not None, drv.map_pose(), drv.status is not None)
        else:
            time.sleep(2.0)
            video = '' if a.no_video else (a.video or os.path.join(a.out, a.job + '.mp4'))
            if video:
                drv.pub_rec.publish(String(data=video))
            drv.label({'map': 'MAPPING'}.get(a.job, 'scenario: ' + a.job))
            time.sleep(0.5)
            t0 = time.time()
            if a.job == 'map':
                job_map(drv, a, res)
            elif a.job == 'look':
                job_look(drv, a, res)
            else:
                run_order(drv, a, res, a.job)
            res['wall_s'] = round(time.time() - t0, 1)
            drv.pub_rec.publish(String(data=''))
            time.sleep(3.0)
            res['video'] = video
    except Exception as e:  # noqa: BLE001
        import traceback
        res['pass'] = False
        res['error'] = traceback.format_exc()
    finally:
        try:      # real-time factor reported by the sim every 10 s
            import re
            res['rtf'] = [float(x) for x in re.findall(r'real-time factor ([0-9.]+)',
                                                       open(os.path.join(a.out, 'launch.log')).read())]
        except Exception:  # noqa: BLE001
            pass
        with open(os.path.join(a.out, 'result.json'), 'w') as f:
            json.dump(res, f, indent=1, default=str)
        try:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=30)
        except Exception:  # noqa: BLE001
            os.killpg(launch.pid, signal.SIGKILL)
        drv.fs.close()
        drv.ft.close()
        rclpy.shutdown()
    print(json.dumps({k: res.get(k) for k in ('job', 'pass', 'checks', 'outcome', 'picked', 'order_sim_s', 'error')},
                     default=str))
    return 0 if res.get('pass') else 1


if __name__ == '__main__':
    sys.exit(main())
