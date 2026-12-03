"""`so100_calibrate`: day-0 bus scan and the URDF-zero jig step (B_final elec_sw.md 6.2). Run with so100_driver STOPPED
(one process on the port) and the arm torque OFF (this tool never enables torque, except `write-limits` writes EEPROM).

  so100_calibrate scan                       IDs 1-6 @ 1 Mbps: model, firmware, voltage limits, torque registers, live
                                             voltage / position (gate ID / G2 / G3 of so100_on_stage.md section 8)
  so100_calibrate pose-b                     print the pose-B joint angles and how to set them
  so100_calibrate record A|B                 read the six raw positions (torque off) into the jig file
  so100_calibrate solve [--out FILE]         raw_A, q_A, sign, scale check -> so100_calib.json (calibrated only if every
                                             joint passes the 2 deg scale check)
  so100_calibrate check                      live q and the TCP in the SO-100 base frame (ruler check: 5 mm)
  so100_calibrate write-limits --yes         EEPROM: shoulder_pan Max_Torque_Limit 35 % (R4)
Options: --port /dev/autocart_so100  --calib <so100_calib.json>  --jig <so100_jig.json>
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

from . import constants_gen as CG
from . import sts
from .calib import Calibration, solve_jig
from .kinematics import ARM5, JOINTS, So100Kinematics

Q_A = CG.STOW_Q        # rest = the stow CONTACT pose (spec SO100_STOW_Q_RAD via sw/constants.yaml); gripper closed


def _share(*p):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('autocart_so100'), *p)
    except Exception:  # noqa: BLE001
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', *p)


def pose_b(K=None):
    """Jig pose B (every joint moves from A by >= 10 deg, each set with a phone inclinometer / straight edge):
    pan +90 deg, upper arm, forearm and gripper horizontal (pointing away from the base), wrist roll +90 deg."""
    K = K or So100Kinematics()
    q = [math.pi / 2, 0.0, 0.0, 0.0, math.pi / 2, 0.0]
    jf = K.joint_frames

    def solve(k, frm, to_fn):
        lo, hi = K.limits[JOINTS[k]]
        xs = np.linspace(lo + 1e-3, hi - 1e-3, 721)
        best = None
        for x in xs:
            q[k] = x
            f = jf(q)
            p0 = f[frm][0]
            p1 = to_fn(f)
            d = p1 - p0
            horiz = math.hypot(d[0], d[1])
            if horiz < 1e-4:
                continue
            ang = abs(math.atan2(d[2], horiz))
            if best is None or ang < best[0]:
                best = (ang, x)
        q[k] = best[1]
    solve(1, 'shoulder_lift', lambda f: f['elbow_flex'][0])
    solve(2, 'elbow_flex', lambda f: f['wrist_flex'][0])
    solve(3, 'wrist_flex', lambda f: K.tcp_base(q))
    return tuple(float(v) for v in q)


def _bus(port):
    return sts.SerialBus(port, 1000000, timeout=0.05)


def _read(bus, sid, name):
    a, n = sts.CT[name]
    data, err = bus.read(sid, a, n)
    return sts.decode_sign(name, sts.from_le(data))


def cmd_scan(a):
    bus = _bus(a.port)
    names = ('Model_Number', 'Firmware_Major', 'Firmware_Minor', 'Max_Voltage_Limit', 'Min_Voltage_Limit',
             'Max_Torque_Limit', 'Torque_Limit', 'Unloading_Condition', 'Protective_Torque', 'Protection_Time',
             'Overload_Torque', 'Homing_Offset', 'Min_Position_Limit', 'Max_Position_Limit', 'Torque_Enable',
             'Present_Position', 'Present_Voltage', 'Present_Temperature')
    ok = True
    for sid in range(1, 7):
        if not bus.ping(sid):
            print('id %d: NO ANSWER' % sid)
            ok = False
            continue
        row = {}
        for n in names:
            try:
                row[n] = _read(bus, sid, n)
            except sts.BusError as e:
                row[n] = 'ERR %s' % e
        print('id %d (%s): %s' % (sid, JOINTS[sid - 1], json.dumps(row)))
        mv = row.get('Max_Voltage_Limit')
        if isinstance(mv, int):
            print('    Max_Voltage_Limit %.1f V -> %s' % (mv / 10.0, '12 V servo' if mv >= 120 else
                                                           '7.4 V servo: NOT usable for groceries (section 5.5)'))
    # O/R/Pload overload registers (34-36): the driver no longer depends on them (gripper hold = Torque_Limit 25 %), but
    # print them so a lerobot-written value is visible. Sync-read round trip: the driver ticks at 20 ms.
    if ok:
        dts = []
        for _ in range(50):
            t0 = time.monotonic()
            try:
                r = bus.sync_read(sts.FEEDBACK_ADDR, sts.FEEDBACK_LEN, list(range(1, 7)))
            except sts.BusError:
                r = {}
            dts.append(1000.0 * (time.monotonic() - t0) if len(r) == 6 else float('inf'))
        dts.sort()
        print('sync read 6 servos: median %.1f ms, max %.1f ms, misses %d/50 -> %s' % (
            dts[25], dts[-1], sum(1 for d in dts if d == float('inf')),
            'OK' if dts[-1] < 15.0 else 'TOO SLOW: FTDI adapter? set latency_timer 1 (udev/99-autocart.rules)'))
    return 0 if ok else 1


def _jig_load(path):
    if os.path.exists(path):
        with open(path) as f:
            return json.load(f)
    return {}


def cmd_record(a):
    bus = _bus(a.port)
    jig = _jig_load(a.jig)
    raw = {}
    for k, j in enumerate(JOINTS):
        sid = k + 1
        vals = []
        for _ in range(5):
            vals.append(_read(bus, sid, 'Present_Position'))
            time.sleep(0.02)
        if max(vals) - min(vals) > 3:
            print('%s moving (%s): hold it still and retry' % (j, vals))
            return 1
        raw[j] = sorted(vals)[2]
    jig['raw_' + a.pose] = raw
    jig['t_' + a.pose] = time.strftime('%Y-%m-%d %H:%M:%S')
    with open(a.jig, 'w') as f:
        json.dump(jig, f, indent=1)
    print('pose %s recorded: %s -> %s' % (a.pose, raw, a.jig))
    return 0


def cmd_solve(a):
    jig = _jig_load(a.jig)
    if 'raw_A' not in jig or 'raw_B' not in jig:
        print('record A and B first')
        return 1
    qb = pose_b()
    ids = {j: k + 1 for k, j in enumerate(JOINTS)}
    cal, rows = solve_jig(jig['raw_A'], jig['raw_B'], dict(zip(JOINTS, Q_A)), dict(zip(JOINTS, qb)), ids)
    for r in rows:
        print(r)
    cal.date = time.strftime('%Y-%m-%d')
    cal.jig = dict(jig, q_A=list(Q_A), q_B=list(qb))
    cal.note = 'jig step (so100_calibrate); redo after every lerobot-calibrate; then the 5 mm ruler check'
    if a.lerobot_json and os.path.exists(a.lerobot_json):
        with open(a.lerobot_json) as f:
            cal.lerobot_range = json.load(f)
    cal.save(a.out)
    print('%s written, calibrated=%s' % (a.out, cal.calibrated))
    return 0 if cal.calibrated else 2


def cmd_check(a):
    cal = Calibration.load(a.calib)
    bus = _bus(a.port)
    K = So100Kinematics()
    q = {j: cal.joints[j].to_q(_read(bus, cal.joints[j].id, 'Present_Position')) for j in JOINTS}
    print('q (deg):', {j: round(math.degrees(v), 1) for j, v in q.items()})
    print('TCP in the SO-100 base frame (mm):', np.round(1000.0 * K.tcp_base(q), 1))
    print('R1 shoulder->TCP horizontal %.0f mm' % K.shoulder_tcp_horizontal_mm(q))
    return 0


def cmd_write_limits(a):
    if not a.yes:
        print('EEPROM write: shoulder_pan (id 1) Max_Torque_Limit = 350 (35 %%). Re-run with --yes.')
        return 1
    bus = _bus(a.port)
    lock = sts.CT['Lock'][0]
    bus.write(1, lock, [0])
    a_, n = sts.CT['Max_Torque_Limit']
    bus.write(1, a_, sts.le(350, n))
    bus.write(1, lock, [1])
    print('shoulder_pan Max_Torque_Limit now %d' % _read(bus, 1, 'Max_Torque_Limit'))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', default='/dev/autocart_so100')
    ap.add_argument('--calib', default=_share('config', 'so100_calib.json'))
    ap.add_argument('--jig', default=os.path.expanduser('~/so100_jig.json'))
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('scan')
    sp.add_parser('pose-b')
    r = sp.add_parser('record')
    r.add_argument('pose', choices=['A', 'B'])
    s = sp.add_parser('solve')
    s.add_argument('--out', default=os.path.expanduser('~/so100_calib.json'))
    s.add_argument('--lerobot-json', default='')
    sp.add_parser('check')
    w = sp.add_parser('write-limits')
    w.add_argument('--yes', action='store_true')
    a = ap.parse_args(argv)
    if a.cmd == 'pose-b':
        qb = pose_b()
        print('pose A (rest): %s deg' % [round(math.degrees(v), 1) for v in Q_A])
        print('pose B       : %s deg' % [round(math.degrees(v), 1) for v in qb])
        print('B: pan +90 (straight edge), upper arm / forearm / gripper horizontal (inclinometer), roll +90 (jaw face '
              'vertical), jaw held fully OPEN')
        return 0
    return {'scan': cmd_scan, 'record': cmd_record, 'solve': cmd_solve, 'check': cmd_check,
            'write-limits': cmd_write_limits}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
