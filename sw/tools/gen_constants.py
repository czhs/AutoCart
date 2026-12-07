#!/usr/bin/env python3
"""Generate every interface-constant consumer from sw/constants.yaml (the ONE source).

    python3 sw/tools/gen_constants.py           write / patch all consumers
    python3 sw/tools/gen_constants.py --check   exit 1 (and list them) if any consumer is out of date

The lift screw (lift_screw: tr8x8 | tr8x2) is ONE line: load() merges lift_screws[lift_screw] into the lift block.

Consumers:
  fw/lib/core/src/params_gen.h                        generated whole (namespace G)
  sw/ws/src/autocart_hw_bridge/config/bridge.yaml     values patched in place (comments kept)
  sw/ws/src/autocart_mission/config/mission.yaml      values patched in place
  sw/ws/src/autocart_perception/config/perception.yaml speed_governor corridor values patched in place
  sw/ws/src/autocart_description/urdf/autocart.urdf.xacro  generated property block between markers
  sw/ws/src/autocart_description/urdf/autocart.urdf   joint <limit>s patched; elbow_joint + forearm inserted (idempotent)
  sw/ws/src/autocart_hw_bridge/autocart_hw_bridge/constants_gen.py  generated whole (emulator / sim twin defaults)
  sw/ws/src/autocart_so100/config/so100.yaml          generated whole (SO-100 driver parameters)
  sw/ws/src/autocart_so100/config/head.yaml           generated whole (head_driver parameters, pan block, elec rev C10)
  sw/ws/src/autocart_description/urdf/autocart_so100.urdf   CAD URDF with the SO-100 subtree (elbow chain removed)
  sw/ws/src/autocart_description/config/end_effector.yaml   the module switch for the launch files
  sw/ws/src/autocart_so100/autocart_so100/constants_gen.py  generated whole (SO-100 stow / item rule / dock band defaults)
The so100 stow poses, item rule and dock band are also checked against cad/src/spec.py (latest assignment wins), when the
spec is next to the workspace. Pure stdlib + PyYAML. No ROS imports.
"""
import argparse
import math
import os
import re
import sys

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
SRC = os.path.join(ROOT, 'sw', 'constants.yaml')
P_FW = os.path.join(ROOT, 'fw', 'lib', 'core', 'src', 'params_gen.h')
P_BRIDGE = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_hw_bridge', 'config', 'bridge.yaml')
P_MISSION = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_mission', 'config', 'mission.yaml')
P_XACRO = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_description', 'urdf', 'autocart.urdf.xacro')
P_URDF = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_description', 'urdf', 'autocart.urdf')
P_PERC = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_perception', 'config', 'perception.yaml')
P_PY = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_hw_bridge', 'autocart_hw_bridge', 'constants_gen.py')
P_SO100 = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_so100', 'config', 'so100.yaml')
P_HEAD = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_so100', 'config', 'head.yaml')
P_SO100_VENDOR = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_so100', 'urdf', 'so100_vendor.urdf')
P_URDF_SO100 = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_description', 'urdf', 'autocart_so100.urdf')
P_EE = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_description', 'config', 'end_effector.yaml')
P_SO100_PY = os.path.join(ROOT, 'sw', 'ws', 'src', 'autocart_so100', 'autocart_so100', 'constants_gen.py')
P_SPEC = os.path.join(ROOT, 'cad', 'src', 'spec.py')
END_EFFECTORS = ('so100', 'elbow')


LIFT_SCREW_KEYS = ('lead_mm', 'steps_per_m', 'vmax', 'vmax_cap', 'accel', 'home_fast', 'self_locking')


def load(path=SRC):
    """constants.yaml with the selected lift screw (lift_screw: tr8x8 | tr8x2) merged into the lift block."""
    with open(path) as f:
        c = yaml.safe_load(f)
    sel = c.get('lift_screw')
    screws = c.get('lift_screws') or {}
    assert sel in screws, 'lift_screw %r is not one of lift_screws %s' % (sel, sorted(screws))
    s = screws[sel]
    assert set(s) == set(LIFT_SCREW_KEYS), 'lift_screws.%s keys %s != %s' % (sel, sorted(s), sorted(LIFT_SCREW_KEYS))
    dup = set(LIFT_SCREW_KEYS) & set(c['lift'])
    assert not dup, 'lift: %s must come from lift_screws (the one switch), not the lift block' % sorted(dup)
    c['lift'] = dict(c['lift'], screw=sel, **s)
    return c


def fnum(v):
    """Compact, round-trippable float text (no exponent for the ranges used here)."""
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, int):
        return str(v)
    s = ('%.6f' % v).rstrip('0')
    return s + '0' if s.endswith('.') else s


def yval(v):
    if isinstance(v, list):
        return '[' + ', '.join(yval(x) for x in v) + ']'
    if isinstance(v, dict):
        return '{' + ', '.join('%s: %s' % (k, yval(x)) for k, x in v.items()) + '}'
    if isinstance(v, str):
        return "'%s'" % v
    if isinstance(v, int) and not isinstance(v, bool):
        return '%.1f' % v      # ROS params: these keys are doubles
    return fnum(v)


# ---------------------------------------------------------------------------------------------------- TMC2209 (rev C7)
def tmc_cs(i_rms, rs, vfs):
    """TMC2209 datasheet: I_rms = (CS + 1) / 32 * Vfs / (Rsense + 0.02) / sqrt(2)  ->  CS (0..31)."""
    return int(round(32.0 * i_rms * math.sqrt(2.0) * (rs + 0.02) / vfs)) - 1


def tmc_axis(t, rs):
    """(vsense, irun, ihold, actual run A, actual hold A): the most sensitive range (vsense = 1, 0.18 V) that fits."""
    for vsense, vfs in ((True, 0.180), (False, 0.325)):
        irun = tmc_cs(t['run_a_rms'], rs, vfs)
        if irun <= 31:
            ihold = min(max(tmc_cs(t['hold_a_rms'], rs, vfs), 0), 31)
            irun = max(irun, 0)
            amps = lambda cs: (cs + 1) / 32.0 * vfs / (rs + 0.02) / math.sqrt(2.0)
            return vsense, irun, ihold, amps(irun), amps(ihold)
    raise AssertionError('TMC current %.2f A above the 0.325 V range' % t['run_a_rms'])


def tmc_settings(c):
    T = c['tmc']
    rs = T['rsense_ohm']
    rows = [('TMC_BAUD', int(T['baud'])), ('TMC_TPOWERDOWN', int(T['tpowerdown']))]
    for name in ('lift', 'arm'):
        t = T[name]
        vs, irun, ihold, a_run, a_hold = tmc_axis(t, rs)
        N = 'TMC_' + name.upper() + '_'
        rows += [(N + 'ADDR', int(t['addr'])), (N + 'IRUN', irun), (N + 'IHOLD', ihold),
                 (N + 'IHOLDDELAY', int(t['hold_delay'])), (N + 'MICROSTEPS', int(t['microsteps'])),
                 (N + 'VSENSE', bool(vs)), (N + 'SPREADCYCLE', bool(t['spreadcycle'])),
                 (N + 'RUN_A', round(a_run, 3)), (N + 'HOLD_A', round(a_hold, 3))]
    return rows


def tmc_sanity(c):
    T = c['tmc']
    assert 0.05 <= T['rsense_ohm'] <= 0.33, 'tmc.rsense_ohm'
    assert T['baud'] in (57600, 115200, 230400), 'tmc.baud'
    assert {T['lift']['addr'], T['arm']['addr']} == {0, 1}, 'tmc addresses: lift 0 (MS1 = MS2 = GND), arm 1 (MS1 = 3V3)'
    for name in ('lift', 'arm'):
        t = T[name]
        assert 0.1 <= t['run_a_rms'] <= 1.2, '%s run current: 0.1..1.2 A RMS (motor 1.68 A, driver without fan)' % name
        assert 0.0 < t['hold_a_rms'] <= t['run_a_rms'] + 1e-9, '%s hold current above run' % name
        assert t['microsteps'] == 8, '%s microsteps: steps/mm in the firmware and lift_screws assume 1/8' % name
        assert 0 <= t['hold_delay'] <= 15, 'hold_delay'
        vs, irun, ihold, a_run, a_hold = tmc_axis(t, T['rsense_ohm'])
        assert abs(a_run - t['run_a_rms']) <= 0.06 * t['run_a_rms'] + 0.01, '%s run current not representable' % name
    assert T['lift']['hold_a_rms'] == T['lift']['run_a_rms'], 'lift: NO standstill reduction (rev C5.1, Tr8x8 back-drives)'


# ---------------------------------------------------------------------------------------------------- firmware header
def gen_fw(c):
    L, A, Pn, E, G, D, I, S = (c['lift'], c['arm'], c['pan'], c['elbow'], c['gripper'], c['drive'], c['interlocks'],
                               c['safety'])
    r = D['wheel_radius']
    rows = [
        ('LIFT_MIN', L['min']), ('LIFT_MAX', L['max']), ('LIFT_HOME_POS', L['home_pos']),
        ('LIFT_VMAX_DEFAULT', L['vmax']), ('LIFT_VMAX_CAP', L['vmax_cap']), ('LIFT_ACCEL', L['accel']),
        ('LIFT_STEPS_PER_M', L['steps_per_m']), ('LIFT_HOME_FAST', L['home_fast']), ('LIFT_LEAD_MM', L['lead_mm']),
        ('ARM_MAX', A['max']), ('ARM_HOME_POS', A['home_pos']), ('ARM_VMAX_DEFAULT', A['vmax']),
        ('ARM_VMAX_CAP', A['vmax_cap']), ('ARM_ACCEL', A['accel']),
        ('ELBOW_MIN', E['min']), ('ELBOW_MAX', E['max']), ('ELBOW_VMAX', E['vmax']), ('ELBOW_ACCEL', E['accel']),
        ('ELBOW_SWING_LIFT_MIN', E['swing_lift_min']), ('ELBOW_STOW_TOL', E['stow_tol']),
        ('ELBOW_US_AT_MIN', E['us_at_min']), ('ELBOW_US_AT_MAX', E['us_at_max']),
        ('GRIP_GAP_MAX', G['gap_max']),
        ('WHEEL_R', r), ('WHEEL_CLAMP', D['wheel_clamp']),
        ('RAISED_LIFT_MIN', I['raised_lift_min']), ('RAISED_CLAMP', I['v_raised'] / r),
        ('NOT_TRAVEL_CLAMP', I['v_not_travel'] / r), ('TRAVEL_LIFT_MAX', I['travel_lift_max']),
        ('TRAVEL_REACH_MAX', I['travel_reach_max']), ('NO_DRIVE_LIFT_MIN', I['no_drive_lift_min']),
        ('NO_DRIVE_REACH_MIN', I['no_drive_reach_min']), ('TILT_LIMIT_DEG', I['tilt_deg']),
        ('TILT_LIMIT_TRAVEL_DEG', I['tilt_travel_deg']), ('BRAKE_MAX_W', I['brake_max_v'] / r),
        ('VBAT_DIVIDER', I['vbat_divider']),  # elec rev C10: GPIO35 battery sense (no PAN_*: pan is on the laptop)
    ]
    ints = [('ELBOW_SETTLE_MS', int(round(E['settle_s'] * 1000))), ('ELBOW_TIMEOUT_MS', int(round(E['timeout_s'] * 1000))),
            ('OVL_MS', int(round(I['drive_overload_s'] * 1000))),
            ('DRIVE_V_ASSUMED_MV', int(I['drive_v_assumed_mV'])), ('DRIVE_V_NOMINAL_MV', int(I['drive_v_nominal_mV'])),
            ('VBAT_VALID_MIN_MV', int(I['vbat_valid_min_mV'])), ('BATTERY_WARN_MV', int(I['battery_warn_mV'])),
            ('BATTERY_LOW_MV', int(I['battery_low_mV']))]
    out = ['// GENERATED by sw/tools/gen_constants.py from sw/constants.yaml -- DO NOT EDIT. Edit the YAML and regenerate.',
           '#pragma once', '#include <stdint.h>', '', 'namespace G {']
    for k, v in rows:
        out.append('constexpr float %s = %sf;' % (k, fnum(float(v))))
    for k, v in ints:
        out.append('constexpr uint32_t %s = %du;' % (k, v))
    # TMC2209 UART settings (elec rev C7): amps -> IRUN / IHOLD current scale + vsense (tmc_settings)
    for k, v in tmc_settings(c):
        if isinstance(v, bool):
            out.append('constexpr bool %s = %s;' % (k, 'true' if v else 'false'))
        elif isinstance(v, float):
            out.append('constexpr float %s = %sf;' % (k, fnum(v)))
        else:
            out.append('constexpr uint32_t %s = %du;' % (k, v))
    # lift screw switch (sw/constants.yaml lift_screw): false = back-drivable (TR8x8); same homed rule for both (rev C9)
    out.append('constexpr bool LIFT_SELF_LOCKING = %s;  // lift_screw: %s' % ('true' if L['self_locking'] else 'false',
                                                                             L['screw']))
    out += ['}  // namespace G', '']
    return '\n'.join(out)


def gen_py(c):
    import pprint
    return ('# GENERATED by sw/tools/gen_constants.py from sw/constants.yaml -- DO NOT EDIT.\n'
            '"""Interface constants (the firmware emulator and the sim twin use these, the real robot uses params_gen.h)."""\n'
            'C = ' + pprint.pformat(c, width=110, sort_dicts=True) + '\n')


# ---------------------------------------------------------------------------------------------------- YAML in-place patch
_LINE = re.compile(r'^(?P<ind>\s*)(?P<key>[A-Za-z0-9_]+):(?P<sp>\s*)(?P<val>[^#\n]*?)(?P<tail>\s*(#.*)?)$')


def patch_yaml(text, values):
    """values: {('a','b','c'): value}. Replaces the scalar/flow value of each key path, keeps comments and layout.
    Raises KeyError for a path that does not exist (a consumer renamed a key: fix the map, never silently skip)."""
    lines = text.split('\n')
    stack = []          # [(indent, key)]
    found = set()
    for i, ln in enumerate(lines):
        m = _LINE.match(ln)
        if not m or ln.lstrip().startswith('#'):
            continue
        ind = len(m.group('ind'))
        while stack and stack[-1][0] >= ind:
            stack.pop()
        path = tuple(k for _, k in stack) + (m.group('key'),)
        if m.group('val').strip() == '':
            stack.append((ind, m.group('key')))
            continue
        for want, v in values.items():
            if path[-len(want):] == want:
                new = yval(v)
                comment = m.group('tail').strip()
                if m.group('val').strip() != new:
                    head = '%s%s: %s' % (m.group('ind'), m.group('key'), new)
                    if comment:   # keep the comment in its column when it fits
                        col = ln.index('#', len(m.group('ind')) + len(m.group('key')) + 1 + len(m.group('sp')) +
                                       len(m.group('val').rstrip()))
                        head = head + ' ' * max(2, col - len(head)) + comment
                    lines[i] = head
                found.add(want)
    missing = set(values) - found
    if missing:
        raise KeyError('keys not found: %s' % sorted('.'.join(p) for p in missing))
    return '\n'.join(lines)


def bridge_values(c):
    L, A, Pn, E, G, D = c['lift'], c['arm'], c['pan'], c['elbow'], c['gripper'], c['drive']
    b = ('bridge', 'ros__parameters')
    v = {
        b + ('lift_min',): L['min'], b + ('lift_max',): L['max'], b + ('arm_max_fallback',): A['max'],
        b + ('gripper_gap_max',): G['gap_max'], b + ('pan_servo_limit',): Pn['limit'],
        b + ('elbow_min',): E['min'], b + ('elbow_max',): E['max'],
        b + ('vmax_lift',): L['vmax'], b + ('vmax_arm',): A['vmax'], b + ('vmax_pan',): Pn['vmax'],
        b + ('vmax_elbow',): E['vmax'], b + ('max_lin',): D['max_lin'], b + ('max_ang',): D['max_ang'],
        b + ('wheel_radius',): D['wheel_radius'], b + ('track',): D['track'],
        b + ('config', 'lift_accel'): L['accel'], b + ('config', 'arm_accel'): A['accel'],
        b + ('config', 'pan_accel'): Pn['accel'], b + ('config', 'elbow_rate'): E['vmax'],
        b + ('config', 'lift_home_pos'): L['home_pos'], b + ('config', 'arm_home_pos'): A['home_pos'],
        b + ('config', 'lift_steps_per_m'): float(L['steps_per_m']),
        b + ('config', 'elbow_us_0'): E['us_at_min'], b + ('config', 'elbow_us_180'): E['us_at_max'],
        b + ('config', 'end_effector'): 0.0 if c['end_effector'] == 'so100' else 1.0,     # CONFIG 26 (PROTO 1.3)
    }
    return v


def mission_values(c):
    L, A, Pn, E, G, M, S, EL = (c['lift'], c['arm'], c['pan'], c['elbow'], c['gripper'], c['mission'], c['safety'],
                                c['elevator'])
    m = ('mission', 'ros__parameters')
    v = {
        m + ('vmax',): {'lift': L['vmax'], 'arm': A['vmax'], 'pan': Pn['vmax'], 'gripper': 0.15, 'elbow': E['vmax']},
        m + ('geometry', 'lift_min'): L['min'], m + ('geometry', 'lift_max'): L['max'],
        m + ('geometry', 'arm_max'): A['max'], m + ('geometry', 'pan_min'): -Pn['limit'],
        m + ('geometry', 'pan_max'): Pn['limit'], m + ('geometry', 'grip_max'): G['gap_max'],
        m + ('geometry', 'tcp_drop'): E['tcp_drop'], m + ('geometry', 'forearm'): E['forearm'],
        m + ('mission', 'travel_lift'): M['travel_lift'], m + ('mission', 'travel_lift_max'): M['travel_lift_max'],
        m + ('mission', 'drop_lift'): M['drop_tcp_z'] + E['tcp_drop'],
        m + ('mission', 'drop_reaches'): M['drop_reaches'], m + ('mission', 'drop_settle'): M['drop_settle'],
        m + ('mission', 'elbow_swing_lift_min'): E['swing_lift_min'],
        m + ('mission', 'elbow_stowed'): E['max'], m + ('mission', 'elbow_out'): E['min'],
        m + ('safety', 'person_slow'): S['slow_dist'], m + ('safety', 'person_hold'): S['hold_dist'],
        m + ('safety', 'hold_clear_s'): S['hold_clear_s'], m + ('safety', 'slow_fraction'): S['slow_fraction'],
        m + ('safety', 'corridor_front_x'): S['front_x'],
        m + ('safety', 'corridor_half_width'): S['corridor_half_width'],
        m + ('safety', 'corridor_slow'): S['slow_dist'], m + ('safety', 'corridor_hold'): S['hold_dist'],
        m + ('safety', 'shelf_slow_radius'): S['shelf_slow_radius'],
    }
    for k, val in EL.items():
        v[m + ('elevator', k)] = float(val)
    v[m + ('end_effector',)] = c['end_effector']
    S1 = c['so100']
    for k in ('stow_q', 'stow_cmd_q', 'stow_tol', 'grip_open', 'grip_close', 'grip_stow', 'grip_hold_min', 'hold_margin',
              'face_x_nominal', 'dock_band', 'require_lip_tag', 'sag_empty_mm', 'sag_loaded_mm', 'drop_x',
              'stage_lift_max'):
        v[m + ('so100', k)] = S1[k]
    for k, val in S1['item'].items():
        v[m + ('so100', {'max_kg_front': 'item_max_kg_front', 'max_kg_deep': 'item_max_kg_deep',
                                    # close-out CR-SO100-SIM1: the jaw axis is the item width w (across)
                                    'along_jaw_max': 'depth_size_max', 'along_jaw_min': 'depth_size_min',
                                    'across_max': 'jaw_max'}.get(k, k))] = val
    return v


def perception_values(c):
    S, M, D = c['safety'], c['mission'], c['drive']
    g = ('speed_governor', 'ros__parameters')
    return {g + ('corridor_front_x',): S['front_x'], g + ('corridor_half_width',): S['corridor_half_width'],
            g + ('corridor_slow',): S['slow_dist'], g + ('corridor_hold',): 0.0,   # CR-MECH4: HOLD is the mission's (knows the shelf goal)
            g + ('corridor_slow_v',): round(S['slow_fraction'] * D['max_lin'], 4),
            g + ('lift_crawl_z',): c['interlocks']['no_drive_lift_min']}


# ---------------------------------------------------------------------------------------------------- URDF
XACRO_BEGIN = '  <!-- BEGIN generated constants (sw/tools/gen_constants.py from sw/constants.yaml) -->'
XACRO_END = '  <!-- END generated constants -->'


def xacro_block(c):
    L, A, Pn, E, G = c['lift'], c['arm'], c['pan'], c['elbow'], c['gripper']
    props = [('lift_min', L['min']), ('lift_max', L['max']), ('lift_vmax', L['vmax']), ('arm_vmax', A['vmax']),
             ('pan_vmax', Pn['vmax']), ('elbow_min', E['min']), ('elbow_max', E['max']), ('elbow_vmax', E['vmax']),
             ('forearm', E['forearm']), ('tcp_drop', E['tcp_drop']), ('elbow_axis_sign', E['axis_sign']),
             ('grip_gap_max', G['gap_max'])]
    out = [XACRO_BEGIN]
    for k, v in props:
        out.append('  <xacro:property name="%s" value="%s"/>' % (k, fnum(v)))
    out.append(XACRO_END)
    return '\n'.join(out)


def patch_xacro(text, c):
    blk = xacro_block(c)
    if XACRO_BEGIN in text:
        text = re.sub(re.escape(XACRO_BEGIN) + r'.*?' + re.escape(XACRO_END), lambda _: blk, text, flags=re.S)
    else:
        raise KeyError('xacro: generated-constants markers missing')
    text = re.sub(r'(<xacro:arg name="arm_max" default=")[^"]*(")', lambda m: m.group(1) + fnum(c['arm']['max']) +
                  m.group(2), text)
    text = re.sub(r'(<xacro:arg name="pan_limit" default=")[^"]*(")', lambda m: m.group(1) + fnum(c['pan']['limit']) +
                  m.group(2), text)
    return text


def _set_limit(text, joint, lower=None, upper=None, velocity=None):
    m = re.search(r'<joint name="%s"[^>]*>.*?</joint>' % re.escape(joint), text, flags=re.S)
    if not m:
        raise KeyError('urdf: joint %s not found' % joint)
    blk = m.group(0)
    for attr, v in (('lower', lower), ('upper', upper), ('velocity', velocity)):
        if v is not None:
            blk = re.sub(r'(<limit[^>]*\b%s=")[^"]*(")' % attr, lambda mm: mm.group(1) + fnum(v) + mm.group(2), blk)
    return text[:m.start()] + blk + text[m.end():]


ELBOW_TAG = '<!-- elbow (generated by sw/tools/gen_constants.py; provisional until the arm CAD has it, CR-ACT5) -->'


def patch_cad_urdf(text, c):
    L, A, Pn, E, G = c['lift'], c['arm'], c['pan'], c['elbow'], c['gripper']
    text = _set_limit(text, 'lift_joint', L['min'], L['max'], L['vmax'])
    text = _set_limit(text, 'arm_joint', 0.0, A['max'], A['vmax'])
    text = _set_limit(text, 'head_pan_joint', -Pn['limit'], Pn['limit'], Pn['vmax'])
    text = _set_limit(text, 'gripper_joint', 0.0, G['gap_max'])
    # elbow: arm_link (frame = TCP at elbow 0 in the CAD export) -> elbow_joint at forearm behind the TCP (ROS +y) ->
    # forearm_link -> gripper_mount_link (forearm out along -y, tcp_drop down). The gripper chain is re-parented to
    # gripper_mount_link; at elbow 0 every gripper frame stays where the CAD put it, except tcp_drop lower.
    block = ('  %s\n'
             '  <link name="forearm_link">\n'
             '    <inertial><origin xyz="0 %s 0" rpy="0 0 0"/><mass value="0.06"/>'
             '<inertia ixx="1e-4" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-4"/></inertial>\n'
             '    <visual><origin xyz="0 %s %s" rpy="0 0 0"/><geometry><box size="0.020 %s 0.020"/></geometry>'
             '<material name="alu"/></visual>\n'
             '  </link>\n'
             '  <joint name="elbow_joint" type="revolute">\n'
             '    <parent link="arm_link"/><child link="forearm_link"/><origin xyz="0 %s 0" rpy="0 0 0"/>\n'
             '    <axis xyz="0 0 %s"/>\n'
             '    <limit lower="%s" upper="%s" effort="0.77" velocity="%s"/>\n'
             '  </joint>\n'
             '  <link name="gripper_mount_link"/>\n'
             '  <joint name="gripper_mount_joint" type="fixed">\n'
             '    <parent link="forearm_link"/><child link="gripper_mount_link"/><origin xyz="0 %s %s" rpy="0 0 0"/>\n'
             '  </joint>\n'
             '  <link name="wrist_camera_link"/>\n'
             '  <joint name="wrist_camera_link_joint" type="fixed">\n'
             '    <parent link="gripper_mount_link"/><child link="wrist_camera_link"/>'
             '<origin xyz="0 0.050 0.030" rpy="0 0 -1.570796"/>\n'
             '  </joint>\n'
             '  <link name="wrist_camera_optical_frame"/>\n'
             '  <joint name="wrist_camera_optical_frame_joint" type="fixed">\n'
             '    <parent link="wrist_camera_link"/><child link="wrist_camera_optical_frame"/>'
             '<origin xyz="0 0 0" rpy="-1.570796 0 -1.570796"/>\n'
             '  </joint>\n') % (
        ELBOW_TAG, fnum(-E['forearm'] / 2), fnum(-E['forearm'] / 2), fnum(-E['tcp_drop'] / 2), fnum(E['forearm']),
        fnum(E['forearm']), fnum(float(E['axis_sign'])), fnum(E['min']), fnum(E['max']), fnum(E['vmax']),
        fnum(-E['forearm']), fnum(-E['tcp_drop']))
    pat = re.compile(r'  ' + re.escape(ELBOW_TAG) + r'.*?wrist_camera_optical_frame_joint.*?</joint>\n', re.S)
    # Final close-out fix: integration v4 (cad/src/assembly.py robot) exports a NATIVE elbow_joint + forearm_link from the
    # arm CAD (elbow axis AT arm_link, TCP 0.130 out / 0.045 down). Inserting the provisional block as well produced duplicate
    # forearm_link / elbow_joint / wrist_camera_* elements (invalid URDF). With a native elbow: drop any stale block, patch
    # only the elbow <limit> (soft range / speed), and leave the CAD kinematics alone.
    native = pat.sub('', text)
    if re.search(r'<joint name="elbow_joint"', native):
        return _set_limit(native, 'elbow_joint', E['min'], E['max'], E['vmax'])
    if pat.search(text):
        text = pat.sub(lambda _: block, text)
    else:
        m = re.search(r'<joint name="arm_joint".*?</joint>\n', text, flags=re.S)
        if not m:
            raise KeyError('urdf: arm_joint not found')
        text = text[:m.end()] + block + text[m.end():]
    for j in ('gripper_tcp_joint', 'left_finger_joint', 'right_finger_joint'):
        text = re.sub(r'(<joint name="%s"[^>]*>\s*<parent link=")arm_link(")' % j,
                      lambda mm: mm.group(1) + 'gripper_mount_link' + mm.group(2), text)
    return text


# ---------------------------------------------------------------------------------------------------- SO-100 module
def _num(v):
    return str(int(v)) if isinstance(v, int) and not isinstance(v, bool) else fnum(float(v))


def gen_so100_yaml(c):
    S = c['so100']
    L = ['# GENERATED by sw/tools/gen_constants.py from sw/constants.yaml (so100 block) -- DO NOT EDIT.',
         '# so100_driver parameters (autocart_so100/driver.py DriverConfig). Port and calibration file are launch args.',
         'so100_driver:', '  ros__parameters:',
         '    port: /dev/autocart_so100', '    baud: 1000000', '    rate_hz: 50.0',
         '    vmax: {%s}' % ', '.join('%s: %s' % (k, fnum(float(v))) for k, v in S['vmax'].items()),
         '    accel_reg: %d' % int(S['accel_reg']),
         '    torque_limit: {%s}' % ', '.join('%s: %s' % (k, fnum(float(v))) for k, v in S['torque_limit_pct'].items()),
         '    empty_torque_limit: %s' % fnum(float(S['empty_torque_pct'])),
         '    seated_torque_limit: %s' % fnum(float(S['seated_torque_pct'])),
         '    grip_hold_torque_limit: %s' % fnum(float(S['grip_hold_torque_pct'])),
         '    stow_q: [%s]' % ', '.join(fnum(float(x)) for x in S['stow_q']),
         '    stow_tol: %s' % fnum(float(S['stow_tol'])),
         '    v_enable: [%s]' % ', '.join(fnum(float(x)) for x in S['v_enable'])]
    for k in ('v_min_run', 'v_ground_diff', 'stall_nm', 'load_trip_pct', 'load_trip_s', 'load_speed_gate', 'grip_open',
              'grip_close', 'grip_stow', 'grip_hold_min', 'r1_max_mm', 'tcp_z_max_mm', 'lift_stale_s'):
        L.append('    %s: %s' % (k, fnum(float(S[k]))))
    L.append('    load_trip_action: %s       # warn | freeze (R3, Present_Load = drive duty: set the threshold from the day-1 log)'
             % S['load_trip_action'])
    L.append('    payload_kg: %s' % fnum(float(S['item']['max_kg_front'])))
    return '\n'.join(L) + '\n'


def gen_head_yaml(c):
    Pn = c['pan']
    return '\n'.join([
        '# GENERATED by sw/tools/gen_constants.py from sw/constants.yaml (pan block) -- DO NOT EDIT.',
        '# head_driver parameters (autocart_so100/head_driver.py HeadConfig), elec rev C10: STS3215 7.4 V on its own bus.',
        'head_driver:', '  ros__parameters:',
        '    port: %s' % Pn['port'], '    baud: %d' % int(Pn['baud']), '    rate_hz: 50.0',
        '    servo_id: %d' % int(Pn['servo_id']), '    limit: %s' % fnum(float(Pn['limit'])),
        '    vmax: %s' % fnum(float(Pn['vmax'])), '    accel_reg: %d' % int(Pn['accel_reg']),
        '    center_ticks: %d' % int(Pn['center_ticks']), '    direction: %d' % int(Pn['direction']),
        '    torque_limit_pct: %s' % fnum(float(Pn['torque_limit_pct'])),
        '    supply_v: [%s]' % ', '.join(fnum(float(x)) for x in Pn['supply_V'])]) + '\n'


def gen_so100_py(c):
    S = c['so100']
    t = lambda v: '(%s)' % ', '.join(fnum(float(x)) for x in v)  # noqa: E731
    I = S['item']
    return ('# GENERATED by sw/tools/gen_constants.py from sw/constants.yaml (so100 block) -- DO NOT EDIT.\n'
            '"""SO-100 module constants shared by the chains, the driver, the calibration jig and the mission (one source)."""\n'
            'END_EFFECTOR = %r\n' % c['end_effector'] +
            'STOW_Q = %s        # contact pose on the deck rest (= spec.SO100_STOW_Q_RAD, jig pose A)\n' % t(S['stow_q']) +
            'STOW_CMD_Q = %s    # commanded stow (= spec.SO100_STOW_CMD_Q_RAD)\n' % t(S['stow_cmd_q']) +
            'STOW_TOL = %s\n' % fnum(float(S['stow_tol'])) +
            'ITEM_MAX_KG_FRONT, ITEM_MAX_KG_DEEP = %s, %s\n' % (fnum(float(I['max_kg_front'])), fnum(float(I['max_kg_deep']))) +
            'ALONG_JAW_MM = (%s, %s)\n' % (fnum(1000.0 * I['along_jaw_min']), fnum(1000.0 * I['along_jaw_max'])) +
            'ACROSS_MAX_MM = %s\n' % fnum(1000.0 * I['across_max']) +
            'DOCK_BAND_MM = (%s, %s)\n' % tuple(fnum(1000.0 * x) for x in S['dock_band']) +
            'SAG_EMPTY_MM = %s\n' % t(S['sag_empty_mm']) +
            'SAG_LOADED_MM = %s\n' % t(S['sag_loaded_mm']) +
            'GRIP_HOLD_TORQUE_PCT = %s\n' % fnum(float(S['grip_hold_torque_pct'])) +
            'R1_MAX_MM, TCP_Z_MAX_MM = %s, %s\n' % (fnum(float(S['r1_max_mm'])), fnum(float(S['tcp_z_max_mm']))))


def spec_values(path=P_SPEC, names=('SO100_STOW_Q_RAD', 'SO100_STOW_CMD_Q_RAD', 'SO100_ITEM_MAX_KG', 'SO100_DOCK_BAND_MM')):
    """Latest top-level literal assignment of each name in cad/src/spec.py (ast, nothing executed). {} without the spec."""
    import ast
    if not os.path.exists(path):
        return {}
    out = {}
    for node in ast.parse(open(path).read()).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name) and \
                node.targets[0].id in names:
            v = node.value
            if isinstance(v, ast.Call) and getattr(v.func, 'id', '') == 'dict':
                try:
                    out[node.targets[0].id] = {k.arg: ast.literal_eval(k.value) for k in v.keywords}
                except ValueError:
                    pass
                continue
            try:
                out[node.targets[0].id] = ast.literal_eval(v)
            except ValueError:
                pass
    return out


def spec_check(c, sv):
    """so100 block vs cad/src/spec.py (rev 3: stow contact / command pose, item rule, dock band)."""
    S = c['so100']
    close = lambda a, b: len(a) == len(b) and all(abs(float(x) - float(y)) < 1e-6 for x, y in zip(a, b))  # noqa: E731
    if 'SO100_STOW_Q_RAD' in sv:
        assert close(S['stow_q'], sv['SO100_STOW_Q_RAD']), 'so100.stow_q %s != spec SO100_STOW_Q_RAD %s' % (
            S['stow_q'], sv['SO100_STOW_Q_RAD'])
    if 'SO100_STOW_CMD_Q_RAD' in sv:
        assert close(S['stow_cmd_q'], sv['SO100_STOW_CMD_Q_RAD']), 'so100.stow_cmd_q != spec SO100_STOW_CMD_Q_RAD'
    if 'SO100_ITEM_MAX_KG' in sv:
        k = sv['SO100_ITEM_MAX_KG']
        assert S['item']['max_kg_front'] <= k['front_row_le_100mm'] + 1e-9, 'R5 front-row mass above spec'
        assert S['item']['max_kg_deep'] <= k['deep_row_100_150mm'] + 1e-9, 'R5 deep-row mass above spec'
    if 'SO100_DOCK_BAND_MM' in sv:
        lo, hi = sv['SO100_DOCK_BAND_MM']
        assert 1000.0 * S['dock_band'][0] >= lo - 1e-6 and 1000.0 * S['dock_band'][1] <= hi + 1e-6, \
            'R8 dock band %s wider than spec %s mm' % (S['dock_band'], (lo, hi))


def gen_end_effector(c):
    W = c['wrist_camera']
    return ('# GENERATED by sw/tools/gen_constants.py from sw/constants.yaml -- DO NOT EDIT.\n'
            '# The end-effector module the launch files bring up (so100 | elbow). Switch modules with\n'
            '# sw/tools/switch_module.sh so100|elbow (edits sw/constants.yaml, regenerates, rebuilds); there is no launch override.\n'
            'end_effector: %s\n'
            '# wrist camera of the fitted module (optional: nothing waits for it; wrist_camera:=false drops the node)\n'
            'wrist_camera: %s\n'
            'wrist_camera_device: %s\n'
            'wrist_camera_image_size: [%d, %d]\n'
            'wrist_camera_fps: %d\n' % (c['end_effector'], 'true' if W['enabled'][c['end_effector']] else 'false', W['device'],
                                         int(W['image_size'][0]), int(W['image_size'][1]), int(W['fps'])))


WRIST_TAG = '<!-- SO-100 wrist camera (generated by sw/tools/gen_constants.py from constants.yaml wrist_camera.so100_frame) -->'


def so100_wrist_frames(text, c):
    """(Re)insert wrist_camera_link + wrist_camera_optical_frame on so100_gripper when the so100 wrist camera is enabled."""
    text = re.sub(r'  ' + re.escape(WRIST_TAG) + r'.*?wrist_camera_optical_frame_joint.*?</joint>\n', '', text, flags=re.S)
    W = c['wrist_camera']
    if not W['enabled']['so100']:
        return text
    if re.search(r'<link name="wrist_camera_link"', text):
        raise KeyError('so100 urdf: a wrist_camera_link outside the generated block')
    F = W['so100_frame']
    blk = ('  ' + WRIST_TAG + '\n'
           '  <link name="wrist_camera_link"/>\n'
           '  <joint name="wrist_camera_link_joint" type="fixed">\n'
           '    <parent link="so100_gripper"/><child link="wrist_camera_link"/><origin xyz="%s %s %s" rpy="%s %s %s"/>\n'
           '  </joint>\n'
           '  <link name="wrist_camera_optical_frame"/>\n'
           '  <joint name="wrist_camera_optical_frame_joint" type="fixed">\n'
           '    <parent link="wrist_camera_link"/><child link="wrist_camera_optical_frame"/><origin xyz="0 0 0" rpy="-1.570796 0 -1.570796"/>\n'
           '  </joint>\n') % tuple(fnum(float(v)) for v in list(F['xyz']) + list(F['rpy']))
    i = text.rindex('</robot>')
    return text[:i] + blk + text[i:]


# B_final 1.1 mount: pan axis at CAD (41 + r, -110), SO-100 base bottom z_arm + 132, base frame axes = ROS base axes;
# the CAD URDF's arm_link sits at CAD (260 + r, -110, z_arm) -> fixed joint arm_link -> so100_base, ROS metres.
SO100_MOUNT_XYZ = (0.0, (260.0 - (41.0 - 45.2)) / 1000.0, 0.132)
SO100_TCP = (-0.017, -0.088, 0.0)        # in so100_gripper (so100_kin.TCP_GRIP)
ELBOW_CHAIN = ('forearm_link', 'gripper_tcp', 'gripper_gap_link', 'left_finger_link', 'right_finger_link',
               'wrist_camera_link', 'wrist_camera_optical_frame')
SO100_TAG = '<!-- SO-100 module (generated by sw/tools/gen_constants.py: vendor so100.urdf, B_final mount) -->'


SO100_CAD_MARK = 'GENERATED by cad/src/assembly.py with END_EFFECTOR=so100'


def patch_cad_urdf_so100(text, c):
    """CAD-generated SO-100 URDF: software limits of the shared joints only (no elbow / gripper_joint in this variant)."""
    L, A, Pn = c['lift'], c['arm'], c['pan']
    text = _set_limit(text, 'lift_joint', L['min'], L['max'], L['vmax'])
    text = _set_limit(text, 'arm_joint', 0.0, A['max'], A['vmax'])
    text = _set_limit(text, 'head_pan_joint', -Pn['limit'], Pn['limit'], Pn['vmax'])
    if re.search(r'<joint name="(elbow_joint|gripper_joint)"', re.sub(r'<!--.*?-->', '', text, flags=re.S)):
        raise KeyError('so100 urdf: elbow chain present in the CAD so100 export')
    return text


def so100_urdf(cad_text, c, vendor=P_SO100_VENDOR):
    import xml.etree.ElementTree as ET
    t = cad_text
    for ln in ELBOW_CHAIN:                       # the elbow module's links and the joints that carry them
        t = re.sub(r'\s*<link name="%s"\s*/>' % ln, '', t)
        t = re.sub(r'\s*<link name="%s">.*?</link>' % ln, '', t, flags=re.S)
        t = re.sub(r'\s*<joint name="[^"]*"[^>]*>\s*<parent link="[^"]*"\s*/>\s*<child link="%s"\s*/>.*?</joint>' % ln,
                   '', t, flags=re.S)
    t = re.sub(r'\s*<joint name="(elbow_joint|gripper_joint|gripper_tcp_joint|left_finger_joint|right_finger_joint|'
               r'wrist_camera_link_joint|wrist_camera_optical_frame_joint)".*?</joint>', '', t, flags=re.S)
    t = re.sub(r'\s*<collision name="elbow_yoke">.*?</collision>', '', t, flags=re.S)
    if re.search(r'"(elbow_joint|forearm_link|gripper_joint)"', re.sub(r'<!--.*?-->', '', t, flags=re.S)):
        raise KeyError('so100 urdf: elbow chain not fully removed')
    t = t.replace('<robot name="autocart">', '<robot name="autocart_so100">', 1)
    t = t.replace('<!--', '<!--\n  END_EFFECTOR = so100 VARIANT of the CAD URDF (sw/tools/gen_constants.py): elbow_joint, '
                  'forearm, gripper_joint,\n  fingers and wrist camera removed; the SO-100 (vendor URDF, Apache-2.0, '
                  'meshes/so100/) on a fixed joint at the stage\n  carrier (arm_link). arm_link visuals are still the '
                  'REV5.1 carrier until CAD-1 lands.\n', 1)
    root = ET.parse(vendor).getroot()
    vmax = c['so100']['vmax']
    out = ['  ' + SO100_TAG,
           '  <material name="so100_printed"><color rgba="1.0 0.82 0.12 1"/></material>',
           '  <material name="so100_servo"><color rgba="0.1 0.1 0.1 1"/></material>',
           '  <joint name="so100_mount_joint" type="fixed">',
           '    <parent link="arm_link"/><child link="so100_base"/><origin xyz="%s %s %s" rpy="0 0 0"/>'
           % tuple(fnum(v) for v in SO100_MOUNT_XYZ), '  </joint>']
    for L in root.findall('link'):
        name = 'so100_' + L.get('name')
        inn = L.find('inertial')
        m = float(inn.find('mass').get('value'))
        com = inn.find('origin').get('xyz')
        if L.get('name') == 'base':
            m, com = 0.15, '0 -0.025 0.035'          # vendor 1.0 kg is a placeholder (robot_b SO_BASE_MASS)
        I = inn.find('inertia').attrib
        out.append('  <link name="%s">' % name)
        out.append('    <inertial><origin xyz="%s" rpy="0 0 0"/><mass value="%s"/><inertia ixx="%s" ixy="%s" ixz="%s" '
                   'iyy="%s" iyz="%s" izz="%s"/></inertial>' % (com, fnum(m), I['ixx'], I['ixy'], I['ixz'], I['iyy'],
                                                               I['iyz'], I['izz']))
        for v in L.findall('visual'):
            mesh = os.path.basename(v.find('geometry/mesh').get('filename'))
            mat = 'so100_servo' if 'Motor' in mesh else 'so100_printed'
            out.append('    <visual><geometry><mesh filename="package://autocart_description/meshes/so100/%s"/>'
                       '</geometry><material name="%s"/></visual>' % (mesh, mat))
        for col in L.findall('collision'):
            mesh = os.path.basename(col.find('geometry/mesh').get('filename'))
            out.append('    <collision><geometry><mesh filename="package://autocart_description/meshes/so100/%s"/>'
                       '</geometry></collision>' % mesh)
        out.append('  </link>')
    for J in root.findall('joint'):
        n = J.get('name')
        o, lim = J.find('origin'), J.find('limit')
        out.append('  <joint name="so100_%s" type="%s">' % (n, J.get('type')))
        out.append('    <parent link="so100_%s"/><child link="so100_%s"/><origin xyz="%s" rpy="%s"/>' % (
            J.find('parent').get('link'), J.find('child').get('link'), o.get('xyz'), o.get('rpy')))
        out.append('    <axis xyz="%s"/>' % J.find('axis').get('xyz'))
        out.append('    <limit lower="%s" upper="%s" effort="2.94" velocity="%s"/>' % (
            lim.get('lower'), lim.get('upper'), fnum(float(vmax[n]))))
        out.append('  </joint>')
    out += ['  <link name="gripper_tcp"/>',
            '  <joint name="gripper_tcp_joint" type="fixed">',
            '    <parent link="so100_gripper"/><child link="gripper_tcp"/><origin xyz="%s %s %s" rpy="0 0 0"/>'
            % tuple(fnum(v) for v in SO100_TCP), '  </joint>']
    m = re.search(r'<joint name="arm_joint".*?</joint>\n', t, flags=re.S)
    if not m:
        raise KeyError('so100 urdf: arm_joint not found')
    return t[:m.end()] + '\n'.join(out) + '\n' + t[m.end():]


# ---------------------------------------------------------------------------------------------------- driver
def plan(c):
    """-> list of (path, new_text)"""
    out = [(P_FW, gen_fw(c)), (P_PY, gen_py(c))]
    with open(P_BRIDGE) as f:
        out.append((P_BRIDGE, patch_yaml(f.read(), bridge_values(c))))
    with open(P_MISSION) as f:
        out.append((P_MISSION, patch_yaml(f.read(), mission_values(c))))
    with open(P_PERC) as f:
        out.append((P_PERC, patch_yaml(f.read(), perception_values(c))))
    with open(P_XACRO) as f:
        out.append((P_XACRO, patch_xacro(f.read(), c)))
    with open(P_URDF) as f:
        cad = patch_cad_urdf(f.read(), c)
    out.append((P_URDF, cad))
    # integration v5 CR 4 (close-out 2026-11-23): autocart_so100.urdf is GENERATED BY THE CAD (assembly.py, END_EFFECTOR so100,
    # stage robot) with the real module visuals; only patch its software limits, like the elbow URDF. The rebuild from
    # autocart.urdf (so100_urdf) is the fallback for a tree without the CAD export.
    so_cad = open(P_URDF_SO100).read() if os.path.exists(P_URDF_SO100) else ''
    if SO100_CAD_MARK in so_cad:
        out.append((P_URDF_SO100, so100_wrist_frames(patch_cad_urdf_so100(so_cad, c), c)))
    else:
        out.append((P_URDF_SO100, so100_wrist_frames(so100_urdf(cad, c), c)))
    out.append((P_SO100, gen_so100_yaml(c)))
    out.append((P_HEAD, gen_head_yaml(c)))
    out.append((P_EE, gen_end_effector(c)))
    out.append((P_SO100_PY, gen_so100_py(c)))
    return out


def sanity(c):
    tmc_sanity(c)
    E, A = c['elbow'], c['arm']
    assert 0.0 <= E['min'] < E['max'] <= math.pi + 1e-4, 'elbow range'
    assert E['vmax'] <= math.radians(150) + 1e-3 and E['accel'] <= 10.0 + 1e-9, 'elbow ramp (actuators R-E4)'
    assert A['vmax'] <= A['vmax_cap'] and c['lift']['vmax'] <= c['lift']['vmax_cap'], 'speed above its cap'
    assert c['lift']['max'] <= 0.9716 + 1e-9, 'lift soft max above the top stop (spec fix list)'
    L = c['lift']
    # steps/m = 200 full steps x 8 microsteps (TMC2209 MS1 = MS2 = GND) / lead
    assert abs(L['steps_per_m'] - 1600.0 / (L['lead_mm'] / 1000.0)) < 1e-6, 'lift steps_per_m != 1600 / lead'
    assert L['home_fast'] <= L['vmax'] + 1e-9 and 0.01 <= L['accel'] <= 0.2, 'lift home_fast / accel (CONFIG 4 range)'
    # whip ceiling ~600 rpm (decision_lift.md): the cap may never exceed it. TR8x8 cap is 0.050 (375 rpm): no faster
    # on 12 V (sim/reports/lift_tr8x8.md, 80 mm/s rejected on back-EMF)
    rpm_cap = L['vmax_cap'] * 1000.0 / L['lead_mm'] * 60.0
    assert rpm_cap <= 600.0 + 1e-6, 'lift vmax_cap %.0f rpm above the 600 rpm whip ceiling' % rpm_cap
    for r in c['mission']['drop_reaches']:
        assert 0.0 <= r <= A['max'], 'drop reach outside the arm range'
    assert c['interlocks']['tilt_deg'] < c['interlocks']['tilt_travel_deg']
    assert c['end_effector'] in END_EFFECTORS, 'end_effector must be one of %s' % (END_EFFECTORS,)
    S = c['so100']
    assert S['torque_limit_pct']['shoulder_pan'] <= 35.0 + 1e-9, 'R4: pan torque limit 35 %'
    assert S['empty_torque_pct'] <= 50.0 + 1e-9 and S['r1_max_mm'] <= 230.0 + 1e-9, 'R3 / R1'
    # R5 rev 3 (so100_on_stage.md s1/s3): 0.25 kg front row / 0.05 kg deep row (0.30 / 0.08 withdrawn)
    assert S['item']['max_kg_front'] <= 0.25 + 1e-9 and S['item']['max_kg_deep'] <= 0.05 + 1e-9, 'R5 item rule rev 3'
    assert 0.0 < S['item']['along_jaw_min'] < S['item']['along_jaw_max'] <= 0.060 + 1e-9, 'item d inside the verified chain envelope'
    assert S['item']['across_max'] <= 0.060 + 1e-9, 'item w = jaw axis (CR-SO100-SIM1): capture +-5 mm at 60 mm'
    # R8 rev 3: band -10..+5 mm (the tag itself has ~10 mm error); chains.ENVELOPE shift is the same band
    lo, hi = S['dock_band']
    assert -0.010 - 1e-9 <= lo < 0.0 < hi <= 0.005 + 1e-9, 'R8 dock band rev 3 (-10..+5 mm)'
    assert S['v_enable'][1] <= 13.8 + 1e-9, 'gate G3'
    Pn = c['pan']                                    # elec rev C10 head servo (7.4 V STS3215, own bus)
    assert Pn['servo_id'] not in range(1, 7), 'pan.servo_id must not alias an SO-100 arm ID (1-6)'
    assert Pn['supply_V'][1] <= 8.4 + 1e-9, 'pan.supply_V: the 7.4 V servo window'
    assert Pn['direction'] in (1, -1) and 0 < Pn['torque_limit_pct'] <= 100, 'pan.direction / torque_limit_pct'
    assert S['load_trip_action'] in ('warn', 'freeze'), 'load_trip_action warn | freeze'
    assert S['grip_hold_torque_pct'] <= S['torque_limit_pct']['gripper'], 'gripper hold torque above the close torque'
    for k in ('sag_empty_mm', 'sag_loaded_mm'):
        assert len(S[k]) == 2 and all(0.0 <= v <= 20.0 for v in S[k]), '%s: [front, deep] within the verified 0..20 mm' % k
    I = S['item']
    assert I['height_max'] - max(S['sag_loaded_mm']) / 1000.0 >= I['height_min'] + 1e-9, 'height_max - sag leaves no item'
    assert I['height_max'] <= 0.120 + 1e-9, 'item height + loaded sag above the verified 120 mm'
    for a, b in zip(S['stow_q'], S['stow_cmd_q']):
        assert abs(a - b) <= 0.02 + 1e-9, 'stow_cmd_q is a small preload past stow_q'
    for x in S['drop_x']:
        assert 0.150 - 1e-9 <= x <= 0.290 + 1e-9, 'drop x outside the verified 150..290 mm'
    W = c['wrist_camera']
    assert W['required'] is False, 'wrist_camera.required must stay false: the mission runs without it (head cam + sag offset)'
    assert set(W['enabled']) == set(END_EFFECTORS), 'wrist_camera.enabled needs one flag per module'
    assert len(W['so100_frame']['xyz']) == 3 and len(W['so100_frame']['rpy']) == 3, 'wrist_camera.so100_frame xyz / rpy'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true', help='exit 1 if any consumer is out of date; write nothing')
    ap.add_argument('--constants', default=SRC)
    a = ap.parse_args(argv)
    c = load(a.constants)
    sanity(c)
    spec_check(c, spec_values())
    stale = []
    for path, new in plan(c):
        old = open(path).read() if os.path.exists(path) else None
        if old != new:
            stale.append(os.path.relpath(path, ROOT))
            if not a.check:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, 'w') as f:
                    f.write(new)
    if a.check:
        if stale:
            print('STALE (run sw/tools/gen_constants.py):', ', '.join(stale))
            return 1
        print('constants: all consumers up to date')
        return 0
    print('written: %s' % (', '.join(stale) if stale else 'nothing (all up to date)'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
