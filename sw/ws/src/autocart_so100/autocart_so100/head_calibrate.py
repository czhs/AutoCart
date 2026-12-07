"""head_calibrate: read the head pan servo, or make the present pose head_pan_joint = 0 (head_driver stopped).

  head_calibrate                 id, voltage, present ticks / rad, Homing_Offset
  head_calibrate center --yes    camera pointed along CAD +X by hand: write Homing_Offset (EEPROM) so that the
                                 present position reads center_ticks (2048, sw/constants.yaml pan.center_ticks)
"""
import argparse
import sys

from . import sts
from .head_driver import HeadConfig, ticks_to_rad


def _read(bus, sid, name):
    a, n = sts.CT[name]
    data, _ = bus.read(sid, a, n)
    return sts.decode_sign(name, sts.from_le(data))


def _write(bus, sid, name, value):
    a, n = sts.CT[name]
    bus.write(sid, a, sts.le(sts.encode_sign(name, value), n))


def run(bus, sid, center=False, yes=False, center_ticks=2048, out=print):
    cfg = HeadConfig(servo_id=sid, center_ticks=center_ticks)
    pos, ofs = _read(bus, sid, 'Present_Position'), _read(bus, sid, 'Homing_Offset')
    out('id %d: %.1f V, present %d ticks = %.3f rad, Homing_Offset %d'
        % (sid, _read(bus, sid, 'Present_Voltage') / 10.0, pos, ticks_to_rad(pos, cfg), ofs))
    if not center:
        return 0
    new = ofs + pos - center_ticks                    # Present = raw - Homing_Offset (STS3215)
    if not yes:
        out('would write Homing_Offset %d (re-run with --yes)' % new)
        return 1
    _write(bus, sid, 'Torque_Enable', 0)
    _write(bus, sid, 'Lock', 0)
    _write(bus, sid, 'Homing_Offset', new)
    _write(bus, sid, 'Lock', 1)
    out('Homing_Offset %d written; present now %d ticks' % (new, _read(bus, sid, 'Present_Position')))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', default='/dev/autocart_head')
    ap.add_argument('--id', type=int, default=7)
    ap.add_argument('--center-ticks', type=int, default=2048)
    ap.add_argument('cmd', nargs='?', choices=['read', 'center'], default='read')
    ap.add_argument('--yes', action='store_true')
    a = ap.parse_args(argv)
    bus = sts.SerialBus(a.port, 1000000, timeout=0.05)
    try:
        return run(bus, a.id, a.cmd == 'center', a.yes, a.center_ticks)
    finally:
        bus.close()


if __name__ == '__main__':
    sys.exit(main())
