"""fake_esp32: the ESP32 emulator on a pty with an ideal kinematic world (no MuJoCo, no ROS).

Bench use: run the real bridge without a robot (`ros2 launch autocart_hw_bridge fake_robot.launch.py`), and the
hw_bridge launch tests. Signals: SIGUSR1 toggles the e-stop (VSW 0 V <-> 12.6 V), SIGUSR2 = cliff drop on/off.
"""
import argparse
import signal
import sys
import time

from .emulator import Esp32Emulator, KinematicHardware
from .pty_link import PtyLink


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--link', default='/tmp/autocart_esp32_fake')
    ap.add_argument('--rate', type=float, default=500.0)
    ap.add_argument('--arm-max', type=float, default=0.339)
    # defaults = spec baseline: SER0044 pan servo, SER0044 elbow (PROTO 1.2 axis 3), no thermal.
    # --stepper-pan gives the contract v1.1 head (NEMA 17 pan with home switch); --no-elbow drops axis 3.
    ap.add_argument('--no-elbow', action='store_true')
    ap.add_argument('--stepper-pan', action='store_true')
    args, _ = ap.parse_known_args(argv)

    t0 = time.monotonic()
    clock = lambda: int((time.monotonic() - t0) * 1e6) + 1   # noqa: E731
    link = PtyLink(args.link)
    hw = KinematicHardware(clock)
    log = lambda s: print('[fake_esp32] ' + s, flush=True)   # noqa: E731
    pan_servo = not args.stepper_pan
    emu = Esp32Emulator(hw, link.write, arm_max=args.arm_max, elbow_fitted=not args.no_elbow,
                        pan_servo=pan_servo, thermal_fitted=False, log=log,
                        pan_limit=2.0420 if pan_servo else 2.967)

    def toggle_estop(*_):
        hw.vsw_mV = 0 if hw.vsw_mV > 0 else 12600
        log('VSW -> %d mV' % hw.vsw_mV)

    def toggle_cliff(*_):
        hw.cliff_mm = 67 if hw.cliff_mm != 67 else 250
        log('cliff -> %d mm' % hw.cliff_mm)

    signal.signal(signal.SIGUSR1, toggle_estop)
    signal.signal(signal.SIGUSR2, toggle_cliff)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    log('emulating ESP32 on %s -> %s' % (args.link, link.slave_name))
    period = 1.0 / args.rate
    nxt = time.monotonic()
    try:
        while not stop:
            data = link.read()
            if data:
                emu.feed(data)
            emu.tick()
            nxt += period
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()
    finally:
        link.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
