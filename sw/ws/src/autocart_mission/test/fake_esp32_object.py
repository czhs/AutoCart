"""Bench helper (test only): autocart_hw_bridge.fake_esp32 with an object between the fingers.

  python3 fake_esp32_object.py --object 0.05 [fake_esp32 args...]

The emulator's KinematicHardware already models `grip_object_gap` (the gripper stops on it and reports GRIP_CONTACT);
fake_esp32 just has no command-line option for it yet (change request to hw_bridge). This wrapper sets it, so the bench
integration can run VERIFY-ok -> RETRACT -> LOWER -> DROP on the real bridge. Remove it once fake_esp32 has --object.
"""
import sys

from autocart_hw_bridge import fake_esp32


def main():
    argv = sys.argv[1:]
    width = None
    if '--object' in argv:
        i = argv.index('--object')
        width = float(argv[i + 1])
        del argv[i:i + 2]
    cls = fake_esp32.KinematicHardware
    orig = cls.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        self.grip_object_gap = width
    cls.__init__ = init
    print('[fake_esp32_object] object width %s' % width, flush=True)
    return fake_esp32.main(argv)


if __name__ == '__main__':
    sys.exit(main())
