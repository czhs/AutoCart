"""Executable `autocart_sim` (CONTRACT 3): MuJoCo world + ESP32 side (emulator or FIL) + lidar + camera."""
import os
import sys

from .gl_setup import setup_headless_gl


def main(args=None):
    gl = setup_headless_gl(os.environ.get('AUTOCART_SIM_GL', '1') != '0')   # before any `import mujoco`
    import rclpy
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

    from .runtime import AutocartSim

    rclpy.init(args=args)
    sim = AutocartSim(gl_info=gl)
    ex = MultiThreadedExecutor(num_threads=3)
    for n in sim.nodes():
        ex.add_node(n)
    sim.start()
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        sim.shutdown()
        for n in sim.nodes():
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
