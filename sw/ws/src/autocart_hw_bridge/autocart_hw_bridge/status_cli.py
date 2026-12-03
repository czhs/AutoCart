"""`ros2 run autocart_hw_bridge status`: one line per change of /autocart/status, answering "why won't it move?".

  ARMED  drive=NAV  link ok rtt 3.1 ms  crc esp/host 0/0  gaps 0  cfg ok  hb ok  batt 12.4 V
         homed: lift arm pan   moving: lift   faults: -   refusal: -
"""
import math

import rclpy
from rclpy.node import Node

from autocart_interfaces.msg import RobotStatus

MODES = {0: 'BOOT', 1: 'DISARMED', 2: 'HOMING', 3: 'ARMED', 4: 'ESTOP', 5: 'FAULT', 255: 'LINK_LOST'}
DRIVE = {0: 'NONE', 1: 'NAV', 2: 'TELEOP'}


def short(names):
    return ' '.join(n.replace('_joint', '').replace('head_', '') for n in names) or '-'


def format_status(m):
    rtt = '-' if math.isnan(m.link_rtt_ms) else '%.1f ms' % m.link_rtt_ms
    l1 = '%-9s drive=%-6s link %s rtt %s  crc esp/host %d/%d  gaps %d  cfg %s  hb %s  batt %.1f V  fw %s' % (
        MODES.get(m.mode, m.mode), DRIVE.get(m.drive_source, m.drive_source), 'ok' if m.link_ok else 'DOWN', rtt,
        m.rx_crc_errors_esp, m.rx_crc_errors_host, m.rx_seq_gaps_host, 'ok' if m.config_ok else 'MISSING',
        'ok' if m.heartbeat_ok else 'LOST', m.battery_voltage, m.firmware or '?')
    l2 = '          homed: %s   moving: %s   faults: %s   estop: %s   cliff_override: %s   refusal: %s' % (
        short(m.homed_joints), short(m.moving_joints), ' '.join(m.active_faults) or '-', m.estop,
        m.cliff_override, m.last_refusal or '-')
    return l1 + '\n' + l2


class StatusCli(Node):
    def __init__(self):
        super().__init__('autocart_status_cli')
        self.prev = None
        self.create_subscription(RobotStatus, '/autocart/status', self.cb, 10)

    def cb(self, m):
        key = (m.mode, m.drive_source, m.link_ok, m.config_ok, m.heartbeat_ok, tuple(m.active_faults),
               tuple(m.homed_joints), tuple(m.moving_joints), m.estop, m.cliff_override, m.last_refusal)
        if key != self.prev:
            self.prev = key
            print(format_status(m), flush=True)


def main(args=None):
    rclpy.init(args=args)
    n = StatusCli()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
