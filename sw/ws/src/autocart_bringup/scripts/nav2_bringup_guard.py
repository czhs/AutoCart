#!/usr/bin/env python3
"""nav2_bringup_guard: finish a Nav2 bring-up that the Humble lifecycle_manager lost.

Under FastDDS a node can execute a change_state request but fail to send the response ('failed to send response to
/<node>/change_state (timeout)') when the manager's response reader is not matched yet. The Humble lifecycle_manager
then waits forever with the remaining nodes inactive: no Nav2, a failed demo start. Seen in 1 of 5 solo launches and
4 of 20 batch launches (sim/reports/mechanisms.md rev B).

The guard starts with the manager. If every node in node_names is ACTIVE within grace_s it exits 0 and does nothing.
Otherwise it drives each node to ACTIVE itself (configure if UNCONFIGURED, then activate), each call with its own
timeout, retrying until give_up_s. Idempotent: it only asks for the next transition of the state the node reports.
Wall clock only (works with use_sim_time). Exit 0 = all active, 1 = gave up (the operator page shows Nav2 down).
"""
import sys
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState

DEFAULT_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother',
                 'collision_monitor']


def _call(node, cli, req, timeout):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result() if fut.done() else None


def main():
    rclpy.init()
    node = rclpy.create_node('nav2_bringup_guard')
    names = list(node.declare_parameter('node_names', DEFAULT_NODES).value)
    grace = float(node.declare_parameter('grace_s', 15.0).value)
    give_up = float(node.declare_parameter('give_up_s', 90.0).value)
    call_timeout = float(node.declare_parameter('call_timeout_s', 3.0).value)
    log = node.get_logger()
    get = {n: node.create_client(GetState, '/%s/get_state' % n) for n in names}
    chg = {n: node.create_client(ChangeState, '/%s/change_state' % n) for n in names}

    def states():
        out = {}
        for n in names:
            r = _call(node, get[n], GetState.Request(), call_timeout)
            out[n] = None if r is None else r.current_state.id
        return out

    t0 = time.monotonic()
    rc, acted = 1, False
    while time.monotonic() - t0 < give_up:
        st = states()
        if all(s == State.PRIMARY_STATE_ACTIVE for s in st.values()):
            rc = 0
            break
        if time.monotonic() - t0 >= grace:
            if not acted:
                log.warning('Nav2 not active after %.0f s (%s): finishing the bring-up' % (
                    grace, ', '.join('%s=%s' % (n, s) for n, s in st.items())))
                acted = True
            # same order as the manager: configure every UNCONFIGURED node first, activate only once none is left
            want = State.PRIMARY_STATE_UNCONFIGURED if State.PRIMARY_STATE_UNCONFIGURED in st.values() \
                else State.PRIMARY_STATE_INACTIVE
            tid = Transition.TRANSITION_CONFIGURE if want == State.PRIMARY_STATE_UNCONFIGURED \
                else Transition.TRANSITION_ACTIVATE
            for n in names:
                if st[n] != want:
                    continue
                req = ChangeState.Request()
                req.transition.id = tid
                r = _call(node, chg[n], req, call_timeout)
                log.info('%s: transition %d -> %s' % (n, tid, 'ok' if (r and r.success) else 'no answer / failed'))
        time.sleep(1.0)
    if rc == 0 and acted:
        log.warning('Nav2 bring-up finished by the guard after %.0f s' % (time.monotonic() - t0))
    elif rc != 0:
        log.error('Nav2 still not active after %.0f s: restart the bringup' % give_up)
    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
