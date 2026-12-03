"""SO-100 "seated" interlock in the bridge (elec rev C8, 2026-11-23). Pure Python, no ROS: unit-tested on its own.

The SO100_STOWED lever switch is deleted. "Stowed" (= seated on the deck rest) is the so100 driver's flag: every arm
joint within so100.stow_tol of so100.stow_q, read from the STS3215 encoders, published in /so100/status (JSON keys
`stowed` and `seated`, 5 Hz). The bridge turns it into the two interlocks the switch used to give the firmware:

  * seated (and the status fresh): CMD flag TCP_CLEAR is set, so the firmware's R9 lets the lift move UP;
  * not seated, or no fresh status (driver dead, laptop USB to the arm unplugged): wheel speeds are forced to 0 (the
    base never drives with the arm off its rest) and TCP_CLEAR stays clear (the lift never moves up). Lowering, the
    stage, the head and the arm itself are not affected (the mission's chains need them to get back onto the rest).

`so100_seated_interlock: false` (bench / SIL with no so100 driver) turns the gate off: wheels pass and TCP_CLEAR is set
(= "assume seated"); never on the robot with the arm fitted.

The mission checks the same flag (from the joint encoders) before every drive, nudge and stage HOME; this is the
second, independent line, close to the wire.
"""
import json

from . import protocol as P


class So100Gate:
    def __init__(self, stale_s=0.5, enabled=True):
        self.stale_s = float(stale_s)
        self.enabled = bool(enabled)
        self.t = None              # monotonic time of the last /so100/status
        self.seated = False

    def on_status(self, text, now):
        """Feed one /so100/status JSON string (std_msgs/String.data)."""
        try:
            d = json.loads(text)
        except (TypeError, ValueError):
            return
        if not isinstance(d, dict):
            return
        self.seated = bool(d.get('stowed', d.get('seated', False)))
        self.t = now

    def seated_fresh(self, now):
        return self.t is not None and now - self.t <= self.stale_s and self.seated

    def apply(self, now, wl, wr, flags):
        """-> (wl, wr, flags, blocked). blocked = a non-zero wheel command was zeroed."""
        if not self.enabled:      # interlock off (bench / SIL without an so100 driver, or the elbow module): assume seated
            return wl, wr, flags | P.FLAG_TCP_CLEAR, False
        if self.seated_fresh(now):
            return wl, wr, flags | P.FLAG_TCP_CLEAR, False
        blocked = bool(flags & P.FLAG_DRIVE_ENABLE) and (abs(wl) > 1e-6 or abs(wr) > 1e-6)
        return 0.0, 0.0, flags & ~P.FLAG_TCP_CLEAR, blocked
