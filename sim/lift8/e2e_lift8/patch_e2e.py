import os, re
D = os.path.expanduser('~/autocart/lift8/e2e')
p = os.path.join(D, 'e2e_rev3.py'); s = open(p).read()
s = s.replace("TAN_LEAD = 2.0 / (math.pi * 7.0)          # TR8x2: lead 2 mm, pitch diameter ~7 mm -> lead angle 5.2 deg",
"""import os
# lift8 switch (2026-11-23): E2E_LIFT_LEAD_MM = 2 (TR8x2, self-locking, default) | 8 (TR8x8, 4-start, back-drives).
# E2E_LIFT_BRAKE = 1: TR8x8 with the fail-safe coil-short brake (relay NC contacts short both phases when unpowered).
LEAD_MM = float(os.environ.get('E2E_LIFT_LEAD_MM', '2'))
LIFT_BRAKE = os.environ.get('E2E_LIFT_BRAKE', '1') == '1'
TAN_LEAD = LEAD_MM / 1000.0 / (math.pi * 0.007)   # pitch diameter ~7 mm: TR8x2 5.2 deg, TR8x8 20.0 deg""")
s = s.replace("""def k_lock(mu):""", """def backdrive(mu):
    \"\"\"TR8x8 back-drive constants (sim/lift8/liftmodel.py): -> (eta_b, p, reflected rotor inertia kg,
    linear coil-short damping N s/m). eta_b <= 0 = self-locking.\"\"\"
    p = LEAD_MM / 1000.0 / (2 * math.pi)
    lam = math.atan(TAN_LEAD)
    rho = math.atan(mu * SEC_FLANK)
    eta_b = math.tan(lam - rho) / math.tan(lam)
    if eta_b <= 0:
        return eta_b, p, 0.0, 0.0
    J, ke, R = 7.9e-6, 0.168, 1.75
    return eta_b, p, J / (p * p * eta_b), ke * ke / R / (p * p * eta_b)


def k_lock(mu):""")
s = s.replace("""        self.fl0 = (m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm])""",
"""        self.fl0 = (m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm])
        self.dam0 = (m.dof_damping[self.dof_lift], m.dof_armature[self.dof_lift])""")
s = s.replace("""            m.dof_frictionloss[self.dof_lift] = self.k * W
""", """            if self.k >= 1.0:
                m.dof_frictionloss[self.dof_lift] = self.k * W
            else:       # TR8x8: back-drives; V-wheel drag + rotor inertia (+ coil-short brake damping)
                eta_b, p, m_ref, c_brk = backdrive(self.mu)
                m.dof_frictionloss[self.dof_lift] = 5.0
                m.dof_armature[self.dof_lift] = m_ref
                m.dof_damping[self.dof_lift] = c_brk if LIFT_BRAKE else 0.0
""")
s = s.replace("""            m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm] = self.fl0
""", """            m.dof_frictionloss[self.dof_lift], m.dof_frictionloss[self.dof_arm] = self.fl0
            m.dof_damping[self.dof_lift], m.dof_armature[self.dof_lift] = self.dam0
""")
open(p, 'w').write(s)
p = os.path.join(D, 'e2e_sim.py'); s = open(p).read()
s = s.replace("""    pert = {}
    if os.environ.get('E2E_PERT'):""", """    if lim.get('lift_vmax_cap'):     # lift8: the emulator's firmware cap follows the screw (TR8x8: 0.050)
        from autocart_hw_bridge.constants_gen import C as _HC
        _HC['lift']['vmax_cap'] = float(lim['lift_vmax_cap'])
        if lim.get('lift_steps_per_m'):
            _HC['lift']['steps_per_m'] = float(lim['lift_steps_per_m'])
    pert = {}
    if os.environ.get('E2E_PERT'):""", 1)
open(p, 'w').write(s)
p = os.path.join(D, 'e2e.launch.py'); s = open(p).read()
s = s.replace("""        # lateral aim: the item centre""", """        for k_ in ('lift_accel', 'lift_steps_per_m'):     # lift8: TR8x8 screw constants
            if k_ in lim:
                bp['config'][k_] = float(lim[k_])
        # lateral aim: the item centre""", 1)
open(p, 'w').write(s)
lim = open(os.path.join(D, 'limits.yaml')).read()
lim = lim.replace("lift_vmax: 0.012         # = sw/constants.yaml ship speed (mechanisms pass)",
"lift_vmax: 0.048         # lift8: TR8x8 at 360 rpm (same step rate as TR8x2 at 12 mm/s)\nlift_vmax_cap: 0.050     # lift8: emulator firmware cap\nlift_accel: 0.10         # lift8: m/s^2\nlift_steps_per_m: 200000.0  # lift8: TR8x8, 1/8 step")
open(os.path.join(D, 'limits_lift8.yaml'), 'w').write(lim)
print('patched')
