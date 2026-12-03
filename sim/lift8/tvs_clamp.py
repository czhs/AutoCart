"""Rev C8 (2026-11-23): power lost with the Tr8x8 lift raised, NO coil-short brake, a TVS across the lift driver VM.

  python tvs_clamp.py            -> table + out/tvs_clamp.json

1-DOF carriage (no MuJoCo, no clashes): (m + J/(p^2 eta_b)) a = -(W - drag) + T_res/(p eta_b), T_res from the TMC2209
body-diode rectifier of liftmodel.DriverRectifier, whose VM node now carries only the lift driver bulk (470 uF) and a
TVS (piecewise-linear: I = (V - V_br)/R_dyn above V_br). Cases: TVS absent (rectifier into 470 uF, the C5 'no brake'
case), 1.5KE22A at both ends of its V_BR band, and an SMBJ24A for comparison. Energy into the TVS = integral V*I_tvs dt. Start: carriage at rest
at z 0.96 (top), power lost at t = 0 (worst: the drop is longest), stop at the 0.290 bottom stop.
Motor constants are the same estimates as sim/reports/lift_tr8x8.md (Ke 0.168, R 1.65, L 3 mH).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import liftmodel as LM  # noqa: E402


class ClampedRectifier(LM.DriverRectifier):
    def __init__(self, v_br, r_dyn, C=470e-6, r_load=2000.0, **kw):
        super().__init__(C=C, r_load=r_load, **kw)
        self.v_br, self.r_dyn = v_br, r_dyn
        self.e_tvs = 0.0
        self.i_tvs_pk = 0.0
        self.p_tvs_pk = 0.0

    def step(self, th0, w, dt):
        n = max(1, int(math.ceil(LM.NP * abs(w) * dt / 0.05)), int(math.ceil(dt / 1e-5)))
        h = dt / n
        tsum = 0.0
        for k in range(n):
            th = th0 + w * h * (k + 0.5)
            s, c = math.sin(LM.NP * th), math.cos(LM.NP * th)
            self.ia = self._phase(self.ia, -self.ke * w * s, h)
            self.ib = self._phase(self.ib, self.ke * w * c, h)
            it = 0.0 if (self.v_br is None or self.vc <= self.v_br) else (self.vc - self.v_br) / self.r_dyn
            self.vc += ((abs(self.ia) + abs(self.ib)) - self.vc / self.rl - it) * h / self.C
            self.e_tvs += self.vc * it * h
            self.i_tvs_pk = max(self.i_tvs_pk, it)
            self.p_tvs_pk = max(self.p_tvs_pk, self.vc * it)
            tsum += self.ke * (-s * self.ia + c * self.ib)
        self.i_pk = max(self.i_pk, abs(self.ia), abs(self.ib))
        self.vc_pk = max(self.vc_pk, self.vc)
        return tsum / n


def run(v_br, r_dyn, mass=2.96 + 0.39, mu=0.10, drag=5.0, z0=0.96, z_stop=0.290, v0=14.6, dt=2e-4):
    sc = LM.Screw(8.0, mu)
    W = mass * LM.G
    mr = sc.reflected_mass()
    drv = ClampedRectifier(v_br, r_dyn, v0=v0)
    z, v, t, th = z0, 0.0, 0.0, 0.0
    p_win = []          # 10 ms windows of TVS energy for the worst 1 s / 0.1 s average
    e_last = 0.0
    while z > z_stop and t < 30.0:
        w = -v / sc.p                      # rotor speed (+ when lowering)
        tb = drv.step(th, w, dt)
        f = -(W - drag) + tb / (sc.p * sc.eta_b)
        a = f / (mass + mr)
        v += a * dt
        z += v * dt
        th += w * dt
        t += dt
        if int(t / 0.01) != int((t - dt) / 0.01):
            p_win.append(drv.e_tvs - e_last)
            e_last = drv.e_tvs
    ke_carr = 0.5 * mass * v * v
    ke_rot = 0.5 * LM.J_TOTAL * (v / sc.p) ** 2

    def worst(nw):
        if len(p_win) < nw:
            return sum(p_win) / max(1e-9, 0.01 * len(p_win)) if p_win else 0.0
        return max(sum(p_win[i:i + nw]) for i in range(len(p_win) - nw + 1)) / (0.01 * nw)
    return dict(v_br=v_br, mu=mu, mass=mass, t_bottom=round(t, 3), v_impact=round(-v, 3),
                ke_impact_J=round(ke_carr + ke_rot, 2), vm_peak=round(drv.vc_pk, 1),
                phase_i_pk=round(drv.i_pk, 2), tvs_i_pk=round(drv.i_tvs_pk, 2), tvs_p_pk=round(drv.p_tvs_pk, 1),
                tvs_E_J=round(drv.e_tvs, 2), tvs_P_avg_100ms=round(worst(10), 1), tvs_P_avg_1s=round(worst(100), 1),
                pe_released_J=round(W * (z0 - z_stop), 1))


def main():
    # mass: SO-100 lift subtree 2.96 kg incl. 0.25 kg item (report section 1) + 0.39 kg margin = 3.35 kg (the C5 worst)
    # 1.5KE22A (chosen): V_RWM 18.8 V, V_BR 20.9-23.1 V, V_C 30.6 V at 49 A -> R_dyn ~0.15 ohm. SMBJ24A: V_BR 26.7-29.5 V.
    cases = [('none (470 uF only)', None, 1.0), ('1.5KE22A, V_BR at its min (21 V)', 21.0, 0.15),
             ('1.5KE22A, V_BR at its max (23.1 V)', 23.1, 0.15), ('SMBJ24A class (V_BR 28 V)', 28.0, 0.70)]
    out = []
    for label, vbr, rd in cases:
        for mu in (0.10, 0.20):
            r = run(vbr, rd, mu=mu)
            r['case'] = label
            out.append(r)
            print('%-36s mu %.2f  bottom %5.2f s  impact %4.2f m/s  KE %5.2f J  VM pk %6.1f V  Iph %4.2f A  '
                  'TVS Ipk %5.2f A  E %5.2f J  Pavg(0.1 s) %5.1f W  Pavg(1 s) %5.1f W' % (
                      label, mu, r['t_bottom'], r['v_impact'], r['ke_impact_J'], r['vm_peak'], r['phase_i_pk'],
                      r['tvs_i_pk'], r['tvs_E_J'], r['tvs_P_avg_100ms'], r['tvs_P_avg_1s']))
    os.makedirs(os.path.join(HERE, 'out'), exist_ok=True)
    json.dump(out, open(os.path.join(HERE, 'out', 'tvs_clamp.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
