"""Powered lift performance, TR8x8 vs TR8x2 (plan/actuators.md method: pull-out = 0.8 x Kt x I_q, I_q limited by the
set current and by the 12 V bus vector sum). -> out/powered.json + printed tables."""
import json
import math
import os
import liftmodel as LM

HERE = os.path.dirname(os.path.abspath(__file__))
M_SO, M_EL = 2.96, 2.71          # lift moving mass incl. 0.25 kg item (sim subtree): SO-100 / elbow (+0.25 margin)
DRAG = 5.0
rows = []
for lead, v in ((2, 0.012), (8, 0.048), (8, 0.080)):
    for mu in (0.10, 0.15, 0.20):
        sc = LM.Screw(lead, mu)
        w = v / sc.p
        rpm = w * 60 / (2 * math.pi)
        for acc in (0.1, 0.2):
            alpha = acc / sc.p
            F_up = M_SO * (LM.G + acc) + DRAG
            T_up = sc.raise_torque(F_up) + LM.J_TOTAL * alpha
            # lowering (decelerating at the end of a down move = the hardest point): F = m(g + a) - drag
            F_dn = M_SO * (LM.G + acc) - DRAG
            T_dn = sc.lower_torque(F_dn) - LM.J_TOTAL * alpha      # + = motor drives down, - = motor brakes
            for i_rms in (0.6, 0.8, 1.0):
                for vb in (12.0, 11.0):
                    tp, iq, iv = LM.pullout(w, i_rms, v_bus=vb)
                    rows.append(dict(lead=lead, v_mm_s=v * 1000, rpm=round(rpm), mu=mu, acc=acc, i_rms=i_rms, v_bus=vb,
                                     T_up=round(T_up, 4), T_dn=round(T_dn, 4), pullout=round(tp, 4),
                                     sf_up=round(tp / T_up, 2), sf_dn=round(tp / max(abs(T_dn), 1e-6), 2),
                                     iq_limited=iv < math.sqrt(2) * i_rms))
# holding (standstill) with the TMC2209 standalone standstill reduction
hold = []
for lead in (2, 8):
    for mu in (0.10, 0.15, 0.20):
        sc = LM.Screw(lead, mu)
        for frac in (1.0, 0.5, 0.34):
            for i_rms in (0.6, 0.8):
                Th = LM.KE * math.sqrt(2) * i_rms * frac      # microstep holding (peak current x Kt)
                for shock in (1.0, 2.0):                      # 1 g static, 2 g (sill shock, actuators.md 56 N peak)
                    F = M_SO * LM.G * shock - DRAG
                    Tn = sc.hold_torque(F)
                    hold.append(dict(lead=lead, mu=mu, standstill_frac=frac, i_rms=i_rms, g=shock,
                                     T_need=round(Tn, 4), T_hold=round(Th, 4),
                                     sf=None if Tn == 0 else round(Th / Tn, 2)))
json.dump(dict(rows=rows, hold=hold), open(os.path.join(HERE, 'out', 'powered.json'), 'w'), indent=1)
print('lead v rpm mu acc I Vb  T_up  T_dn  pullout sf_up sf_dn vlim')
for r in rows:
    if r['v_bus'] == 12.0 or r['i_rms'] == 0.8:
        print(r['lead'], r['v_mm_s'], r['rpm'], r['mu'], r['acc'], r['i_rms'], r['v_bus'], r['T_up'], r['T_dn'], r['pullout'],
              r['sf_up'], r['sf_dn'], r['iq_limited'])
print('HOLD')
for h in hold:
    if h['lead'] == 8:
        print(h)
