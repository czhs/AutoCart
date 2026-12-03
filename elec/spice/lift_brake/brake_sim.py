#!/usr/bin/env python3
"""Rev C5 lift coil-short brake: electromechanical model of the Tr8x8 lift with the stepper phases shorted
(or not) when the e-stop / power-loss drops the relays.  ngspice is not installed on this Mac, and the problem is a
2-phase PM machine + lead screw (not a circuit SPICE adds anything to), so this is a scipy ODE model.

Model (motor convention, both phases):   v_k = R i_k + L di_k/dt + Ke w f_k(Nr th),  f_a = -sin, f_b = cos
                                          T_motor = Ke (i_a f_a + i_b f_b) - T_det sin(4 Nr th)
    shorted phase:  v_k = 0
    open phase:     i_k = 0  (relay in transit: break-before-make)
    no brake:       phase on the unpowered TMC2209 body-diode bridge into BUS_SW (C_bus + bleed), i.e. the rev C2
                    wiring with a back-drivable screw
Mechanics (w > 0 = carriage descending): J dw/dt = T_motor + T_back,  T_back = (m g - F_drag) r_m tan(lambda - phi')
    (back-drive torque of a trapezoidal 30 deg thread, phi' = atan(mu / cos 15 deg); J includes rotor, screw, coupler
    and the carriage reflected through the lead).

Usage: python3 brake_sim.py        -> prints the table and writes results.json next to this file.
"""
import json, math, os
import numpy as np
from scipy.integrate import solve_ivp

HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81
LEAD = 0.008                     # m/rev, Tr8x8 (4-start, P2)
D2 = 0.007                       # m, pitch diameter Tr8
LAM = math.atan(LEAD / (math.pi * D2))
NR = 50                          # rotor teeth (1.8 deg)
STROKE = 0.780                   # m (z 288-1068)
K_LIN = LEAD / (2 * math.pi)     # m per rad

MOTOR = dict(Ke=0.168,           # V s/rad = N m/A per phase: 0.40 N m / (sqrt2 x 1.68 A); design doc 0.18
             L=3.0e-3, Rcoil=1.65, J_rotor=57e-7, T_det=0.015)
J_SCREW = 0.5 * (7850 * math.pi * 0.0035 ** 2 * STROKE) * 0.0035 ** 2   # Tr8 x 780 steel, r 3.5 mm
J_COUPLER = 0.9e-6
R_WIRING = 0.085 + 0.04 + 0.03  # 1.6 m 22 AWG loop + 4 Dupont contacts + relay 87a contact (ohm)


def t_back(m, mu, drag):
    phi = math.atan(mu / math.cos(math.radians(15)))
    return (m * G - drag) * (D2 / 2) * math.tan(LAM - phi)


def J_total(m):
    return MOTOR["J_rotor"] + J_SCREW + J_COUPLER + m * K_LIN ** 2


def brake_torque_ss(w, R, Ke=MOTOR["Ke"], L=MOTOR["L"]):
    """steady-state mean braking torque of two shorted phases at rotor speed w (rad/s)"""
    we = NR * w
    return Ke ** 2 * w * R / (R ** 2 + (we * L) ** 2)


def simulate(m, mu, drag, v0, mode, R, t_end=2.0, t_open=3e-3, T_det=MOTOR["T_det"], vbus0=13.0, cbus=1130e-6, rbleed=2000.0):
    """mode: 'short' (rev C5 brake) | 'nobrake' (phases on the dead driver's body diodes)
    v0: carriage speed (m/s, + down) at the instant the NO contact opens. The phase is open for t_open, then shorted."""
    Ke, L = MOTOR["Ke"], MOTOR["L"]
    J = J_total(m)
    Tb = t_back(m, mu, drag)
    Vd = 0.9                       # body diode drop at ~1 A

    def rhs(t, y):
        th, w, ia, ib, vb = y
        fa, fb = -math.sin(NR * th), math.cos(NR * th)
        ea, eb = Ke * w * fa, Ke * w * fb
        Tdet = -T_det * math.sin(4 * NR * th)
        if mode == "short":
            if t < t_open:
                dia = -ia / 1e-5; dib = -ib / 1e-5      # open: current forced to 0 (energy into the contact arc)
            else:
                dia = (-R * ia - ea) / L; dib = (-R * ib - eb) / L
            dvb = 0.0
        else:  # body-diode bridge into BUS_SW (each phase: conducts when |e| > vb + 2 Vd)
            dia = dib = 0.0
            dvb = -vb / (rbleed * cbus)
            for k, (i, e) in enumerate(((ia, ea), (ib, eb))):
                drive = -e - R * i                      # L di/dt = v - R i - e with v = -sign(i) (vb + 2Vd) when conducting
                if abs(i) > 1e-6 or abs(e) > vb + 2 * Vd:
                    s = np.sign(i) if abs(i) > 1e-6 else -np.sign(e)
                    d = (drive - s * (vb + 2 * Vd)) / L
                    if abs(i) <= 1e-6 and np.sign(d) != s:
                        d = 0.0
                    dvb += abs(i) / cbus
                else:
                    d = 0.0
                if k == 0: dia = d
                else: dib = d
        Tm = Ke * (ia * fa + ib * fb)
        dw = (Tm + Tb + Tdet) / J
        if th <= 0 and dw < 0 and w <= 0:
            dw = 0.0                                    # detent/brake holding at rest (no upward motion from gravity)
        return [w, dw, dia, dib, dvb]

    def bottom(t, y):
        return STROKE / K_LIN - y[0]
    bottom.terminal = True
    y0 = [0.0, v0 / K_LIN, 0.0, 0.0, vbus0]
    sol = solve_ivp(rhs, (0, t_end), y0, max_step=2e-6 if mode == "nobrake" else 2e-5, events=bottom, rtol=1e-6, atol=1e-9)
    th, w, ia, ib, vb = sol.y
    v = w * K_LIN
    i_pk = float(np.max(np.hypot(ia, ib)))
    tail = sol.t > sol.t[-1] * 0.7
    return dict(m=m, mu=mu, drag=drag, v0_mm_s=v0 * 1e3, mode=mode, R=round(R, 3), T_back_mNm=round(Tb * 1e3, 1),
                v_max_mm_s=round(float(np.max(v)) * 1e3, 1), v_end_mm_s=round(float(np.mean(v[tail])) * 1e3, 2),
                travel_mm=round(float(th[-1] * K_LIN) * 1e3, 1), t_end_s=round(float(sol.t[-1]), 3),
                hit_bottom=bool(sol.t_events[0].size), i_peak_A=round(i_pk, 2), vbus_max_V=round(float(np.max(vb)), 1))


def capture_speed(Tload, R):
    """highest speed (mm/s) from which the shorted brake still decelerates the carriage (T_brake(w) >= T_load)"""
    if Tload <= 0:
        return float("inf")
    ws = np.linspace(0.01, 400, 40000)
    ok = brake_torque_ss(ws, R) >= Tload
    if not ok.any():
        return 0.0
    i_last = np.where(ok)[0][-1]
    return float(ws[i_last] * K_LIN * 1e3)


if __name__ == "__main__":
    out = dict(params=dict(lead_mm=LEAD * 1e3, lambda_deg=round(math.degrees(LAM), 2), **MOTOR, J_screw=J_SCREW, R_wiring=R_WIRING))
    R_nom = MOTOR["Rcoil"] + R_WIRING
    R_hot = MOTOR["Rcoil"] * 1.16 + R_WIRING + 0.3   # motor at 60 C + 0.3 ohm film on the 87a contact
    loads = {"worst (3.4 kg, mu 0.05, no drag)": (3.4, 0.05, 0.0),
             "SO-100 nominal (3.0 kg, mu 0.12, 5 N)": (3.0, 0.12, 5.0),
             "elbow nominal (2.5 kg, mu 0.12, 5 N)": (2.5, 0.12, 5.0),
             "absolute (3.4 kg, mu 0, no drag)": (3.4, 0.0, 0.0)}
    out["J_total_kgm2"] = {k: J_total(v[0]) for k, v in loads.items()}
    out["static"] = {}
    for k, (m, mu, dr) in loads.items():
        Tb = t_back(m, mu, dr)
        out["static"][k] = dict(T_back_mNm=round(Tb * 1e3, 1),
                                creep_nom_mm_s=round(Tb * R_nom / MOTOR["Ke"] ** 2 * K_LIN * 1e3, 2),
                                creep_hot_mm_s=round(Tb * R_hot / MOTOR["Ke"] ** 2 * K_LIN * 1e3, 2),
                                capture_nom_mm_s=round(capture_speed(Tb, R_nom), 0),
                                capture_hot_mm_s=round(capture_speed(Tb, R_hot), 0))
    out["brake_peak"] = dict(T_peak_mNm=round(MOTOR["Ke"] ** 2 / (2 * NR * MOTOR["L"]) * 1e3, 1),
                             at_rpm=round(R_nom / (NR * MOTOR["L"]) * 60 / (2 * math.pi), 0),
                             i_short_max_A_pk=round(MOTOR["Ke"] / (NR * MOTOR["L"]), 2))
    runs = []
    for k, (m, mu, dr) in loads.items():
        for v0 in (0.0, 0.048, 0.080):
            for R in (R_nom, R_hot):
                runs.append(dict(case=k, **simulate(m, mu, dr, v0, "short", R, t_end=1.5)))
    for k in ("worst (3.4 kg, mu 0.05, no drag)", "SO-100 nominal (3.0 kg, mu 0.12, 5 N)"):
        m, mu, dr = loads[k]
        runs.append(dict(case=k, **simulate(m, mu, dr, 0.0, "nobrake", R_nom, t_end=3.0)))
    out["runs"] = runs
    json.dump(out, open(os.path.join(HERE, "results.json"), "w"), indent=1)
    print(json.dumps({k: out[k] for k in ("params", "brake_peak", "static")}, indent=1))
    for r in runs:
        print({k: r[k] for k in ("case", "mode", "v0_mm_s", "R", "v_max_mm_s", "v_end_mm_s", "travel_mm", "t_end_s", "hit_bottom", "i_peak_A", "vbus_max_V")})
