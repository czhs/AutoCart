#!/usr/bin/env python3
"""Per-rail battery current profiles from the MuJoCo scenario timeseries (sim/harness, integration autocart.xml).

Rails (elec rev C2):  F2 drive (2x DRV8871 + FIT0185), F3 TMC2209 VM (lift + arm), F4 DFR1015 input (servos),
F6 servo 5 V rail, F5 relay coil, BUS_AO misc.  Laptop-USB loads are NOT on the robot battery.
Models: same as sim/harness/metrics.py (motors.json) but split per rail and evaluated at a chosen bus voltage
(constant-power loads draw more at a low pack).  Writes rails_summary.json + worst-segment PWL files for ngspice.
Usage: python3 rail_profiles.py <runs_dir> [<runs_dir> ...]
"""
import csv, json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOT = json.load(open(os.path.join(HERE, "..", "..", "sim", "harness", "motors.json")))
DC = MOT["drive_dc"]
COIL_A, MISC_A, DRV_Q_A, TMC_Q_A = 0.17, 0.02, 0.003, 0.004   # relay coil, LEDs/dividers, DRV8871 / TMC2209 quiescent


def load(path):
    with open(path) as f:
        r = csv.reader(f)
        h = next(r)
        rows = [[float(x) if x not in ("", "nan", "True", "False") else (1.0 if x == "True" else (0.0 if x == "False" else np.nan)) for x in row] for row in r]
    a = np.array(rows)
    return {k: a[:, i] for i, k in enumerate(h)}


def rails(ts, vbus=12.8):
    t = ts["t"]
    out = {"t": t}
    # ---- drive: electrical input power per motor (no regen credit), driver eff 0.95
    pd = np.zeros_like(t)
    for j in DC["joints"]:
        i = ts[j + "_A"]
        w = ts[j + "_qd"]
        v = i * DC["R_ohm"] + DC["ke_V_s_per_rad"] * w
        # H-bridge: supply current = duty * |I_motor| / eff, duty <= 1 (the sim's wheel actuator is a pure torque
        # source and can ask for v > Vbus at speed; the bridge cannot deliver that, so cap at duty = 1)
        isup = np.minimum(np.maximum(0, v * i) / vbus, np.abs(i)) / DC["driver_eff"]
        out[j + "_motor_A"] = i
        out[j + "_vreq_V"] = v
        pd += isup
    out["F2_drive_A"] = pd + 2 * DRV_Q_A
    # ---- steppers: copper loss 2*I^2*R (both phases, RMS) + mechanical / 0.8, at the run/hold current
    ps = np.zeros_like(t)
    for j, s in MOT["steppers"].items():
        ia = ts[j + "_A"]
        T = ts[j + "_motor_Nm"]
        rpm = ts[j + "_rpm"]
        ps += 2 * ia * ia * s["R_phase_ohm"] + T * rpm * 2 * math.pi / 60 / 0.8
    # TMC2209 chopper + driver loss ~10 % on top
    out["F3_stepper_A"] = ps / 0.9 / vbus + 2 * TMC_Q_A
    # ---- servos (5 V side) and buck input
    i5 = np.zeros_like(t)
    for j in MOT["servos"]:
        i5 += ts[j + "_A"]
    out["F6_servo5V_A"] = i5
    out["F4_buck_in_A"] = (5.1 * i5 / 0.88 + 0.05) / vbus
    out["F5_coil_A"] = np.full_like(t, COIL_A * vbus / 12.8)   # resistive coil: scales with V
    out["AO_misc_A"] = np.full_like(t, MISC_A)
    out["battery_A"] = out["F2_drive_A"] + out["F3_stepper_A"] + out["F4_buck_in_A"] + out["F5_coil_A"] + out["AO_misc_A"]
    return out


def rolling_mean(t, x, win):
    dt = np.median(np.diff(t))
    n = max(1, int(round(win / dt)))
    if len(x) < n:
        return np.array([x.mean()])
    c = np.cumsum(np.insert(x, 0, 0))
    return (c[n:] - c[:-n]) / n


def summarise(name, r):
    t = r["t"]
    dur = t[-1] - t[0] + (t[1] - t[0])
    s = {"duration_s": round(float(dur), 2)}
    for k in ("F2_drive_A", "F3_stepper_A", "F4_buck_in_A", "F6_servo5V_A", "battery_A"):
        x = r[k]
        s[k] = dict(peak=round(float(x.max()), 3), mean=round(float(x.mean()), 3),
                    rms=round(float(np.sqrt((x ** 2).mean())), 3))
    s["battery_A"]["max_5s_mean"] = round(float(rolling_mean(t, r["battery_A"], 5.0).max()), 3)
    s["battery_A"]["max_1s_mean"] = round(float(rolling_mean(t, r["battery_A"], 1.0).max()), 3)
    s["battery_Ah"] = round(float(np.trapezoid(r["battery_A"], t)) / 3600, 5)
    s["wheel_motor_A_peak"] = round(float(max(np.abs(r["left_wheel_joint_motor_A"]).max(), np.abs(r["right_wheel_joint_motor_A"]).max())), 3)
    s["ilim_time_s"] = round(float(((np.abs(r["left_wheel_joint_motor_A"]) > DC["ilim_A"] * 0.97) | (np.abs(r["right_wheel_joint_motor_A"]) > DC["ilim_A"] * 0.97)).sum() * np.median(np.diff(t))), 3)
    return s


def worst_window(r, key, win=5.0):
    t = r["t"]
    m = rolling_mean(t, r[key], win)
    i0 = int(np.argmax(m))
    dt = np.median(np.diff(t))
    n = int(round(win / dt))
    return i0, min(len(t), i0 + n)


def main(dirs):
    allsum = {}
    seg = {}
    for d in dirs:
        tag = os.path.basename(os.path.normpath(d))
        for sc in sorted(os.listdir(d)):
            p = os.path.join(d, sc, "timeseries.csv")
            if not os.path.exists(p):
                continue
            ts = load(p)
            r = rails(ts)
            key = f"{tag}/{sc}"
            allsum[key] = summarise(sc, r)
            seg[key] = r
    # rank worst segments by 5 s battery mean and by peak
    rank5 = sorted(allsum, key=lambda k: -allsum[k]["battery_A"]["max_5s_mean"])
    rankpk = sorted(allsum, key=lambda k: -allsum[k]["battery_A"]["peak"])
    res = {"per_scenario": allsum, "rank_5s_mean": rank5[:8], "rank_peak": rankpk[:8]}
    # export PWL of the 3 worst (by peak) 8 s windows, per rail, as POWER at 12.8 V (W) for the spice deck
    pwldir = os.path.join(HERE, "spice", "pwl")
    os.makedirs(pwldir, exist_ok=True)
    exported = []
    for k in list(dict.fromkeys(rankpk[:3] + rank5[:2])):
        r = seg[k]
        i0, i1 = worst_window(r, "battery_A", 8.0)
        t = r["t"][i0:i1] - r["t"][i0]
        nm = k.replace("/", "__")
        for rail in ("F2_drive_A", "F3_stepper_A", "F6_servo5V_A"):
            x = r[rail][i0:i1]
            if True:
                x = x * 12.8 if rail == "F3_stepper_A" else x   # stepper -> watts (constant power); drive, servo = A
            with open(os.path.join(pwldir, f"{nm}__{rail.split('_')[0]}.pwl"), "w") as f:
                for ti, xi in zip(t, x):
                    f.write(f"{ti:.4f} {xi:.5f}\n")
        exported.append(dict(key=k, t0=float(r["t"][i0]), dur=float(t[-1])))
    res["pwl_exported"] = exported
    json.dump(res, open(os.path.join(HERE, "rails_summary.json"), "w"), indent=1)
    print("scenario".ljust(52), "dur  batPk  bat5s  batMean  F2pk  F3pk  F4pk  F6pk  wheelApk ilim_s  Ah")
    for k in rank5:
        s = allsum[k]
        print(k.ljust(52), f"{s['duration_s']:4.0f} {s['battery_A']['peak']:6.2f} {s['battery_A']['max_5s_mean']:6.2f} {s['battery_A']['mean']:7.2f} "
              f"{s['F2_drive_A']['peak']:5.2f} {s['F3_stepper_A']['peak']:5.2f} {s['F4_buck_in_A']['peak']:5.2f} {s['F6_servo5V_A']['peak']:5.2f} "
              f"{s['wheel_motor_A_peak']:7.2f} {s['ilim_time_s']:6.2f} {s['battery_Ah']:.4f}")
    print("exported", exported)


if __name__ == "__main__":
    main(sys.argv[1:])
