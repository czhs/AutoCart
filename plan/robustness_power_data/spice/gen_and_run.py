#!/usr/bin/env python3
"""Seconds-scale power-profile check (ngspice) fed with the worst 8 s sim windows (rail_profiles.py -> pwl/).

Topology and component values = elec/spice/02_inrush_12v.cir rev C2 (F1..F6 resistances, bulk caps + ESR, relay,
DFR1015 behavioural buck with UVLO, servo loops), but loads are the SIM rail profiles instead of an electro-mechanical
motor model, and the battery is a 4S LiFePO4 Thevenin model  OCV - R0 - (R1 || C1)  so the 5 s sag is captured.
  drive  (F2): constant-power load  P(t) = I_sim(t) * 12.8  (duty cap min(1, 12/VSW)), capped at 2 x ITRIP / 0.95
  steppers(F3): constant-power P(t)
  servos (F6): sim 5 V current, plus an OPTIONAL forced double stall (both SER0044, 2 x 1.2 A) from t = 2..4 s
Corners: pack state (OCV / R0) x ILIM (stock 2.32 A max / fallback 3.22 A max) x servo stall.
Usage (gpu-4090): python gen_and_run.py --out <dir>   (needs ngspice on PATH)
"""
import argparse, glob, json, os, re, subprocess
from concurrent.futures import ThreadPoolExecutor
import numpy as np
TRAPZ = getattr(np, "trapezoid", None) or np.trapz

HERE = os.path.dirname(os.path.abspath(__file__))

DECK = r"""* AutoCart power profile - {name}
.param VOC={voc} R0={r0} R1={r1} C1={c1} ITMAX={itmax} STALL={stall}
* ---- battery 4S LiFePO4 10 Ah (Thevenin), BMS FETs inside R0 ----
Vocv bp 0 {voc}
R0 bp b1 {r0}
R1 b1 b2 {r1}
C1 b1 b2 {c1} IC=0
Vmf1 b2 b3 0
* F1 15 A + 14 AWG pair + XT60 -> BUS_AO
Rf1 b3 ao 12m
* relay coil via F5 (85 ohm) + LEDs/dividers 20 mA
Rcoil ao 0 85.15
Imisc ao 0 20m
* VSW sense node (100k / 15k || 100 nF at the pin) -> firmware vsw_mV = v(a35)*115/15
Rs1 ao a35 100k
Rs2 a35 0 15k
Cs a35 0 100n IC={vsens0}
* relay contact
Rrel ao bsw 10m
* ---- F2 drive ----
Vmf2 bsw f2a 0
Rf2 f2a f2 14m
Rfd f2 vm2 2m
Cd vm2 cde 440u IC={voc}
Rde cde 0 0.075
Bdrv vm2 0 I = min(V(pdrv)/max(V(vm2),3), {itmax}*2/0.95) + 6m
* ---- F3 TMC VM ----
Vmf3 bsw f3a 0
Rf3 f3a vm3 25m
Cvm vm3 cvme 470u IC={voc}
Rvme cvme 0 0.12
Bstp vm3 0 I = V(pstp)/max(V(vm3),3)
* ---- F4 -> DFR1015 (5.1 V, eff 0.88, UVLO ~6.5 V) -> F6 -> servos ----
Vmf4 bsw f4a 0
Rf4 f4a bi 35m
Cbin bi bie 220u IC={voc}
Rbie bie 0 0.15
Bbin bi 0 I = (V(o5)*I(Vo5)/0.88 + 0.05)/max(V(bi),1)*0.5*(1+tanh((V(bi)-6.5)/0.1))
Bbo o5r 0 V = min(5.10, max(V(bi)-1.0,0))
Rbo o5r o5a 10m
Lbo o5a o5b 5u
Vo5 o5b o5 0
Co5 o5 co5e 470u IC=5.1
Rco5 co5e 0 0.10
Rf6 o5 s5 23m
* both servo loops in parallel (0.125 ohm each) -> 0.0625; 1470 uF at the servo end
Rsl s5 sv 0.0625
Csv sv csve 1470u IC=5.1
Rsve csve 0 0.06
* sim servo current (constant current) + forced double stall: SER0044 motor ~4.0 ohm each -> 2.0 ohm, t = 2..4 s
Bsrv sv 0 I = V(isrv) + {stall}*(V(sv)/2.0)*(u(time-2)-u(time-4))
* ---- PWL sources (sim) ----
Vpd pdrv 0 PWL({pwl_drv})
Vps pstp 0 PWL({pwl_stp})
Vis isrv 0 PWL({pwl_srv})
.tran 1m {tstop} 0 2m uic
.control
run
let ibat = i(Vmf1)
let vsw_fw = v(a35)*115/15
wrdata {out}/{name}.dat ibat i(Vmf2) i(Vmf3) i(Vmf4) i(Vo5) v(ao) v(bsw) v(bi) v(o5) v(sv) vsw_fw
.endc
.end
"""

CORNERS = {
    # name: (OCV, R0, R1, C1)  R0 incl. BMS FETs + cell ESR; R1/C1 = 5-20 s polarisation
    "full": (13.4, 0.04, 0.010, 2000),
    "nominal": (13.2, 0.06, 0.015, 1500),
    "low10pct": (12.6, 0.10, 0.025, 1000),
    "empty_cold": (12.0, 0.15, 0.040, 800),
}


def pwl_str(path, scale=1.0, dt=0.02):
    a = np.loadtxt(path)
    t, x = a[:, 0], a[:, 1] * scale
    tt = np.arange(0, t[-1], dt)
    xx = np.interp(tt, t, x)
    return " ".join(f"{ti:.3f} {xi:.4f}" for ti, xi in zip(tt, xx)), float(tt[-1])


def build(out):
    cases = []
    pw = os.path.join(HERE, "pwl")
    segs = sorted({re.sub(r"__F\d+\.pwl$", "", os.path.basename(p)) for p in glob.glob(os.path.join(pw, "*__F2.pwl"))})
    for seg in segs:
        drv, tend = pwl_str(os.path.join(pw, seg + "__F2.pwl"), 12.8)     # A at 12.8 V -> W
        stp, _ = pwl_str(os.path.join(pw, seg + "__F3.pwl"))             # already W
        srv, _ = pwl_str(os.path.join(pw, seg + "__F6.pwl"))             # A at 5 V
        fallback = "ilim_fallback" in seg
        for cn, (voc, r0, r1, c1) in CORNERS.items():
            for stall in (0, 1):
                name = f"{seg.replace('sim_', '')}__{cn}__stall{stall}"
                txt = DECK.format(name=name, voc=voc, r0=r0, r1=r1, c1=c1, itmax=3.22 if fallback else 2.32, stall=stall,
                                  vsens0=voc * 15 / 115, pwl_drv=drv, pwl_stp=stp, pwl_srv=srv, tstop=f"{tend:.2f}", out=out)
                p = os.path.join(out, name + ".cir")
                open(p, "w").write(txt)
                cases.append(dict(name=name, seg=seg, corner=cn, stall=stall, ilim="fallback" if fallback else "stock", cir=p))
    return cases


def run(c):
    r = subprocess.run(["ngspice", "-b", c["cir"]], capture_output=True, text=True, timeout=900)
    c["rc"] = r.returncode
    if r.returncode:
        c["err"] = r.stderr[-800:]
    return c


def rolling(t, x, w):
    dt = np.median(np.diff(t))
    n = max(1, int(round(w / dt)))
    if len(x) <= n:
        return np.array([x.mean()])
    cs = np.cumsum(np.insert(x, 0, 0))
    return (cs[n:] - cs[:-n]) / n


def analyse(c, out):
    d = np.loadtxt(os.path.join(out, c["name"] + ".dat"))
    # wrdata writes (t, y) pairs per vector
    t = d[:, 0]
    cols = ["ibat", "iF2", "iF3", "iF4", "iF6", "v_ao", "v_bsw", "v_buckin", "v_5v", "v_servo", "vsw_fw"]
    v = {k: d[:, 2 * i + 1] for i, k in enumerate(cols)}
    # resample to 1 ms uniform for windows
    tu = np.arange(t[0], t[-1], 1e-3)
    u = {k: np.interp(tu, t, x) for k, x in v.items()}
    res = dict(c)
    res.pop("cir", None)
    res.update(
        ibat_peak=float(u["ibat"].max()), ibat_5s_max=float(rolling(tu, u["ibat"], 5.0).max()),
        ibat_1s_max=float(rolling(tu, u["ibat"], 1.0).max()), ibat_mean=float(u["ibat"].mean()),
        ibat_rms=float(np.sqrt((u["ibat"] ** 2).mean())),
        iF2_peak=float(u["iF2"].max()), iF2_rms=float(np.sqrt((u["iF2"] ** 2).mean())),
        iF3_peak=float(u["iF3"].max()), iF4_peak=float(u["iF4"].max()), iF6_peak=float(u["iF6"].max()),
        i2t_F1=float(TRAPZ(u["ibat"] ** 2, tu)), i2t_F2=float(TRAPZ(u["iF2"] ** 2, tu)),
        v_ao_min=float(u["v_ao"].min()), v_bsw_min=float(u["v_bsw"].min()), v_buckin_min=float(u["v_buckin"].min()),
        v_5v_min=float(u["v_5v"].min()), v_servo_min=float(u["v_servo"].min()),
        buck_headroom_min=float((u["v_buckin"] - u["v_5v"]).min()),
        vsw_fw_min=float(u["vsw_fw"].min()),
        # firmware: ESTOP if vsw < 10.0 V for 3 consecutive 1 ms samples; BATTERY_LOW if 5 s mean (100 ms samples) < 12.0 V
        fw_false_estop=bool((np.convolve((u["vsw_fw"] < 10.0).astype(int), np.ones(3, int), "valid") >= 3).any()),
        fw_vsw_5s_mean_min=float(rolling(tu, u["vsw_fw"], 5.0).min()),
    )
    res["fw_battery_low_trip"] = res["fw_vsw_5s_mean_min"] < 12.0
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    cases = build(out)
    with ThreadPoolExecutor(8) as ex:
        done = list(ex.map(run, cases))
    results = []
    for c in done:
        if c.get("rc"):
            results.append(dict(name=c["name"], error=c.get("err")))
            continue
        results.append(analyse(c, out))
    json.dump(results, open(os.path.join(out, "power_profile_results.json"), "w"), indent=1)
    keys = ["ibat_peak", "ibat_5s_max", "ibat_1s_max", "iF2_peak", "iF6_peak", "v_bsw_min", "v_buckin_min", "v_5v_min", "v_servo_min", "buck_headroom_min", "vsw_fw_min", "fw_vsw_5s_mean_min"]
    print("name".ljust(62), " ".join(k[:11].rjust(11) for k in keys), "estop lowtrip")
    for r in results:
        if "error" in r:
            print(r["name"], "ERROR", r["error"]); continue
        print(r["name"][:62].ljust(62), " ".join(f"{r[k]:11.3f}" for k in keys), r["fw_false_estop"], r["fw_battery_low_trip"])
