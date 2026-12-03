#!/usr/bin/env python3
"""AutoCart rev C - ngspice runner for elec/spice/*.cir.

Usage (on gpu-4090, conda env autocart):
    nice -n 10 python run_all.py --src <dir with .cir> --out ~/autocart/runs/spice/<run>

Each scenario = one netlist + parameter overrides (text-substituted between *BEGIN_PARAMS / *END_PARAMS)
+ @TOKEN@ substitutions. ngspice runs in batch mode, <= 8 in parallel. Every "RESULT key value" line is
collected into results.json; known model artefacts are flagged by sanitize(); pass/fail asserts on
the key numbers run in evaluate() and are written to <out>/evaluation.json; plots go to <out>/plots.

    python run_all.py --out <dir> --only c1_ --merge <old results.json>   # re-run a subset, merge the rest
    python run_all.py --evaluate <results.json>                           # asserts only, no simulation
"""
import argparse, json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

SCEN = []


def add(name, cir, params=None, tokens=None, timeout=900):
    SCEN.append(dict(name=name, cir=cir, params=params or {}, tokens=tokens or {}, timeout=timeout))


# ---------------- CHECK 1: e-stop relay ----------------
for nm, p in [("c1_nom", {}), ("c1_L015", {"LCOIL": 0.15}), ("c1_L05", {"LCOIL": 0.5}),
              ("c1_v12", {"VAO": 12.0}), ("c1_lowload", {"PBUCK": 0.06}),
              ("c1_lowload_L05", {"PBUCK": 0.06, "LCOIL": 0.5}),
              ("c1_v105", {"VAO": 10.5}), ("c1_c14_4n7", {"C14": "4.7n"}), ("c1_v12_c14_4n7", {"VAO": 12.0, "C14": "4.7n"})]:
    base = {"VAO": 14.6, "LCOIL": 0.3, "PBUCK": 0.15, "TMECH87A": "3m", "C14": "10n"}
    base.update(p)
    add(nm, "01_estop_relay.cir", base)

# ---------------- CHECK 2: 12.8 V inrush ----------------
c2 = {"VOC": 12.4, "RBAT": 0.10, "ITRIP": 2.32, "DIR0": 0, "DIRL": 1, "DIRR": 1, "VEMF0": 0,
      "TSTART": "5m", "DUTY": 0.97, "TREL": "5m", "RELAY_INIT": 1, "SERVO_STALL": 1, "LM": "1.5m",
      "TSTOP": "60m"}
c2tok = {"TSTOP": "60m", "TSTOPM": "59m", "TMIN0": "4.9m", "TMEAS0": "40m", "TMEAS1": "60m"}


def add2(name, upd, tokupd=None):
    p = dict(c2); p.update(upd)
    t = dict(c2tok); t.update(tokupd or {})
    sign = -1 if float(p["DIRL"]) < 0 else 1
    t["ITRIPSIGNED"] = "%.4f" % (sign * 0.97 * float(p["ITRIP"]))
    add(name, "02_inrush_12v.cir", p, t)


# c2_arm_hi (relay close in the full switching deck) is superseded by the slim 02d deck below; its pre-C1
# result stays in results.json flagged "superseded".
add2("c2_start_lo", {})
add2("c2_start_hi", {"VOC": 14.4, "RBAT": 0.04, "DUTY": 0.83})
add2("c2_rev_lo", {"DIR0": 1, "DIRL": -1, "DIRR": -1, "VEMF0": 11.2})
add2("c2_rev_hi", {"VOC": 14.4, "RBAT": 0.04, "DUTY": 0.83, "DIR0": 1, "DIRL": -1, "DIRR": -1, "VEMF0": 11.2})
add2("c2_rev_fallback_lo", {"ITRIP": 3.22, "DIR0": 1, "DIRL": -1, "DIRR": -1, "VEMF0": 11.2})
add2("c2_rev_fallback_hi", {"ITRIP": 3.22, "VOC": 14.4, "RBAT": 0.04, "DUTY": 0.83, "DIR0": 1, "DIRL": -1,
                            "DIRR": -1, "VEMF0": 11.2})
add2("c2_start_fallback_empty", {"ITRIP": 3.22, "VOC": 12.0, "RBAT": 0.15, "DUTY": 1.0})
add2("c2_servo_only_lo", {"VOC": 12.4, "DIRL": 0, "DIRR": 0})
add2("c2_servo_only_buck5v0", {"VOC": 12.4, "DIRL": 0, "DIRR": 0, "VBUCK": 5.0})

# ---------------- CHECK 2d: ARM (relay-close) inrush, BMS-trip fallbacks ----------------
C2D_EMPTY = {"CBIN": "1p", "ESRBIN": 1.0}          # external 220 uF at the DFR1015 input removed
C2D_100U = {"CDRV": "100u", "ESRDRV": 0.30}         # DRV VM caps 220 -> 100 uF
for nm, p in [("c2d_base_nss", {"TSS": "1u"}),                       # rev C1, buck without soft-start
              ("c2d_base", {"TSS": "1m"}),                           # rev C1, 1 ms buck soft-start
              ("c2d_f1_nobin", dict(C2D_EMPTY, TSS="1m")),
              ("c2d_f2_nobin_100u", dict(C2D_EMPTY, **C2D_100U, TSS="1m")),
              ("c2d_f3_nobin_100u_r100m", dict(C2D_EMPTY, **C2D_100U, RSER=0.1, TSS="1m")),
              ("c2d_r100m_only", {"RSER": 0.1, "TSS": "1m"}),
              ("c2d_drv100u_only", dict(C2D_100U, TSS="1m")),
              ("c2d_lowesr", {"ESRDRV": 0.05, "ESRBIN": 0.05, "TSS": "1m"}),
              ("c2d_lowesr_r100m", {"ESRDRV": 0.05, "ESRBIN": 0.05, "RSER": 0.1, "TSS": "1m"}),
              ("c2d_lo_base", {"VOC": 12.4, "RBAT": 0.10, "TSS": "1m"})]:
    base = {"VOC": 14.4, "RBAT": 0.04, "RSER": "1m"}; base.update(p)
    add(nm, "02d_arm_inrush.cir", base, timeout=300)

# ---------------- CHECK 2b: J1 hot-plug ----------------
for nm, p in [("c2b_nom", {}), ("c2b_lowesr", {"ESR470": 0.05}), ("c2b_longlead", {"LSRC": "1.2u"}),
              ("c2b_lowesr_long", {"ESR470": 0.05, "LSRC": "1.2u"})]:
    base = {"VOC": 14.6, "RBAT": 0.04, "ESR470": 0.12, "LSRC": "0.6u"}; base.update(p)
    add(nm, "02b_hotplug_j1.cir", base)

# ---------------- CHECK 2c: USB 3V3 ----------------
for nm, p in [("c2c_nom", {"VUSB": 5.0, "RCABLE": 0.25, "RBYP": "1e6", "VDO0": 0.95}),
              ("c2c_worst", {"VUSB": 4.75, "RCABLE": 0.35, "RBYP": "1e6", "VDO0": 1.10}),
              ("c2c_worst_nodiode", {"VUSB": 4.75, "RCABLE": 0.35, "RBYP": "1m", "VDO0": 1.10}),
              ("c2c_nom_nodiode", {"VUSB": 5.0, "RCABLE": 0.25, "RBYP": "1m", "VDO0": 0.95})]:
    base = {"VDOK": 0.40, "VGND": 0.010}; base.update(p)
    add(nm, "02c_usb_3v3.cir", base)

# ---------------- CHECK 3: dividers MC ----------------
add("c3_tol1", "03_adc_dividers_mc.cir", {"TOL": 0.01, "NRUN": 4000}, {"TOL": "0.01", "NRUN": "4000"})
add("c3_tol5", "03_adc_dividers_mc.cir", {"TOL": 0.05, "NRUN": 4000}, {"TOL": "0.05", "NRUN": "4000"})

# ---------------- CHECK 4: encoders ----------------
for nm, f, p in [("c4_nom", 2.9e3, {"FENC": "2.9k", "PHASE": 90, "CPM": "100p", "CABLE": 0.5, "V5": 5.0, "V33": 3.3}),
                 ("c4_worst", 4e3, {"FENC": "4k", "PHASE": 60, "CPM": "100p", "CABLE": 1.0, "V5": 4.75, "V33": 3.2}),
                 ("c4_worst_hi5", 4e3, {"FENC": "4k", "PHASE": 60, "CPM": "100p", "CABLE": 1.0, "V5": 5.25, "V33": 3.2})]:
    add(nm, "04_encoder_levels.cir", p, {"T2": "%.6e" % (2 / f), "T3": "%.6e" % (3 / f)})

# ---------------- CHECK 5: I2C ----------------
for cpm in ("60p", "85p", "110p"):
    add("c5_cpm" + cpm, "05_i2c_rise.cir", {"CPM": cpm, "LEN_B": 1.6, "LEN_A": 0.3, "CPM_A": "100p",
                                              "V33": 3.3, "V33F": 3.15}, {"V30": "0.99", "V70": "2.31"})
add("c5_long2m_110p", "05_i2c_rise.cir", {"CPM": "110p", "LEN_B": 2.0, "LEN_A": 0.3, "CPM_A": "100p",
                                           "V33": 3.3, "V33F": 3.15}, {"V30": "0.99", "V70": "2.31"})


def render(src, sc, out):
    txt = open(os.path.join(src, sc["cir"])).read()
    a = txt.index("*BEGIN_PARAMS"); b = txt.index("*END_PARAMS")
    block = txt[a:b]
    pars = {}
    for line in re.findall(r"^\.param (.*)$", block, re.M):
        pars.update(dict(kv.split("=") for kv in line.split()))
    unknown = [k for k in sc["params"] if k not in pars]
    if unknown:
        raise KeyError(f"{sc['name']}: parameter(s) {unknown} not in the .param block of {sc['cir']}")
    for k, v in sc["params"].items():
        pars[k] = str(v)
    newblock = "*BEGIN_PARAMS\n.param " + " ".join(f"{k}={v}" for k, v in pars.items()) + "\n"
    txt = txt[:a] + newblock + txt[b:]
    toks = {"OUTDIR": out, "NAME": sc["name"]}
    toks.update(sc["tokens"])
    for k, v in toks.items():
        txt = txt.replace("@%s@" % k, str(v))
    left = re.findall(r"@[A-Z0-9_]+@", txt)
    if left:
        raise RuntimeError(f"{sc['name']}: unsubstituted tokens {left}")
    path = os.path.join(out, "netlists", sc["name"] + ".cir")
    open(path, "w").write(txt)
    return path


def run(src, sc, out):
    path = render(src, sc, out)
    log = os.path.join(out, "logs", sc["name"] + ".log")
    try:
        p = subprocess.run(["ngspice", "-b", path], capture_output=True, text=True, timeout=sc["timeout"])
        txt = p.stdout + p.stderr
    except subprocess.TimeoutExpired:
        txt = "TIMEOUT"
    open(log, "w").write(txt)
    res, errs = {}, []
    for line in txt.splitlines():
        if line.startswith("RESULT"):
            parts = line.split()
            if len(parts) >= 3:
                try:
                    res[parts[1]] = float(parts[2])
                except ValueError:
                    res[parts[1]] = parts[2]
            else:
                res[parts[1]] = None
        if ("rror" in line or "too small" in line or "TIMEOUT" in line) and "no such variable" not in line:
            errs.append(line.strip())
    return sc["name"], dict(params=sc["params"], results=res, errors=errs[:20])


def mc_stats(out, name):
    rows = [list(map(float, l.split()[1:])) for l in open(os.path.join(out, "logs", name + ".log"))
            if l.startswith("MC ")]
    d = np.array(rows)
    cols = ["L0", "L1", "L2", "L3", "V33", "VSr", "FBr", "ENr", "E1r", "E2r"]
    v = {c: d[:, i] for i, c in enumerate(cols)}
    st = {c: dict(min=float(v[c].min()), max=float(v[c].max()), mean=float(v[c].mean())) for c in cols}
    # ladder decode with fixed thresholds 0.55 / 1.00 / 1.33 V, fault > 1.75 or < 0.15 V
    th = [0.15, 0.55, 1.00, 1.33, 1.75]
    adc_err = 0.090   # design's worst-case uncalibrated ESP32 ADC error + rail dip (section 4)
    lad = {}
    for k, (lo, hi) in enumerate([(th[0], th[1]), (th[1], th[2]), (th[2], th[3]), (th[3], th[4])]):
        x = v["L%d" % k]
        lad["state%d" % k] = dict(min=float(x.min()), max=float(x.max()), margin_low=float(x.min() - lo),
                                  margin_high=float(hi - x.max()),
                                  margin_vs_adc_err=float(min(x.min() - lo, hi - x.max()) - adc_err))
    st["ladder"] = lad
    # re-centred thresholds at the MC gap midpoints + calibrated ADC (+-(2 % + 10 mV))
    los = [float(v["L%d" % k].min()) for k in range(4)]
    his = [float(v["L%d" % k].max()) for k in range(4)]
    mids = [(his[k] + los[k + 1]) / 2 for k in range(3)]
    st["ladder_recentred"] = dict(thresholds=mids, margins_cal=[
        float(min(mids[k] - his[k], los[k + 1] - mids[k]) - (0.02 * mids[k] + 0.010)) for k in range(3)],
        margins_uncal90=[float(min(mids[k] - his[k], los[k + 1] - mids[k]) - 0.090) for k in range(3)])
    # VSW: pin voltage at 14.6 V; reading error of the 10.0 V threshold (ratio error only)
    st["vsw_pin_at_14v6_max"] = float(14.6 * v["VSr"].max())
    st["vsw_ratio_err_pct"] = float(100 * max(abs(v["VSr"].max() / (15 / 115) - 1), abs(v["VSr"].min() / (15 / 115) - 1)))
    # FB: 3.3 V + 0.07 V servo ground offset at stall
    st["fb_pin_max"] = float((3.3 + 0.07) * v["FBr"].max())
    # EN: 87a 12.0 .. 14.6 V (and 10.0 V), VIO from the MC 3V3 draw
    vio = v["V33"]
    en_hi = 14.6 * v["ENr"]; en_lo = 12.0 * v["ENr"]; en_10 = 10.0 * v["ENr"]
    st["en"] = dict(max_at_14v6=float(en_hi.max()), min_at_12v0=float(en_lo.min()), min_at_10v0=float(en_10.min()),
                    margin_vih_at_12v0=float((en_lo - 0.7 * vio).min()),
                    margin_vih_at_10v0=float((en_10 - 0.7 * vio).min()),
                    margin_absmax_at_14v6=float(((vio + 0.3) - en_hi).min()))
    # encoder dividers: V5 4.75 .. 5.25 V; ESP32 VIH = 0.75*VDD, abs max VDD + 0.3
    st["enc_pp_10k20k"] = dict(vhigh_min=float(4.75 * v["E1r"].min()), vhigh_max=float(5.25 * v["E1r"].max()),
                               margin_vih=float((4.75 * v["E1r"] - 0.75 * vio).min()),
                               margin_absmax=float((vio + 0.3 - 5.25 * v["E1r"]).min()))
    st["enc_oc_10k15k"] = dict(vhigh_min=float(4.75 * v["E2r"].min()), vhigh_max=float(5.25 * v["E2r"].max()),
                               margin_vih=float((4.75 * v["E2r"] - 0.75 * vio).min()),
                               margin_absmax=float((vio + 0.3 - 5.25 * v["E2r"]).min()))
    return st


def i2c_edges(out, name):
    d = np.loadtxt(os.path.join(out, name + ".dat"))
    t = d[:, 0]
    res = {}
    for col, lab in [(1, "B_near"), (3, "B_far"), (5, "A_near"), (7, "A_far")]:
        v = d[:, col]
        tr = []
        i = np.searchsorted(t, 3e-6)
        while i < len(t) - 1:
            # next upward crossing of 0.99 V, then first crossing of 2.31 V after it
            up = np.where((v[i:-1] < 0.99) & (v[i + 1:] >= 0.99))[0]
            if not len(up):
                break
            a = i + up[0]
            hi = np.where(v[a:] >= 2.31)[0]
            if not len(hi):
                break
            b = a + hi[0]
            ta = t[a] + (0.99 - v[a]) / (v[a + 1] - v[a]) * (t[a + 1] - t[a])
            tb = t[b - 1] + (2.31 - v[b - 1]) / (v[b] - v[b - 1]) * (t[b] - t[b - 1])
            tr.append(tb - ta)
            i = b + 1
        res["trise_" + lab + "_max_ns"] = float(max(tr) * 1e9) if tr else None
    return res


def plots(out, allres):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pd = os.path.join(out, "plots"); os.makedirs(pd, exist_ok=True)

    def load(n):
        f = os.path.join(out, n + ".dat")
        return np.loadtxt(f) if os.path.exists(f) else None

    # check 1
    f1 = os.path.join(out, "c1_nom_coil.dat")
    if os.path.exists(f1):
        d = np.loadtxt(f1)
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        t = d[:, 0] * 1e3
        for k, lab in [(1, "no clamp"), (3, "1N4007"), (5, "1N4007 + 24 V zener")]:
            ax[0].plot(t, d[:, k] * 1e3, label=lab)
        ax[0].axhline(14, ls="--", c="k", lw=0.8); ax[0].axhline(35, ls=":", c="k", lw=0.8)
        ax[0].set_xlim(0, 15); ax[0].set_xlabel("ms"); ax[0].set_ylabel("coil current mA"); ax[0].legend()
        ax[0].set_title("Relay coil decay after e-stop opens (t=1 ms)")
        d2 = np.loadtxt(os.path.join(out, "c1_nom_bussw.dat"))
        t2 = d2[:, 0] * 1e3
        for k, lab in [(1, "no bleed"), (3, "1k bleed"), (5, "680R bleed")]:
            ax[1].plot(t2, d2[:, k], label=lab)
        ax[1].axhline(10, ls="--", c="k", lw=0.8)
        ax[1].set_xlabel("ms"); ax[1].set_ylabel("BUS_SW V"); ax[1].legend(); ax[1].set_xlim(0, 600)
        ax[1].set_title("BUS_SW decay after 87 opens (t=1 ms), idle")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check1_estop.png"), dpi=110); plt.close(fig)
    # check 2
    for n in ("c2_start_lo", "c2_rev_hi", "c2_rev_fallback_lo", "c2_start_fallback_empty"):
        d = load(n)
        if d is None:
            continue
        t = d[:, 0] * 1e3
        fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        ax[0].plot(t, d[:, 1], label="I battery"); ax[0].plot(t, d[:, 7], label="I motor L")
        ax[0].set_ylabel("A"); ax[0].legend()
        ax[1].plot(t, d[:, 3], label="BUS_SW"); ax[1].plot(t, d[:, 5], label="BUS_AO")
        ax[1].plot(t, d[:, 15], label="VSW seen by GPIO35"); ax[1].axhline(10, ls="--", c="k", lw=0.8)
        ax[1].set_ylabel("V"); ax[1].legend()
        ax[2].plot(t, d[:, 9], label="DFR1015 out"); ax[2].plot(t, d[:, 11], label="grip servo")
        ax[2].plot(t, d[:, 13], label="pan servo"); ax[2].axhline(4.8, ls="--", c="k", lw=0.8)
        ax[2].set_ylabel("V"); ax[2].set_xlabel("ms"); ax[2].legend()
        ax[0].set_title(n)
        fig.tight_layout(); fig.savefig(os.path.join(pd, n + ".png"), dpi=110); plt.close(fig)
    fig, ax = plt.subplots(figsize=(10, 4)); any_d = False
    for n in ("c2d_base_nss", "c2d_base", "c2d_f1_nobin", "c2d_f2_nobin_100u", "c2d_f3_nobin_100u_r100m",
              "c2d_r100m_only"):
        d = load(n)
        if d is None:
            continue
        any_d = True
        ax.plot(d[:, 0] * 1e6 - 500, d[:, 1], label=n)
    if any_d:
        ax.set_xlim(-10, 600); ax.set_xlabel("us after relay close"); ax.set_ylabel("battery A"); ax.legend()
        ax.set_title("ARM inrush (14.4 V / 0.04 ohm pack): BMS-trip fallbacks")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check2d_arm_inrush.png"), dpi=110)
    plt.close(fig)
    d = load("c2b_lowesr_long")
    if d is not None:
        fig, ax = plt.subplots(figsize=(9, 4)); t = d[:, 0] * 1e6
        for k, lab in [(1, "BUS_AO"), (3, "TMC bulk"), (5, "carrier 1"), (7, "carrier 2")]:
            ax.plot(t, d[:, k], label=lab)
        ax.set_xlim(990, 1150); ax.set_xlabel("us"); ax.set_ylabel("V"); ax.legend(); ax.set_title("J1 hot-plug, low-ESR bulk, 1.2 uH lead")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check2b_hotplug.png"), dpi=110); plt.close(fig)
    d = load("c2c_worst")
    if d is not None:
        fig, ax = plt.subplots(figsize=(9, 4)); t = d[:, 0] * 1e3
        ax.plot(t, d[:, 1], label="DevKitC 5V pin"); ax.plot(t, d[:, 3], label="3V3 at ESP32"); ax.plot(t, d[:, 5], label="3V3 at VL53L5CX")
        ax.axhline(3.0, ls="--", c="k", lw=0.8); ax.legend(); ax.set_xlabel("ms"); ax.set_title("USB logic supply, worst case")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check2c_usb.png"), dpi=110); plt.close(fig)
    d = load("c4_worst")
    if d is not None:
        fig, ax = plt.subplots(figsize=(10, 4)); t = d[:, 0] * 1e6
        for k, lab in [(1, "A: OC+4.7k/3V3"), (3, "A2: OC+10k/3V3 on board"), (5, "B: 10k/5V + 15k"), (7, "C: PP 5V 10k/20k")]:
            ax.plot(t, d[:, k], label=lab)
        ax.axhline(2.4, ls="--", c="k", lw=0.8); ax.axhline(0.8, ls="--", c="k", lw=0.8)
        ax.set_xlabel("us"); ax.legend(); ax.set_title("Encoder at ESP32 pin, 4 kHz, 1 m cable")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check4_encoder.png"), dpi=110); plt.close(fig)
    d = load("c5_cpm110p")
    if d is not None:
        fig, ax = plt.subplots(figsize=(10, 4)); t = d[:, 0] * 1e6
        ax.plot(t, d[:, 1], label="bus B ESP32 end"); ax.plot(t, d[:, 3], label="bus B sensor end (1.6 m)")
        ax.plot(t, d[:, 5], label="bus A ESP32"); ax.plot(t, d[:, 7], label="bus A sensor")
        ax.axhline(0.99, ls=":", c="k", lw=0.8); ax.axhline(2.31, ls=":", c="k", lw=0.8)
        ax.set_xlim(0, 12); ax.legend(); ax.set_xlabel("us"); ax.set_title("I2C, 110 pF/m ribbon")
        fig.tight_layout(); fig.savefig(os.path.join(pd, "check5_i2c.png"), dpi=110); plt.close(fig)


def sanitize(allres):
    """Flag values that are model artefacts so nobody quotes them (results stay, under 'artefacts')."""
    for nm, r in allres.items():
        res = r.get("results", {})
        art = {}
        if nm.startswith("c5_"):
            for k in [k for k in res if k.startswith("trise_") or k.startswith("tfall_")]:
                v = res[k]
                if isinstance(v, float) and (v < 0 or v > 1e-6):
                    art[k] = "bad .meas crossing (multiple edges); use edges.trise_*_max_ns"
        if nm.startswith("c2b_"):
            for k in ("vbusao_max", "vbusao_min"):
                if isinstance(res.get(k), float) and abs(res[k]) > 100:
                    art[k] = "ideal-switch bounce with no arc model; not physical"
        if nm == "c2_arm_hi":
            r["superseded"] = ("pre-rev-C1 run of the full deck (rev C1 re-run aborted on a timestep at relay "
                               "close); superseded by the c2d_* scenarios of 02d_arm_inrush.cir")
        for k in art:
            r.setdefault("artefacts", {})[k] = dict(value=res.pop(k), why=art[k])
    return allres


def evaluate(allres):
    """~20 asserts on the numbers the report quotes. Returns {check: dict(ok, value, limit, note)}."""
    ev = {}

    def chk(key, ok_fn, value, limit, note=""):
        try:
            ok = bool(ok_fn(value))
        except Exception:
            ok = False
        ev[key] = dict(ok=ok, value=value, limit=limit, note=note)

    R = lambda n, k: allres.get(n, {}).get("results", {}).get(k)
    worst_rel = max(R(n, "trelB_w") or 1 for n in ("c1_nom", "c1_L015", "c1_L05", "c1_v12")) - 1e-3
    chk("1a_relay_release_1N4007_worst_s", lambda v: v + 4e-3 <= 20e-3, worst_rel, "<= 16 ms (+4 ms mech <= 20 ms)")
    chk("1a_contact_peak_1N4007_V", lambda v: v < 30, R("c1_nom", "vswitchB_max"), "< 30 V")
    chk("1b_EN_estopped_12V_V", lambda v: v >= 0.75 * 3.3, R("c1_v12", "en_estopped"), ">= 2.48 V (0.75*VDD)")
    g14 = [(R(n, "t_gpio14_high") or 9) - 4e-3 for n in ("c1_nom", "c1_v12", "c1_c14_4n7", "c1_v12_c14_4n7")]
    chk("1c_GPIO14_detect_after_87a_s_worst", lambda v: v <= 5e-3, max(g14), "<= 5 ms after 87a makes",
        "with C14 4.7-10 nF")
    chk("1c_GPIO14_at_10V5_pack_not_detected", lambda v: v is None or v > 1, R("c1_v105", "t_gpio14_high"),
        "documents the low-pack blind spot -> ARM lockout < 11.5 V", "ok = GPIO14 never reaches VIH at 10.5 V")
    chk("1c_VSW_backup_decay_s", lambda v: v <= 0.4, max(R(n, "t10_nobleed") or 9 for n in ("c1_nom", "c1_lowload")),
        "<= 400 ms (backup detector only)")
    c2names = ["c2_start_lo", "c2_start_hi", "c2_rev_lo", "c2_rev_hi", "c2_rev_fallback_lo",
               "c2_rev_fallback_hi", "c2_start_fallback_empty"]
    chk("2a_battery_peak_motor_A", lambda v: v < 10, max(R(n, "ibat_pk") or 99 for n in c2names), "< 10 A BMS rating")
    chk("2a_VSW_seen_min_V", lambda v: v > 10.0, min(R(n, "vsw_as_seen_by_gpio35_min") or 0 for n in c2names),
        "> 10.0 V (no false ESTOP even without the 30-50 ms persistence)")
    chk("2a_brake_current_A_info", lambda v: v > 3.7, -min(R(n, "imotorL_min") or 0 for n in c2names),
        "> 3.7 A confirms the duty-ramp rule is required", "ok = finding reproduced")
    chk("2b_servo_stall_V", lambda v: v >= 4.7, min(R(n, "vservo_grip_min") or 0 for n in c2names + ["c2_servo_only_buck5v0"]),
        ">= 4.7 V (bring-up step 11, relaxed)")
    chk("2c_3V3_ESP32_worst_V", lambda v: v > 2.7, R("c2c_worst", "v33_esp_min"), "> 2.7 V (no reset; BOD 2.43 V)")
    if R("c2d_base", "ibat_pk") is not None:
        chk("2d_ARM_peak_base_A", lambda v: True, R("c2d_base", "ibat_pk"), "info (BMS SC threshold unknown)")
        chk("2d_fallback_order_monotone", lambda v: v[0] >= v[1] >= v[2] >= v[3],
            [R(n, "ibat_pk") for n in ("c2d_base", "c2d_f1_nobin", "c2d_f2_nobin_100u", "c2d_f3_nobin_100u_r100m")],
            "each fallback step must not raise the peak")
        chk("2d_I2t_vs_F1_A2s", lambda v: v < 10, max(R(n, "i2t_A2s") or 99 for n in allres if n.startswith("c2d_")),
            "< 10 A2s (F1 15 A melting I2t)")
    chk("2e_hotplug_TMC_V", lambda v: v < 25, max(R(n, "vtmc_bulk_max") or 99 for n in allres if n.startswith("c2b_")),
        "< 25 V cap rating")
    mc1 = allres.get("c3_tol1", {}).get("mc")
    if mc1:
        chk("3a_ladder_recentred_cal_min_margin_V", lambda v: v > 0.03, min(mc1["ladder_recentred"]["margins_cal"]),
            "> 30 mV (thin: go/no-go at bring-up)")
        chk("3b_VSW_pin_max_V", lambda v: v < 2.45, mc1["vsw_pin_at_14v6_max"], "< 2.45 V (11 dB)")
        chk("3c_FB_pin_max_1pct_V_at_11dB", lambda v: v < 2.45, mc1["fb_pin_max"], "< 2.45 V at 11 dB")
        chk("3e_encoder_10k15k_absmax_margin_V", lambda v: v > 0, mc1["enc_oc_10k15k"]["margin_absmax"], "> 0")
    chk("4_encoder_edge_spacing_s", lambda v: v > 10e-6, R("c4_worst", "edge_sep_B"), "> 10 us (PCNT filter 1 us)")
    ed = lambda n: allres.get(n, {}).get("edges", {}).get("trise_B_far_max_ns")
    chk("5_busB_rise_1m6_110pF_ns", lambda v: v < 300, ed("c5_cpm110p"), "< 300 ns @ 400 kHz")
    chk("5_busB_rise_2m0_110pF_ns_info", lambda v: v < 300, ed("c5_long2m_110p"), "< 300 ns (zero margin -> cap 1.8 m)")
    return ev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("--out", default="")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", default="")
    ap.add_argument("--merge", default="", help="existing results.json: keep its scenarios that were not re-run")
    ap.add_argument("--evaluate", default="", help="only sanitize + evaluate this results.json")
    a = ap.parse_args()
    if a.evaluate:
        allres = sanitize(json.load(open(a.evaluate)))
        ev = evaluate(allres)
        json.dump(allres, open(a.evaluate, "w"), indent=1)
        json.dump(ev, open(os.path.join(os.path.dirname(os.path.abspath(a.evaluate)), "evaluation.json"), "w"), indent=1)
        for k, v in ev.items():
            print("PASS" if v["ok"] else "FAIL", k, v["value"], v["limit"])
        return
    if not a.out:
        ap.error("--out is required")
    out = os.path.abspath(os.path.expanduser(a.out))
    for sub in ("netlists", "logs", "plots"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    pre = tuple(x for x in a.only.split(",") if x)
    scen = [s for s in SCEN if s["name"].startswith(pre)] if pre else SCEN
    allres = {}
    with ThreadPoolExecutor(max_workers=min(8, a.jobs)) as ex:
        for name, r in ex.map(lambda s: run(a.src, s, out), scen):
            allres[name] = r
            print(name, "errors:" if r["errors"] else "ok", r["errors"][:3] if r["errors"] else "")
    # check-1 data files carry a fixed name inside the netlist: rename per scenario
    for nm in ("c3_tol1", "c3_tol5"):
        if nm in allres:
            allres[nm]["mc"] = mc_stats(out, nm)
    for nm in allres:
        if nm.startswith("c5_") and os.path.exists(os.path.join(out, nm + ".dat")):
            allres[nm]["edges"] = i2c_edges(out, nm)
    if a.merge:
        old = json.load(open(a.merge))
        for k, v in old.items():
            allres.setdefault(k, v)
    allres = sanitize(allres)
    json.dump(allres, open(os.path.join(out, "results.json"), "w"), indent=1)
    ev = evaluate(allres)
    json.dump(ev, open(os.path.join(out, "evaluation.json"), "w"), indent=1)
    for k, v in ev.items():
        print("PASS" if v["ok"] else "FAIL", k, v["value"], v["limit"])
    try:
        plots(out, allres)
    except Exception as e:  # plots are optional
        print("plot error", e)
    print("wrote", os.path.join(out, "results.json"))


if __name__ == "__main__":
    main()
