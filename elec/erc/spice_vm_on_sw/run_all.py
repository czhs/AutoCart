#!/usr/bin/env python3
"""AutoCart rev C - ngspice runner for elec/spice/*.cir.

Usage (on gpu-4090, conda env autocart):
    nice -n 10 python run_all.py --src <dir with .cir> --out ~/autocart/runs/spice/<run>

Each scenario = one netlist + parameter overrides (text-substituted between *BEGIN_PARAMS / *END_PARAMS)
+ @TOKEN@ substitutions. ngspice runs in batch mode, <= 8 in parallel. Every "RESULT key value" line is
collected into results.json; pass/fail rules are evaluated in evaluate(); plots go to <out>/plots.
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
              ("c1_lowload_L05", {"PBUCK": 0.06, "LCOIL": 0.5})]:
    base = {"VAO": 14.6, "LCOIL": 0.3, "PBUCK": 0.15, "TMECH87A": "3m"}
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


add2("c2_arm_hi", {"VOC": 14.4, "RBAT": 0.04, "RELAY_INIT": 0, "SERVO_STALL": 0, "DIRL": 0, "DIRR": 0,
                   "TSTOP": "30m"}, {"TSTOP": "30m", "TSTOPM": "29m", "TMIN0": "20m", "TMEAS0": "20m", "TMEAS1": "30m"})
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
    base = {"VOAK": 0}; base = {"VDOK": 0.40, "VGND": 0.010}; base.update(p)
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
    for k, v in sc["params"].items():
        if k in pars:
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
    d = load("check1_coil") if False else None
    for n in ("c1_nom",):
        pass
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
    for n in ("c2_start_lo", "c2_rev_hi", "c2_rev_fallback_lo", "c2_arm_hi", "c2_start_fallback_empty"):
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = os.path.abspath(os.path.expanduser(a.out))
    for sub in ("netlists", "logs", "plots"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    scen = [s for s in SCEN if s["name"].startswith(a.only)] if a.only else SCEN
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
    json.dump(allres, open(os.path.join(out, "results.json"), "w"), indent=1)
    try:
        plots(out, allres)
    except Exception as e:  # plots are optional
        print("plot error", e)
    print("wrote", os.path.join(out, "results.json"))


if __name__ == "__main__":
    main()
