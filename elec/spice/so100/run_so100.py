#!/usr/bin/env python3
"""AutoCart rev C4: ngspice runs for the SO-100 arm branch (so100_bus.cir). Inrush (ARM), grasp hold, 3-joint jam,
J12S hot-plug, and the elbow-variant control (module absent).

Usage (gpu-4090, conda env autocart, ngspice in the env):
    nice -n 10 python run_so100.py --out <dir>        -> <dir>/results_so100.json + one .log/.dat per scenario
Pass/fail limits are in LIMITS; the markdown table goes to stdout (pasted into electrical_design.md section 18).
"""
import argparse, json, os, re, subprocess
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = dict(VOC=14.0, RBAT=0.04, ITRIP=3.22, TREL="5m", RELAY_INIT=0, ARMLOAD=0, TSTART="5m", TREL2=1.5, TSTOP="30m",
            CSRV="1n", ESRSRV=0.05, ESR470=0.12, ARMPRESENT=1, HOTPLUG=0, TPLUG="5m", DIODES=0, OPENGND=0, ISO=1, IMOVE=0)
TOK = dict(TSTOP="30m", TSTOPM="29m", TMIN0="1m")
S6x47 = dict(CSRV="282u", ESRSRV=0.05)
SC = [
    # ARM (relay closes into every BUS_SW bulk capacitor) at the highest robot-side voltage, stiff battery
    ("arm_elbow_variant", dict(ARMPRESENT=0), {}, "ARM inrush, SO-100 not fitted (elbow variant / J12S capped): control vs rev C2"),
    ("arm_so100", {}, {}, "ARM inrush with the SO-100 lead (470 uF at the deck), servo caps ~0"),
    ("arm_so100_srvcaps", dict(**S6x47), {}, "ARM inrush, + 6 x 47 uF low-ESR inside the servos (unknown, upper case)"),
    ("arm_so100_lowesr", dict(ESR470=0.05, **S6x47), {}, "ARM inrush, low-ESR 470 uF + servo caps (worst I2t)"),
    # grasp hold and jam at the 12.0 V mission stop (pack sagging), soft battery
    ("hold_lo", dict(VOC=12.25, RBAT=0.10, RELAY_INIT=1, ARMLOAD=1, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "3.5 A grasp hold, pack 12.25 V open-circuit (12.0 V loaded stop)"),
    ("jam_lo", dict(VOC=12.25, RBAT=0.10, RELAY_INIT=1, ARMLOAD=2, TSTOP="60m"), dict(TSTOP="60m", TSTOPM="59m", TMIN0="4.9m"),
     "3-joint jam step at 5 ms (9.6 A), pack at the stop"),
    ("jam_release_hi", dict(VOC=14.0, RBAT=0.04, RELAY_INIT=1, ARMLOAD=2, TREL2="20m", TSTOP="40m", **S6x47),
     dict(TSTOP="40m", TSTOPM="39m", TMIN0="4.9m"), "jam at 14.0 V released at 20 ms (inductive overshoot at the servos)"),
    # J12S mated with the relay closed (forbidden; sizes the spark and the overshoot at the servos)
    ("hotplug_j12s", dict(RELAY_INIT=1, HOTPLUG=1, **S6x47), dict(TMIN0="1m"), "SO-100 lead mated live at 14.0 V (rule: never)"),
    ("hotplug_j12s_lowesr", dict(RELAY_INIT=1, HOTPLUG=1, ESR470=0.05, ESRSRV=0.02, CSRV="282u"), dict(TMIN0="1m"), "hot-plug, low-ESR caps"),
    # rev C4.1 (review): diode-drop bridge option, idle at the 14.0 V surface charge and hold/jam at the stop
    ("diode2_idle_hi", dict(VOC=14.0, RBAT=0.04, RELAY_INIT=1, DIODES=1, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "diode2 option, idle at 14.0 V (servo max vs a 12.6 V limit)"),
    ("diode2_hold_lo", dict(VOC=12.25, RBAT=0.10, RELAY_INIT=1, ARMLOAD=1, DIODES=1, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "diode2 option, 3.5 A hold at the 12.0 V stop"),
    # rev C4.1: ground-fault guard numbers (vsw seen by GPIO35 minus the servo-side voltage)
    ("guard_hold_normal", dict(VOC=12.25, RBAT=0.10, RELAY_INIT=1, ARMLOAD=1, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "3.5 A hold, return intact: normal guard quantity"),
    ("guard_move_normal", dict(VOC=13.2, RBAT=0.06, RELAY_INIT=1, IMOVE=1.5, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "1.5 A moving, return intact: normal guard quantity"),
    ("guard_open_noiso", dict(VOC=13.2, RBAT=0.06, RELAY_INIT=1, IMOVE=1.5, OPENGND=1, ISO=0, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "1.5 A moving, J12 '-' open, NO isolator: return through the USB grounds"),
    ("guard_open_noiso_hold", dict(VOC=13.2, RBAT=0.06, RELAY_INIT=1, ARMLOAD=1, OPENGND=1, ISO=0, TSTOP="40m"), dict(TSTOP="40m", TSTOPM="39m", TMIN0="10m"),
     "3.5 A hold, J12 '-' open, NO isolator"),
    # (open return WITH the ADuM3160: no galvanic path, the bus simply drops out; not simulated: the floating node does not converge)
]
LIMITS = dict(vadapter_max=14.6, vadapter_min_hold=11.0, vsw_seen_by_gpio35_min=10.0, i2t_f7_melt_A2s=30.0)


def render(name, upd, tok, out):
    txt = open(os.path.join(HERE, "so100_bus.cir")).read()
    p = dict(BASE); p.update(upd)
    t = dict(TOK); t.update(tok); t.update(OUTDIR=out, NAME=name)
    line = ".param " + " ".join(f"{k}={v}" for k, v in p.items())
    txt = re.sub(r"\*BEGIN_PARAMS.*?\*END_PARAMS", "*BEGIN_PARAMS\n" + line + "\n*END_PARAMS", txt, flags=re.S)
    for k, v in t.items():
        txt = txt.replace(f"@{k}@", str(v))
    path = os.path.join(out, name + ".cir")
    open(path, "w").write(txt)
    return path, p


def run(sc, out):
    name, upd, tok, what = sc
    path, p = render(name, upd, tok, out)
    r = subprocess.run(["ngspice", "-b", path], capture_output=True, text=True, timeout=900)
    log = r.stdout + r.stderr
    open(os.path.join(out, name + ".log"), "w").write(log)
    res = {}
    for m in re.finditer(r"^RESULT (\S+) (\S+)", log, re.M):
        try:
            res[m.group(1)] = float(m.group(2))
        except ValueError:
            res[m.group(1)] = None
    errs = [l for l in log.splitlines() if "rror" in l][:5]
    return name, dict(what=what, params=p, results=res, errors=errs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with ThreadPoolExecutor(a.workers) as ex:
        allr = dict(ex.map(lambda s: run(s, a.out), SC))
    json.dump(dict(limits=LIMITS, scenarios=allr), open(os.path.join(a.out, "results_so100.json"), "w"), indent=1)
    keys = ["ibat_pk", "if7_pk", "i2t_f7_A2s", "vbusao_min", "vadapter_min", "vadapter_max", "vsw_seen_by_gpio35_min", "ijam_max", "vguard_max", "iusbgnd_end"]
    print("| scenario | " + " | ".join(keys) + " |")
    print("|---|" + "---|" * len(keys))
    for n, d in allr.items():
        r = d["results"]
        print(f"| {n} | " + " | ".join("-" if r.get(k) is None else f"{r[k]:.3g}" for k in keys) + " |")
        if d["errors"]:
            print("   errors:", d["errors"])


if __name__ == "__main__":
    main()
