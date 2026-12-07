import json, glob, os
R = os.path.expanduser("~/autocart/runs/dynamics/r2/full")
summ = {}
for v in sorted(os.listdir(R)):
    rows = []
    for f in glob.glob(f"{R}/{v}/results_*.json"):
        rows += json.load(open(f))
    rows = {r["name"]: r for r in rows}
    errs = [n for n, r in rows.items() if r.get("error")]
    print("=====", v, len(rows), "errors", errs[:3])
    S = {}
    # brake: min dyn margin per pose x v x mode (worse of fwd/rev)
    for pose in ("stow", "travel045", "raised090", "high_reach", "low_reach"):
        line = []
        for vv in ("0.10", "0.25", "0.39"):
            for mode in ("ramp0.4", "ramp0.8", "ramp1.5", "active", "power_cut", "locked"):
                ms = [rows.get(f"brk_{pose}_v{vv}_{mode}_{d}") for d in ("fwd", "rev")]
                ms = [m for m in ms if m]
                mm = min(1000 * (m.get("min_dynamic_margin_m") or 0) for m in ms)
                tip = any(m.get("tipped") for m in ms)
                nod = max((m["marks"].get("nod_max_deg") or 0) for m in ms)
                S[f"brk_{pose}_{vv}_{mode}"] = dict(fp=round(mm), tip=tip, nod=nod,
                                                    lidar=min([m["marks"].get("lidar_floor_hit_m") for m in ms if m["marks"].get("lidar_floor_hit_m")] or [None]),
                                                    dec=max((m.get("extras") or {}).get("peak_long_dec", 0) for m in ms))
                line.append("%s%d" % ("T" if tip else "", round(mm)))
        print("brk %-10s" % pose, " | ".join(" ".join(line[i:i + 6]) for i in (0, 6, 12)))
    # turn: not in full; push
    for pose in ("stow", "travel045", "raised090", "high_reach", "low_reach"):
        st = {d: rows.get(f"psh_step_{pose}_{d}") for d in [str(a) for a in range(0, 360, 30)] + ["down", "up"]}
        rp = {d: rows.get(f"psh_ramp_{pose}_{d}") for d in [str(a) for a in range(0, 360, 30)]}
        tipped = [d for d, r in st.items() if r and r.get("tipped")]
        tilt = {d: r.get("max_tilt_deg") for d, r in st.items() if r}
        ftip = {d: (r["marks"].get("F_tip_N") if r else None) for d, r in rp.items()}
        frock = {d: (r["marks"].get("F_rock_N") if r else None) for d, r in rp.items()}
        S[f"push_{pose}"] = dict(step_tipped=tipped, step_tilt=tilt, ramp_Ftip=ftip, ramp_Frock=frock)
        mt = max(tilt.values())
        print("psh %-10s step10 tipped=%s maxtilt=%.2f (dir %s) | ramp Ftip min=%s | Frock fwd=%s" % (
            pose, tipped, mt, max(tilt, key=tilt.get), min([x for x in ftip.values() if x] or [None]), frock.get("0")))
    summ[v] = S
json.dump(summ, open(os.path.expanduser("~/autocart/runs/dynamics/r2/full_summary.json"), "w"), indent=1)
