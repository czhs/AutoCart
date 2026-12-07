import json, glob, os
R = os.path.expanduser("~/autocart/runs/dynamics/r2/var")
order = [x + "+soft" for x in ["base","base+basket2","base+basket4","base+elbow0","base+elbow180","cc","cc+basket2","cc+basket4","cc+elbow0","cc+elbow180",
         "cc+elbow0+basket4","cc+gap13+battaft90","cc+gap13+battaft90+elbow0","cc+gap13+battaft90+elbow0+basket4"]]
out = {}
for v in order:
    f = glob.glob(f"{R}/{v}/results_*.json")
    if not f: continue
    rows = {r["name"]: r for r in json.load(open(f[0]))}
    errs = [n for n, r in rows.items() if r.get("error")]
    def mk(n, k):
        return (rows.get(n) or {}).get("marks", {}).get(k)
    def row(n): return rows.get(n) or {}
    o = dict(errors=errs)
    for pose in ("high_reach", "raised090"):
        tips = {d: mk(f"psh_ramp_{pose}_{d}", "F_tip_N") for d in range(0, 360, 30)}
        back = [tips[d] for d in (120, 150, 180, 210, 240) if tips[d] is not None]
        o[f"{pose}_Ftip_back"] = min(back) if back else None
        alls = [x for x in tips.values() if x is not None]
        o[f"{pose}_Ftip_all"] = min(alls) if alls else None
        o[f"{pose}_Frock_fwd"] = mk(f"psh_ramp_{pose}_0", "F_rock_N")
        st = [row(f"psh_step_{pose}_{d}") for d in (120, 150, 180, 210, 240)]
        o[f"{pose}_step10_back"] = dict(tipped=any(r.get("tipped") for r in st), max_tilt=max((r.get("max_tilt_deg") or 0) for r in st))
    for n in ("psh_step_high_reach_0_F4", "psh_step_high_reach_0_F7", "psh_step_high_reach_0", "psh_step_raised090_0", "psh_step_travel045_0",
              "psh_step_high_reach_90", "psh_step_high_reach_270"):
        r = row(n)
        o[n[9:]] = dict(tilt=r.get("max_tilt_deg"), tipped=r.get("tipped"), lidar=mk(n, "lidar_floor_hit_m"))
    for pose in ("stow", "raised090", "high_reach"):
        for nm in ("locked_fwd", "locked_rev", "active_fwd"):
            n = f"brk_{pose}_v0.39_{nm}"; r = row(n)
            m = r.get("min_dynamic_margin_m")
            o[f"brk_{pose}_{nm}"] = dict(fp_mm=None if m is None else round(1000 * m), tilt=r.get("max_tilt_deg"), nod=mk(n, "nod_max_deg"),
                                        lidar=mk(n, "lidar_floor_hit_m"), tipped=r.get("tipped"))
    for nm in ("threshold13_yaw0", "threshold13_yaw30", "lip6_yaw0", "elev_enter_yaw0", "elev_exit_yaw0"):
        for v_ in ("0.20", "0.25"):
            n = f"ter_{nm}_v{v_}"; r = row(n)
            o[f"ter_{nm}_{v_}"] = dict(goal=mk(n, "goal_reached"), air=r.get("drive_wheel_airborne_max_episode_s"),
                                     lowtrac=mk(n, "lowtrac_max_s"), ilim=(r.get("extras") or {}).get("left", {}).get("ilim_longest_s"))
    out[v] = o
json.dump(out, open(os.path.expanduser("~/autocart/runs/dynamics/r2/var_summary.json"), "w"), indent=1)
keys = ["high_reach_Ftip_back", "raised090_Ftip_back", "high_reach_Ftip_all", "high_reach_Frock_fwd", "raised090_Frock_fwd"]
print("%-36s" % "variant" + " ".join("%10s" % k[:10] for k in keys) + "  step10back(hr) | nod F4/F7/F10 tilt | 270 | brk hr locked fwd/rev fp, active nod")
for v, o in out.items():
    print("%-36s" % v + " ".join("%10s" % o[k] for k in keys),
          o["high_reach_step10_back"], "|", o["high_reach_0_F4"]["tilt"], o["high_reach_0_F7"]["tilt"], o["high_reach_0"]["tilt"], "|", o["high_reach_270"]["tilt"],
          "|", o["brk_high_reach_locked_fwd"]["fp_mm"], o["brk_high_reach_locked_rev"]["fp_mm"], o["brk_high_reach_active_fwd"]["nod"], o["brk_high_reach_active_fwd"]["lidar"], "err", len(o["errors"]))
print()
for v, o in out.items():
    print("%-36s" % v, " ".join("%s:%s/%s/%s" % (k[4:].replace("_yaw", "y"), int(bool(x["goal"])), x["air"], x["lowtrac"]) for k, x in o.items() if k.startswith("ter_")))
