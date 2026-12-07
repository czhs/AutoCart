import json, glob, os
R = os.path.expanduser("~/autocart/runs/dynamics/r2/tausweep")
taus = (0.6, 0.8, 1.0, 1.18, 1.4, 1.74, 4.4)
out = {}
for v in sorted(os.listdir(R)):
    fs = glob.glob(f"{R}/{v}/results_*.json")
    if not fs: continue
    rows = {r["name"]: r for r in json.load(open(fs[0]))}
    print("=====", v)
    out[v] = {}
    for feat in ("threshold13", "lip6", "elev_enter", "elev_exit"):
        for yaw in (0, 30):
            for mu in (None, 0.5):
                cells = []
                for t in taus:
                    n = f"ter_{feat}_yaw{yaw}_v0.10" + ("" if mu is None else f"_mu{mu}") + f"_tau{t}"
                    r = rows.get(n)
                    ok = bool(r and r["marks"].get("goal_reached"))
                    cells.append(ok)
                # smallest tau above which every larger tau passes
                tmin = None
                for i in range(len(taus)):
                    if all(cells[i:]):
                        tmin = taus[i]; break
                key = f"{feat}_yaw{yaw}_mu{mu or 1.0}"
                out[v][key] = dict(pass_by_tau=dict(zip(map(str, taus), cells)), tau_min=tmin,
                                   sf_stock=None if not tmin else round(1.18 / tmin, 2), sf_fallback=None if not tmin else round(1.74 / tmin, 2))
                print("%-28s %s  tau_min=%s  SF stock=%s fallback=%s" % (key, "".join("P" if c else "." for c in cells), tmin,
                      out[v][key]["sf_stock"], out[v][key]["sf_fallback"]))
json.dump(out, open(os.path.expanduser("~/autocart/runs/dynamics/r2/tausweep_summary.json"), "w"), indent=1)
