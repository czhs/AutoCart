"""Max item mass with static SF >= 3 AND dynamic SF >= 2 (loads_tol definitions, 11 V hot, SO-100 x1.2, real wrist camera) at every
basket grasp already found by binY.py cover (C1-Y, first-feasible solution, not SF-optimised) and by cover_c1.py (-Y bin).
    python3 payload_scan.py -> payload_scan.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import c1model as M


def maxpay(q):
    s = M.sf(q, 0.0)
    if not (s["static"] >= 3 and s["dyn"] >= 2):
        return 0.0
    lo, hi = 0.0, 0.8
    for _ in range(14):
        m = 0.5 * (lo + hi); s = M.sf(q, m)
        lo, hi = (m, hi) if (s["static"] >= 3 and s["dyn"] >= 2) else (lo, m)
    return round(lo, 3)


out = {}
for fn in sys.argv[1:] or ["cover_c1Y_f195_h50.json", "cover_c1_h50.json"]:
    p = os.path.join(HERE, fn)
    if not os.path.exists(p):
        continue
    rows = []
    for c in json.load(open(p)):
        if c.get("ok"):
            rows.append(dict(x=c["x"], y=c["y"], z_ref=c["z_ref"], pan=c.get("pan_deg"), sf25=c["sf_static"], maxpay=maxpay(c["q"])))
    out[fn] = rows
    mp = sorted(r["maxpay"] for r in rows)
    print(fn, "n", len(rows), "maxpay min/median", mp[0] if mp else None, mp[len(mp) // 2] if mp else None,
          ">=0.25:", sum(x >= 0.25 for x in mp), ">=0.10:", sum(x >= 0.10 for x in mp), ">=0.05:", sum(x >= 0.05 for x in mp))
json.dump(out, open(os.path.join(HERE, "payload_scan.json"), "w"), indent=0)
