"""Summarise the review re-check: python recheck_summ.py data/recheck/<cond>/results_*.json ... (one dir per condition)."""
import glob
import json
import os
import re
import sys

for d in sys.argv[1:]:
    rows = []
    for f in glob.glob(os.path.join(d, "results_*.json")):
        rows += json.load(open(f))
    print(f"## {os.path.basename(d.rstrip('/'))}  ({len(rows)} runs)")
    groups = {}
    for r in rows:
        n = r["name"]
        if "_seq_" in n:
            g = "seq " + re.search(r"_mu([\d.]+)", n).group(0)
        elif "_stop" in n:
            g = "stop+retry" if "_retry" in n else "stop (no retry)"
        else:
            m = re.search(r"elev_(in|out)_(up|down)_y\+30_v0.30_mu([\d.]+)_square_r([+-]\d+)", n)
            hard = (m.group(1), m.group(2)) in (("in", "up"), ("out", "down"))
            g = f"recipe mu{m.group(3)} {'hard' if hard else 'easy'}"
        groups.setdefault(g, []).append(r)
    for g in sorted(groups):
        rr = groups[g]
        ok = [r for r in rr if r["passed"]]
        mk = [r.get("marks") or {} for r in rr]
        vmin = [m.get("v_min_crossing") for m in mk if m.get("v_min_crossing") is not None]
        tries = [m.get("tries", 1) for m in mk]
        legs = 2 if g.startswith("seq") else 1
        retried = sum(1 for t in tries if t > legs)
        print(f"- {g}: {len(ok)}/{len(rr)} pass; v_min min {min(vmin) if vmin else None}; "
              f"max tilt {max(r['max_tilt_deg'] or 0 for r in rr):.2f}; ilim_s max {max(m.get('ilim_s') or 0 for m in mk)}; "
              f"runs needing a retry {retried}; peak A {max(m.get('peak_wheel_A') or 0 for m in mk)}; "
              f"t_end max {max(m.get('t_cross') or 0 for m in mk)}")
        for r in rr:
            if not r["passed"]:
                m = r.get("marks") or {}
                print(f"    FAIL {r['name']}: {m.get('outcome')} tries {m.get('tries')} "
                      f"{[c['check'] for c in r['failed_checks']]} {r.get('contact_counts')} err={bool(r.get('error'))}")
