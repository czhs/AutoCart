"""Summarise c3_screen_*.json (light, read-only)."""
import json, glob, collections
R = []
for f in sorted(glob.glob("c3_screen_*of*.json")):
    R += json.load(open(f))
by = collections.defaultdict(list)
for r in R:
    c = r["cfg"]; by[(c["xp"], c["yp"], c["zb"], c["yaw"])].append(r)
rows = []
for k, L in by.items():
    low = [r for r in L if "board" in r]; bn = [r for r in L if "mode" in r]
    nl = sum(r["ok"] for r in low); nr = sum(r["reach"] for r in low)
    sfmin = min([r["best"]["sf"] for r in low if r["best"]] or [0])
    b_t = sum(r["ok"] for r in bn if r["mode"] == "today"); b_f = sum(r["ok"] for r in bn if r["mode"] == "feet")
    fails = [f"h{int(r['h'])}d{int(r['d'])}{'m' if r['mid'] else ''}:{(r['best'] or {}).get('sf','-')}/{(r['best'] or {}).get('sf_dyn','-')}" for r in low if not r["ok"]]
    rows.append((nl, b_t + b_f, k, nr, len(low), sfmin, b_t, b_f, fails))
rows.sort(key=lambda t: (-t[0], -t[1]))
print("xp yp zb yaw | low ok/reach/n | bin today/feet (of 2) | low fails (static/dyn)")
for nl, nb, k, nr, n, sfmin, bt, bf, fails in rows:
    print(k, f"| {nl}/{nr}/{n} | {bt}/{bf} |", " ".join(fails))
