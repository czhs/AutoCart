"""Print compact tables from shelf_pick_{low,high}.json, cover_c1_h*.json, table_c1.json."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))


def ld(n):
    p = os.path.join(HERE, n)
    return json.load(open(p)) if os.path.exists(p) else None


def cellstr(r):
    if not r.get("reach"):
        return "  --  "
    return f"{r['sf_static']:.2f}/{r['sf_dyn']:.2f}{'' if r['ok'] else '*'}"


for which in ("low", "high"):
    R = ld(f"shelf_pick_{which}.json")
    if not R:
        continue
    print(f"\n== shelf_pick {which}: static/dyn SF (0.25 kg d<=100, 0.05 kg d150), '*' = fails SF rule, '--' = no clear IK")
    keys = sorted({(r["board"], r["z_ref"]) for r in R})
    for b, zr in keys:
        print(f"-- board {b:.0f}, z_ref {zr:.0f} (base bottom {zr + 132:.0f}; z_arm C1a {zr + 180:.0f} / C1b {zr + 120:.0f})")
        faces = sorted({r["face"] for r in R if r["board"] == b and r["z_ref"] == zr})
        print("   h  d   " + " ".join(f"F{int(f):>5}     " for f in faces))
        for h in sorted({r["h"] for r in R}):
            for d in sorted({r["d"] for r in R}):
                row = []
                for f in faces:
                    rr = [r for r in R if r["board"] == b and r["z_ref"] == zr and r["h"] == h and r["d"] == d and r["face"] == f]
                    row.append(f"{cellstr(rr[0]) if rr else '':>11}")
                print(f"  {int(h):>3} {int(d):>3} " + " ".join(row))
    ok = [r for r in R if r.get("reach")]
    if ok:
        print("   headroom used over board: max", max(r["headroom_used_over_board"] for r in ok), "min", min(r["headroom_used_over_board"] for r in ok),
              "; lowest jaw z", min(r["jaw_lowest_z"] for r in ok), "; min link clearance margin", min(r["clear_min"] for r in ok))
for h in (50, 120):
    C = ld(f"cover_c1_h{h}.json")
    if C:
        print(f"\n== cover h{h}: {sum(c['ok'] for c in C)}/{len(C)}, static SF>=3: {sum(1 for c in C if c['ok'] and c['sf_static'] >= 3)}, "
              f"dyn>=2: {sum(1 for c in C if c['ok'] and c['sf_dyn'] >= 2)}; min static {min((c['sf_static'] for c in C if c['ok']), default=None)}")
T = ld("table_c1.json")
if T:
    print("\n== table (best over z_ref inside window): edge T d -> C1a (z_ref<=780) / C1b (z_ref<=840)")
    for e in (420.0, 340.0):
        for t in (720.0, 760.0):
            for d in (100.0, 200.0, 250.0):
                rows = [r for r in T if r["edge"] == e and r["T"] == t and r["d"] == d and r.get("sf_static")]
                def best(lim):
                    c = [r for r in rows if r["z_ref"] <= lim]
                    if not c:
                        return "none"
                    b = max(c, key=lambda r: (r["ok"], r["sf_static"]))
                    return f"{b['sf_static']:.2f}/{b['sf_dyn']:.2f}@zr{b['z_ref']:.0f}{'' if b['ok'] else '*'}"
                print(f"  edge {e:.0f} T{t:.0f} d{d:.0f}: C1a {best(780)}  C1b {best(840)}")
