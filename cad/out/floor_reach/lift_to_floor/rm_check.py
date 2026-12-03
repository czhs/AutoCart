"""Concept 1 (C1a + C1-Y bin): REAL-MESH re-check of the box-model solutions.  SO-100 link vendor-mesh vertices (stride 2, wrist
camera on) vs the real tessellated CadQuery solids of base.py (storage_bin / divider / drawer sled skipped: the bin moves to +Y in
C1-Y and is a box here), mast.py (lift carriage group placed at z_arm = z_ref + 180, C1a), head.py and the stage parts
(robot_b.stage_parts0 at (r, z_ref): today's stage solids incl. the UNCUT carrier and the old loop clips -> conservative).
VTK implicit distance (robot_b._implicit/_eval).  Poses: shelf_pick_lowY_f195 (C1-Y low board), shelf_pick_high, cover_c1Y_f195_h50.
    python3 rm_check.py -> rm_check.json"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c1model as M
B = M.B
SKIP = ("base/storage_bin", "base/basket_divider_1", "base/drawer_sled", "base/drawer_stop_tab")


def cands(r, zr):
    base_p, head_p = B.static_subs()
    mov = B.mast_split()
    za = zr + M.DROP
    out = [("base/" + n, w, np.zeros(3)) for n, _, w in base_p] + [("head/" + n, w, np.zeros(3)) for n, _, w in head_p]
    for n, _, w in B.mast_parts(300.0):
        out.append(("mast/" + n, w, np.array([0, 0, za - 300.0]) if n in mov else np.zeros(3)))
    for n, _, w, mv in B.stage_parts0():
        out.append(("stage/" + n, w, np.array([r if mv else 0.0, 0.0, zr])))
    return [c for c in out if c[0] not in SKIP]


def check(q5, r, zr):
    pts = B.so_points_world(B.q_from(q5), r, zr, stride=2, links=B.MOVING_LINKS)
    res = []
    for name, wp, off in cands(r, zr):
        I = B._implicit(name, wp)
        if I is None:
            continue
        imp, lo, hi = I
        for ln, P in pts.items():
            Pl = P - off
            sel = Pl[np.all((Pl > lo - 30) & (Pl < hi + 30), axis=1)]
            if len(sel):
                res.append((round(float(B._eval(imp, sel).min()), 1), ln, name))
    res.sort()
    return res[:4]


if __name__ == "__main__":
    out = []
    for fn, tag in (("shelf_pick_lowY_f195.json", "low"), ("shelf_pick_high.json", "high"), ("cover_c1Y_f195_h50.json", "coverY")):
        for c in json.load(open(os.path.join(HERE, fn))):
            if not c.get("q"):
                continue
            rr = check(c["q"], c["r"], c["z_ref"])
            row = dict(set=tag, key={k: c.get(k) for k in ("board", "h", "d", "face", "x", "y", "z_ref", "r", "approach", "ok")},
                       real_min=rr[0][0] if rr else None, worst=rr)
            out.append(row); print(row, flush=True)
    json.dump(out, open(os.path.join(HERE, "rm_check.json"), "w"), indent=0)
    for tag in ("low", "high", "coverY"):
        v = [o["real_min"] for o in out if o["set"] == tag and o["real_min"] is not None]
        print(tag, "n", len(v), "min real-mesh mm", min(v) if v else None, "n<5", sum(1 for x in v if x < 5), "n<0", sum(1 for x in v if x < 0))
