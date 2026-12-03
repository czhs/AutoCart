"""Concept 1: basket-floor coverage (UNLOAD anywhere in the bin), box model.  Bin floor top z 114 (today, on the drawer),
walls cut to 40 mm (rim 154).  Grid = basket_feet/cover.py (6 x 5 item centres, 25 mm in from the walls).  Item h: TCP at
floor + h/2.  Approach top-down, then 15/30/45 deg tilts at 12 azimuths (cover.py set).  Stage r free 0..339; stage z_ref tried
in the order of ZRS (lift free, so any z_ref inside the variant window is allowed).  PASS = links >= 5 mm from robot / stage,
>= 3 mm from the bin walls, >= 2 mm from the bin floor, stage >= 5 mm from bin / tray / laptop, AND a straight lift-out
(along -approach) until the item bottom is 10 mm over the rim.  Static / dynamic SF at 0.25 kg recorded (not a pass rule).
    PYTHONDONTWRITEBYTECODE=1 ITEM_H=50 python3 cover_c1.py  -> cover_c1_h<H>.json"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import shelf_pick as S
XS = [110.0, 150.0, 190.0, 230.0, 270.0, 300.0]
YS = [-175.0, -145.0, -115.0, -85.0, -55.0]
ZRS = [float(z) for z in os.environ.get("ZRS", "184,160,210,240").split(",")]
SEEDS = [(0, 2.6, -1.0, -1.5, 0), (0, 2.2, -0.6, -1.6, 0), (0.6, 2.5, -0.8, -1.6, 0), (-0.6, 2.5, -0.8, -1.6, 0),
         (1.2, 2.4, -0.9, -1.5, 0), (-1.2, 2.4, -0.9, -1.5, 0), (0, 1.66, -0.46, 0.03, 0), (0, 2.0, -1.5, 0.0, 0),
         (0.9, 3.4, -1.35, -0.8, 2.5), (-0.9, 3.4, -1.35, -0.8, -2.5), (0.2, 3.44, -1.28, -0.93, 3.0), (-0.2, 3.44, -1.28, -0.93, -3.0)]


def apprs():
    out = [np.array([0, 0, -1.0])]
    for t in (15.0, 30.0, 45.0):
        for az in range(0, 360, 30):
            a, tt = math.radians(az), math.radians(t)
            out.append(np.array([math.sin(tt) * math.cos(a), math.sin(tt) * math.sin(a), -math.cos(tt)]))
    return out


def cell(args):
    x, y, h = args
    M = S._M["M"]; B = M.B
    zg = M.BIN_FLOOR + h / 2.0
    rise = (M.BIN_FLOOR + M.BIN_WALL_H + 10.0) - M.BIN_FLOOR      # item bottom from the floor to rim + 10
    t0 = time.time(); last = None
    for zr in ZRS:
        boxes0 = None
        for a in apprs():
            tgt = np.array([x, y, zg])
            for q, r in S.ik(M, tgt, a, zr, SEEDS, (0.0, 100.0, 170.0, 240.0)):
                boxes = M.stage_boxes(r, zr) + M.fixed_boxes(zr) + M.bin_boxes()
                c = M.clearance(q, r, zr, boxes)
                if c[0] < 0:
                    last = f"grasp {c[1]} {c[2]}"; continue
                sr = M.stage_vs_robot(r, zr)
                if sr[0] < 5.0:
                    last = f"stage {sr}"; continue
                ok, qq, cmin = True, q, c[0]
                n = 4
                for k in range(1, n + 1):
                    tk = tgt + np.array([0, 0, rise * k / n])            # straight up (item hangs vertically)
                    sol = S.ik(M, tk, a, zr, [qq], None, r_fix=r)
                    if not sol or float(np.max(np.abs(sol[0][0] - qq))) > 0.6:
                        ok = False; last = "lift-out IK"; break
                    qq = sol[0][0]
                    ck = M.clearance(qq, r, zr, boxes)
                    cmin = min(cmin, ck[0])
                    if ck[0] < 0:
                        ok = False; last = f"lift-out {ck[1]} {ck[2]}"; break
                if not ok:
                    continue
                s_ = M.sf(q, 0.25)
                return dict(x=x, y=y, h=h, ok=True, z_ref=zr, r=round(r, 1), tilt=round(math.degrees(math.acos(-a[2]))),
                            pan_deg=round(math.degrees(q[0]), 1), sf_static=float(s_["static"]), sf_dyn=float(s_["dyn"]),
                            clear_min=round(cmin, 1), secs=round(time.time() - t0), q=[round(float(v), 3) for v in q])
    return dict(x=x, y=y, h=h, ok=False, why=last, secs=round(time.time() - t0))


if __name__ == "__main__":
    h = float(os.environ.get("ITEM_H", "50"))
    jobs = [(x, y, h) for y in YS for x in XS]
    with ProcessPoolExecutor(int(os.environ.get("NP", "9")), initializer=S._init) as ex:
        res = list(ex.map(cell, jobs))
    json.dump(res, open(os.path.join(HERE, f"cover_c1_h{int(h)}.json"), "w"), indent=0)
    print(f"== bin floor 114 / walls 40 (rim 154), item {h:.0f}: {sum(c['ok'] for c in res)}/{len(res)} cells; "
          f"SF>=3 static: {sum(1 for c in res if c['ok'] and c['sf_static'] >= 3)}")
    print("   y\\x  " + " ".join(f"{int(x):>14}" for x in XS))
    for y in YS:
        row = []
        for x in XS:
            c = next(c for c in res if c["x"] == x and c["y"] == y)
            row.append(f"{('z%d r%d t%d sf%.1f' % (c['z_ref'], c['r'], c['tilt'], c['sf_static'])) if c['ok'] else '--':>14}")
        print(f"  {int(y):>5} " + " ".join(row))
    for c in res:
        if not c["ok"]:
            print("  miss", c["x"], c["y"], c.get("why"))
