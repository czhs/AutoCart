"""CONCEPT 3 TRANSFER TRAY checks (box model): the helper cannot reach into the basket (pan +-115 deg: the basket lies behind its
pan axis), so it places low-board items in a small printed tray in front of the bin (outer x 318..398, y -24..38, floor z 230,
35 mm walls) that the MAIN arm also reaches; the main arm then carries tray <-> basket / table / high board as today.
    PYTHONDONTWRITEBYTECODE=1 python3 c3_tray.py CFG STOWPAN [workers] -> c3_tray_<CFG>.json
 (a) helper: tray cells (item 50 / 120) with straight lift-out (c3_study.bin_job, mode 'tray');
 (b) main arm (today's mount, r 0..339, z_arm 300..960 free): top-down / tilted grasp at the tray cells, links >= 5 mm from the robot,
     the stowed helper and its outrigger, >= 3 mm from tray walls / floor; straight lift-out until the item bottom is 10 mm over the
     rim; static + dynamic SF with 0.25 kg (loads_tol model)."""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c3_study as S

CELLS = [(x, y) for x in (340.0, 354.0, 368.0) for y in (6.0, 17.0, 28.0)]


def main_job(a):
    cfg, stowpan, x, y, h = a
    m = S.M(); m.set_helper(**cfg); AM = m.AM; B = m.B
    stq = (stowpan,) + m.STOW_Q[1:]
    SP = m.pts(stq, 3)
    hel = [(f"helper {ln} (stowed)", (p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max())) for ln, p in SP.items()]
    hel += m.helper_hw()
    tray = m.bin_boxes("tray")
    F, rim = m.bin_floor("tray"), m.bin_rim("tray")
    tz = F + (25.0 if h <= 50 else h - 20.0)
    tgt = np.array([x, y, tz])
    best = None
    m.WHO["w"] = "main"
    try:
        for an, ap in AM.tilt_dirs(30.0, azimuths=4):
            for v in AM.solve(tgt, ap, r_seeds=(200.0, 300.0), z_seeds=[330.0, 450.0]):
                q, r, z = v[:5], float(v[5]), float(v[6])
                robot = AM.robot_boxes(r, z, loop=False) + hel
                c = AM.clearance(q, r, z, robot); s = AM.clearance(q, r, z, tray)
                if c[0] < 5.0 or s[0] < 3.0:
                    continue
                up = rim + 10.0 - (tz + 20.0 - h); ok = True; worst = (c[0], s[0]); qq = np.r_[q, r, z]
                for k in range(1, 4):
                    sol = AM.solve(tgt + [0, 0, up * k / 3], ap, r_rng=(r - 0.01, r + 0.01), z_rng=(z - 0.01, z + 0.01) if False else (z, z + up + 1.0),
                                   seeds=[tuple(qq[:5])], r_seeds=(r,), z_seeds=[qq[6]])
                    if not sol:
                        ok = False; break
                    qq = sol[0]
                    c2 = AM.clearance(qq[:5], qq[5], qq[6], AM.robot_boxes(qq[5], qq[6], loop=False) + hel); s2 = AM.clearance(qq[:5], qq[5], qq[6], tray)
                    worst = (min(worst[0], c2[0]), min(worst[1], s2[0]))
                    if c2[0] < 5.0 or s2[0] < 3.0:
                        ok = False; break
                if not ok:
                    continue
                f = AM.sf(q, 0.25)
                cand = dict(approach=an, r=round(r, 1), z_arm=round(z, 1), sf=float(f["static"]), sf_dyn=float(f["dyn"]),
                            clear_robot=round(worst[0], 1), clear_tray=round(worst[1], 1), why=c[1], pan_deg=round(math.degrees(q[0]), 1),
                            q=[round(float(t), 4) for t in q])
                if best is None or min(cand["sf"] / 3, cand["sf_dyn"] / 2) > min(best["sf"] / 3, best["sf_dyn"] / 2):
                    best = cand
            if best and best["sf"] >= 3.5:
                break
    finally:
        m.WHO["w"] = "helper"
    return dict(who="main", x=x, y=y, h=h, ok=bool(best and best["sf"] >= 3 and best["sf_dyn"] >= 2), best=best)


def helper_job(a):
    cfg, stowpan, x, y, h = a
    r = S.bin_job((cfg, "tray", x, y, h)); r["who"] = "helper"
    return r


def any_job(a):
    return main_job(a[1]) if a[0] == "main" else helper_job(a[1])


if __name__ == "__main__":
    cfg = S.cfg_of(sys.argv[1]); stowpan = float(sys.argv[2]); nw = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    jobs = [(w, (cfg, stowpan, x, y, h)) for w in ("helper", "main") for (x, y) in CELLS for h in (50.0, 120.0)]
    t0 = time.time()
    with ProcessPoolExecutor(nw) as ex:
        res = list(ex.map(any_job, jobs, chunksize=1))
    json.dump(res, open(os.path.join(HERE, f"c3_tray_{sys.argv[1]}.json"), "w"), indent=0)
    for w in ("helper", "main"):
        L = [r for r in res if r["who"] == w]
        print(f"== tray {w}: {sum(r['ok'] for r in L)}/{len(L)} ok;", " ".join(f"({r['x']:.0f},{r['y']:.0f},h{r['h']:.0f}:{(r['best'] or {}).get('sf','-')}/{(r['best'] or {}).get('sf_dyn','-')})" for r in L), f"{time.time() - t0:.0f} s", flush=True)
