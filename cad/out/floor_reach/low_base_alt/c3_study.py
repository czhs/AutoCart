"""CONCEPT 3 "LOW HELPER ARM" reach / SF study (box model + vendor-mesh link points). Run on the remote machines only.
    PYTHONDONTWRITEBYTECODE=1 python3 c3_study.py screen [workers]        -> c3_screen.json   (mount grid x low-board jobs)
    PYTHONDONTWRITEBYTECODE=1 python3 c3_study.py low  CFG [workers]      -> c3_low_<CFG>.json (full low-board set + dock band + dy)
    PYTHONDONTWRITEBYTECODE=1 python3 c3_study.py bin  CFG [workers]      -> c3_bin_<CFG>.json (basket cells, today bin + feet bin)
CFG = "xp_yp_zb_yaw" e.g. 355_60_200_0.
Low-board job: item w 60 standing on a board (top 25 / 50, solid plinth below), centre d behind the face (x 420 nominal), y = helper
pan y + dy; TCP 20 mm under the item top; approach top-down or tilted 15 / 30 deg (8 azimuths). Pass: helper links >= 5 mm from
every robot box (main arm stowed at r 0 / z_arm 300, stage, loop, wheel, rail, laptop, lidar, bin, helper outrigger), >= 3 mm from
the board + floor, >= 5 mm from a mid board (z 350 top) / uprights / back; pre-grasp TCP +80 mm back along the approach also clear
(IK continuous, < 0.6 rad); helper base + outrigger >= 10 mm from the shelf. SF (loads_tol: 11 V hot 2.29 N.m, x1.2, wrist cam):
item 0.25 kg if d <= 100 else 0.05 kg; PASS needs static >= 3 AND dynamic >= 2.
"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

_M = {}


def M():
    if "M" not in _M:
        import c3model
        _M["M"] = c3model
    return _M["M"]


def cfg_of(s):
    v = [float(t) for t in s.split("_")]
    c = dict(xp=v[0], yp=v[1], zb=v[2], yaw=v[3])
    if len(v) > 4:
        c["main_z"] = v[4]
    return c


def shelf(face, low_top, mid_top=None, y=(-500.0, 300.0)):
    x0, x1 = face, face + 300.0
    hard = [("shelf upright -Y", (x0, x1, y[0], y[0] + 18, 0, 1100)), ("shelf upright +Y", (x0, x1, y[1] - 18, y[1], 0, 1100)),
            ("shelf back", (x1 - 6, x1, y[0] + 18, y[1] - 18, 0, 1100))]
    if mid_top is not None:
        hard.append(("mid board", (x0, x1, y[0] + 18, y[1] - 18, mid_top - 18.0, mid_top)))
    soft = [("low board (plinth)", (x0, x1, y[0] + 18, y[1] - 18, 0.0, low_top)), ("floor", (-3000, 3000, -3000, 3000, -100.0, 0.0))]
    return hard, soft


def low_job(a):
    cfg, face, top, h, d, mid, dy, bin_mode = a
    m = M(); m.set_helper(**cfg)
    kg = 0.25 if d <= 100 else 0.05
    tgt = np.array([face + d, cfg["yp"] + dy, top + h - 20.0])
    hard, soft = shelf(face, top, mid)
    robot = m.robot_static(bin_mode) + hard
    # static: helper base + outrigger vs shelf
    st = min(m.bb_dist(b, s) for _, b in m.helper_hw() for _, s in hard + soft[:1])
    best, best_any, n_ik = None, None, 0
    for an, ap in m.tilt_dirs(30.0):
        for q in m.ik(tgt, ap):
            n_ik += 1
            P = m.pts(q, 6)
            c = m.clearance(q, robot, P=P); s = m.clearance(q, soft, P=P)
            if c[0] < 5.0 or s[0] < 3.0:
                continue
            a_ = m.tcp(q)[1]
            ok, qq, worst = True, q, (c[0], s[0])
            for dd in (40.0, 80.0):
                sol = m.ik(tgt - a_ * dd, a_, seeds=[qq])
                if not sol or float(np.max(np.abs(sol[0] - qq))) > 0.6:
                    ok = False; break
                qq = sol[0]
                c2 = m.clearance(qq, robot); s2 = m.clearance(qq, soft)
                worst = (min(worst[0], c2[0]), min(worst[1], s2[0]))
                if c2[0] < 5.0 or s2[0] < 3.0:
                    ok = False; break
            if not ok:
                continue
            f = m.sf(q, kg)
            score = min(f["static"] / 3.0, f["dyn"] / 2.0)
            A = np.vstack(list(P.values())); over = A[A[:, 0] >= face - 5.0]
            zover = round(float(over[:, 2].max()), 1) if len(over) else None
            cand = dict(approach=an, sf=float(f["static"]), sf_dyn=float(f["dyn"]), sf_joint=f["sj"], score=round(float(score), 3),
                        link_zmax_over_shelf=zover,
                        clear_robot=round(worst[0], 1), clear_shelf=round(worst[1], 1), why_robot=c[1], why_shelf=s[1],
                        q=[round(float(v), 4) for v in q], pan_deg=round(math.degrees(q[0]), 1))
            if best_any is None or cand["score"] > best_any["score"]:
                best_any = cand
            if cand["score"] >= 1.0 and zover is not None and (best is None or zover < best["link_zmax_over_shelf"]):
                best = cand
        if best_any is not None and best_any["score"] >= 1.25 and mid is not None:
            break
    ok = best_any is not None and best_any["sf"] >= 3.0 and best_any["sf_dyn"] >= 2.0 and st >= 10.0
    return dict(cfg=cfg, face=face, board=top, h=h, d=d, mid=mid, dy=dy, kg=kg, tcp=[round(float(v), 1) for v in tgt],
                ok=bool(ok), reach=best_any is not None, static_hw_vs_shelf=round(float(st), 1), n_ik=n_ik, best=best_any,
                lowest_elbow_passing=best)


def bin_job(a):
    cfg, mode, x, y, h = a
    m = M(); m.set_helper(**cfg)
    F = m.bin_floor(mode); rim = m.bin_rim(mode)
    tz = F + (25.0 if h <= 50 else h - 20.0)
    tgt = np.array([x, y, tz])
    robot = [b for b in m.robot_static(mode) if not b[0].startswith("bin") and not b[0].startswith("drawer")]
    binb = m.bin_boxes(mode)
    best = None
    for an, ap in m.tilt_dirs(45.0):
        for q in m.ik(tgt, ap):
            P = m.pts(q, 6)
            c = m.clearance(q, robot, P=P); s = m.clearance(q, binb, P=P)
            if c[0] < 5.0 or s[0] < 2.0:
                continue
            # straight lift-out (vertical) until the item bottom is 10 mm over the rim
            up = rim + 10.0 - (tz + 20.0 - h)
            ok, qq, worst = True, q, (c[0], s[0])
            for k in range(1, 5):
                sol = m.ik(tgt + np.array([0, 0, up * k / 4.0]), ap, seeds=[qq])
                if not sol or float(np.max(np.abs(sol[0] - qq))) > 0.6:
                    ok = False; break
                qq = sol[0]
                c2 = m.clearance(qq, robot); s2 = m.clearance(qq, binb)
                worst = (min(worst[0], c2[0]), min(worst[1], s2[0]))
                if c2[0] < 5.0 or s2[0] < 3.0:
                    ok = False; break
            if not ok:
                continue
            f = m.sf(q, 0.25)
            cand = dict(approach=an, sf=float(f["static"]), sf_dyn=float(f["dyn"]), clear_robot=round(worst[0], 1),
                        clear_bin=round(worst[1], 1), q=[round(float(v), 4) for v in q], pan_deg=round(math.degrees(q[0]), 1))
            if best is None or min(cand["sf"] / 3, cand["sf_dyn"] / 2) > min(best["sf"] / 3, best["sf_dyn"] / 2):
                best = cand
        if best is not None and best["sf"] >= 3.6:
            break
    ok = best is not None and best["sf"] >= 3.0 and best["sf_dyn"] >= 2.0
    return dict(cfg=cfg, mode=mode, x=x, y=y, h=h, ok=bool(ok), reach=best is not None, best=best)


def screen_jobs():
    cfgs = [dict(xp=xp, yp=yp, zb=zb, yaw=yaw) for xp in (340.0, 355.0, 370.0) for yp in (60.0, 100.0)
            for zb in (130.0, 165.0, 200.0) for yaw in (0.0, -30.0, -60.0)]
    jobs = []
    for c in cfgs:
        for h in (50.0, 120.0):                     # worst board (25 mm top) only in the screen
            for d in (50.0, 100.0, 150.0):
                for mid in (None, 350.0):
                    jobs.append(("low", (c, 420.0, 25.0, h, d, mid, 0.0, "today")))
        for mode in ("today", "feet"):
            for x, y in ((300.0, -55.0), (250.0, -115.0)):
                jobs.append(("bin", (c, mode, x, y, 50.0)))
    return jobs


def any_job(a):
    return low_job(a[1]) if a[0] == "low" else bin_job(a[1])


def low_jobs(cfg):
    jobs = []
    for face in (420.0, 410.0, 425.0):
        for top in (25.0, 50.0):
            for h in (50.0, 120.0):
                for d in (50.0, 100.0, 150.0):
                    for mid in (None, 350.0):
                        if face != 420.0 and d == 150.0:
                            continue
                        jobs.append((cfg, face, top, h, d, mid, 0.0, "today"))
    for dy in (-40.0, 40.0):
        for top in (25.0, 50.0):
            for h in (50.0, 120.0):
                jobs.append((cfg, 420.0, top, h, 100.0, None, dy, "today"))
    for top in (25.0, 50.0):                       # with the basket on feet (pending proposal): bin/loop obstacles change
        for h in (50.0, 120.0):
            jobs.append((cfg, 420.0, top, h, 100.0, None, 0.0, "feet"))
    return jobs


def bin_jobs(cfg):
    """Basket cells (6 x 5 grid, 25 mm in from the walls, as basket_feet/cover.py) with the main lift parked at z_arm 300 and 700."""
    xs = np.linspace(110.0, 300.0, 6); ys = np.linspace(-175.0, -55.0, 5)
    out = []
    for mz in (300.0, 700.0):
        c = dict(cfg, main_z=mz)
        out += [(c, mode, float(x), float(y), 50.0) for mode in ("today", "feet") for x in xs for y in ys]
    return out


if __name__ == "__main__":
    part = sys.argv[1]
    t0 = time.time()
    if part == "screen":                         # screen <shard> <nshard> <workers>
        sh, ns, nw = int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
        jobs = screen_jobs()[sh::ns]; f = any_job; out = os.path.join(HERE, f"c3_screen_{sh}of{ns}.json")
    else:
        cfg = cfg_of(sys.argv[2]); nw = int(sys.argv[3]) if len(sys.argv) > 3 else 8
        jobs = low_jobs(cfg) if part == "low" else bin_jobs(cfg)
        f = low_job if part == "low" else bin_job
        out = os.path.join(HERE, f"c3_{part}_{sys.argv[2]}.json")
    with ProcessPoolExecutor(nw) as ex:
        res = list(ex.map(f, jobs, chunksize=1))
    json.dump(res, open(out, "w"), indent=0)
    n_ok = sum(r["ok"] for r in res)
    print(f"== {part}: {n_ok}/{len(res)} ok, {time.time() - t0:.0f} s -> {out}", flush=True)
