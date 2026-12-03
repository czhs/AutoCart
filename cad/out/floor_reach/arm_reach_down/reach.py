"""CONCEPT 2 reach / SF study (box model + vendor-mesh link points). One job = (mount, task, params).
Tasks:
  shelf  : pick/place an item standing on a board (low 25/50, high 800/850), centre d behind the face (x 420), y -110 (+shift),
           TCP 20 mm under the item top (>= board + 30), jaws along Y (along the face). Approach top-down, else 15/30 deg tilt.
           Pass: links >= 5 mm from every robot/shelf box (>= 3 mm to the board the item stands on), SO-100 base + mount >= 10 mm
           from the shelf; pre-grasp (TCP +80 mm back along the approach, same r / z_arm) also clear; static SF (0.25 kg) recorded.
           Optional mid board (z 350 top) above the low board.
  bin    : basket floor cell (x, y), 50 / 120 mm item, TCP 25 mm over the floor (50 item) or 20 under the top (120 item), approach
           top-down or <= 45 deg tilt; links >= 3 mm from bin walls/floor and >= 5 from the robot; straight lift-out (3 waypoints)
           until the item bottom is 10 mm over the rim, same r / z_arm, joint jumps < 0.6 rad.
  table  : release a 50 mm item with its bottom 5 mm over a table top T, centre d in from the edge at x_edge; table slab T-30..T
           plus apron T-110..T (20 mm) at the edge; links >= 5 mm from robot + table.
    PYTHONDONTWRITEBYTECODE=1 python3 reach.py <suite> [mount ...]     (suites: shelf_low shelf_high bin table)
Mount tokens: up | inv | drop<D>y<DY> (e.g. drop250y-75).
"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

_M = {}
REJ = []


def _init():
    import armodel
    _M["M"] = armodel


def parse_mount(tok):
    if tok in ("up", "inv"):
        return dict(kind=tok)
    if tok.startswith("inv"):         # inv<ZF>
        return dict(kind="inv", ZF=float(tok[3:]))
    if tok.startswith("gal"):         # gal<ZF>y<DY>
        ZF, DY = tok[3:].split("y")
        return dict(kind="gal", ZF=float(ZF), DY=float(DY), DX=0.0)
    if tok.startswith("sidef"):       # sidef<ZS>x<DX>  (flipped side mount)
        ZS, DX = tok[5:].split("x")
        return dict(kind="side", ZS=float(ZS), DX=float(DX), flip=True)
    if tok.startswith("side"):        # side<ZS>x<DX>
        ZS, DX = tok[4:].split("x")
        return dict(kind="side", ZS=float(ZS), DX=float(DX))
    D, DY = tok[4:].split("y")
    DX = 0.0
    if "x" in DY:                     # drop<D>y<DY>x<DX>: pan moved DX forward on the drop plate (run_c2)
        DY, DX = DY.split("x")
    return dict(kind="drop", D=float(D), DY=float(DY), DX=float(DX))


def env_for(task, p):
    M = _M["M"]
    if task == "shelf":
        if p["board"] < 300:
            sb = M.shelf_boxes(low_top=p["board"], mid_top=p.get("mid"), high_top=850.0, face=M.SHELF_FACE + p.get("shift", 0.0))
        else:
            sb = M.shelf_boxes(low_top=None, mid_top=None, high_top=p["board"], face=M.SHELF_FACE + p.get("shift", 0.0))
            sb.append(("board below (z 350 top)", (M.SHELF_FACE + p.get("shift", 0.0), M.SHELF_FACE + 300, -482, 282, 332, 350)))
        return sb + [("floor", (-2000, 2000, -2000, 2000, -100, 0))] + M.bin_boxes(p.get("F", 114.0), p.get("depth", 90.0))
    if task == "bin":
        return [("floor", (-2000, 2000, -2000, 2000, -100, 0))]
    if task == "table":
        T, xe = p["T"], p["edge"]
        return [("table top", (xe, xe + 600, -700, 500, T - 30, T)), ("table apron", (xe, xe + 20, -700, 500, T - 110, T)),
                ("floor", (-2000, 2000, -2000, 2000, -100, 0))] + M.bin_boxes(p.get("F", 114.0), p.get("depth", 90.0))


def item_box(c, w, h, zb):
    return (c[0] - w / 2, c[0] + w / 2, c[1] - w / 2, c[1] + w / 2, zb, zb + h)


def job(a):
    mtok, task, p = a
    if "M" not in _M:
        _init()
    M = _M["M"]
    M.set_mount(**parse_mount(mtok))
    t0 = time.time()
    env = env_for(task, p)
    if task == "shelf":
        x = M.SHELF_FACE + p.get("shift", 0.0) + p["d"]; y = M.Y0 + p.get("dy", 0.0)
        zt = p["board"] + min(max(p["h"] - 20.0, 30.0), p.get("gmax", 1e9))   # gmax: grasp-height cap above the board (tall items)
        target = (x, y, zt); jaw = np.array([0, 1.0, 0]); max_tilt = 30.0
        it_bottom = p["board"]
    elif task == "bin":
        F = p.get("F", 114.0)
        zt = F + (25.0 if p["h"] <= 60 else p["h"] - 20.0)
        target = (p["x"], p["y"], zt); jaw = None; max_tilt = 45.0
        env = env + M.bin_boxes(F, p.get("depth", 90.0))
    else:
        x = p["edge"] + p["d"]; zt = p["T"] + 5.0 + 50.0 - 20.0
        target = (x, M.Y0 + p.get("dy", 0.0), zt); jaw = None; max_tilt = 30.0   # dy: docking offset (run_c2)
    zr = tuple(p.get("z_rng", (300.0, 960.0)))
    best = None; tried = 0; REJ.clear()
    for an, ap in M.tilt_dirs(max_tilt, azimuths=8):
        if an != "top-down" and best is not None and best["sf"]["static"] >= 3.0:
            break
        sols = M.solve(target, ap, z_rng=zr, jaw_axis=jaw, seeds=M.SEEDS[:11], r_seeds=(60.0, 300.0),
                       z_seeds=[zr[0] + 30, (zr[0] + zr[1]) / 2] if zr[1] > zr[0] else [zr[0]])
        tried += len(sols)
        for v in sols:
            q, r, z = v[:5], float(v[5]), float(v[6])
            rb = M.robot_boxes(r, z)
            c_r = M.clearance(q, r, z, rb)
            if c_r[0] < 5.0:
                REJ.append(("robot", round(c_r[0], 1), c_r[1], round(r), round(z)))
                continue
            if task == "bin":
                c_e = M.clearance(q, r, z, M.bin_boxes(p.get("F", 114.0), p.get("depth", 90.0)))
                if c_e[0] < 3.0:
                    continue
            else:
                tol = [b for b in env if b[0] not in ("low board", "high board", "table top")]
                c_e = M.clearance(q, r, z, tol)
                own = [b for b in env if b[0] in ("low board", "high board", "table top")]
                c_o = M.clearance(q, r, z, own) if own else (1e9, None)
                if c_e[0] < 5.0 or c_o[0] < 3.0:
                    REJ.append(("env", round(min(c_e[0], c_o[0]), 1), c_e[1] if c_e[0] < c_o[0] else c_o[1], round(r), round(z)))
                    continue
                st = M.static_clear(r, z, [b for b in env if b[0] != "floor" and not b[0].startswith("bin") and not b[0].startswith("drawer")])
                if st[0] < 10.0:
                    REJ.append(("static", st[0], st[1], round(r), round(z)))
                    continue
            # pre-grasp / lift-out at the same r, z_arm
            ok = True; q0 = np.array(q)
            if task == "bin":
                rim = p.get("F", 114.0) + p.get("depth", 90.0)
                zl = rim + 10.0 + (zt - (p.get("F", 114.0)))
                wps = [np.array(target) + [0, 0, dz] for dz in np.linspace(0, zl - zt, 4)[1:]]
            else:
                wps = [np.array(target) - ap * s for s in (40.0, 80.0)]
            for wpt in wps:
                s2 = M.solve(wpt, ap, r_rng=(r, r), z_rng=(z, z), seeds=[tuple(q0)], r_seeds=(r,), z_seeds=[z], jaw_axis=jaw)
                if not s2 or float(np.max(np.abs(s2[0][:5] - q0))) > 0.6:
                    ok = False; break
                q0 = s2[0][:5]
                c2 = M.clearance(q0, r, z, M.robot_boxes(r, z) + (M.bin_boxes(p.get("F", 114.0), p.get("depth", 90.0)) if task == "bin" else
                                                                    [b for b in env if b[0] != "floor"]))
                if c2[0] < (3.0 if task == "bin" else 3.0):
                    ok = False; break
            if not ok:
                REJ.append(("pregrasp/liftout", None, None, round(r), round(z)))
                continue
            s = M.sf(q, 0.25)
            s05 = M.sf(q, 0.05)
            cand = dict(ok=True, approach=an, r=round(r, 1), z_arm=round(z, 1), q=[round(float(v_), 3) for v_ in q],
                        sf=s, sf05=s05, clear_robot=[round(c_r[0], 1), c_r[1]], clear_env=[round(c_e[0], 1), c_e[1]])
            if best is None or cand["sf"]["static"] > best["sf"]["static"]:
                best = cand
    out = dict(mount=mtok, task=task, **p, target=[round(v, 1) for v in target], secs=round(time.time() - t0, 1), n_ik=tried)
    out.update(best or dict(ok=False))
    if not best:
        from collections import Counter
        out["reject"] = Counter((a, c) for a, b, c, d, e in REJ).most_common(6)
    return out


def suite(name, mounts):
    J = []
    for m in mounts:
        if name == "shelf_low":
            for b in (25.0, 50.0):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0, 150.0):
                        J.append((m, "shelf", dict(board=b, h=h, d=d)))
                        J.append((m, "shelf", dict(board=b, h=h, d=d, mid=350.0)))
        elif name == "shelf_tol":
            for b in (25.0, 50.0):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0):
                        for sh in (-10.0, 15.0):
                            J.append((m, "shelf", dict(board=b, h=h, d=d, shift=sh)))
        elif name == "shelf_g":       # low + high board, grasp-height cap 60 mm above the board for tall items
            for b in (25.0, 50.0, 800.0):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0, 150.0):
                        J.append((m, "shelf", dict(board=b, h=h, d=d, gmax=60.0)))
        elif name == "high_ext":     # what lift top would the mount need? (z_arm allowed up to 1500, hypothetical)
            for b in (800.0,):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0, 150.0):
                        J.append((m, "shelf", dict(board=b, h=h, d=d, z_rng=(300.0, 1500.0))))
            for T in (720.0, 760.0):
                J.append((m, "table", dict(T=T, edge=420.0, d=100.0, z_rng=(300.0, 1500.0))))
        elif name == "quick":
            for b, h, d in ((25.0, 50.0, 60.0), (25.0, 50.0, 100.0), (25.0, 120.0, 100.0), (50.0, 50.0, 150.0), (25.0, 50.0, 150.0)):
                J.append((m, "shelf", dict(board=b, h=h, d=d)))
            for b, h, d in ((800.0, 50.0, 60.0), (800.0, 120.0, 60.0), (800.0, 50.0, 100.0), (800.0, 120.0, 100.0), (800.0, 120.0, 150.0)):
                J.append((m, "shelf", dict(board=b, h=h, d=d)))
        elif name == "high_dbg":
            J.append((m, "shelf", dict(board=800.0, h=50.0, d=60.0)))
            J.append((m, "shelf", dict(board=800.0, h=120.0, d=100.0)))
        elif name == "shelf_high":
            for b in (800.0, 850.0):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0, 150.0):
                        J.append((m, "shelf", dict(board=b, h=h, d=d)))
        elif name == "bin":
            for y in (-175.0, -145.0, -115.0, -85.0, -55.0):
                for x in (110.0, 150.0, 190.0, 230.0, 270.0, 300.0):
                    J.append((m, "bin", dict(x=x, y=y, h=50.0)))
        elif name == "bin120":
            for y in (-170.0, -115.0, -60.0):
                for x in (125.0, 205.0, 285.0):
                    J.append((m, "bin", dict(x=x, y=y, h=120.0)))
        elif name == "table":
            for T in (720.0, 760.0):
                for e in (340.0, 420.0):
                    for d in (100.0, 200.0):
                        J.append((m, "table", dict(T=T, edge=e, d=d)))
    return J


if __name__ == "__main__":
    name = sys.argv[1]; mounts = sys.argv[2:] or ["inv"]
    J = suite(name, mounts)
    with ProcessPoolExecutor(int(os.environ.get("NP", "9")), initializer=_init) as ex:
        res = list(ex.map(job, J))
    fn = os.path.join(HERE, f"res_{name}_{'_'.join(mounts)}.json")
    json.dump(res, open(fn, "w"), indent=0, default=float)
    for r in res:
        keys = {k: r[k] for k in ("board", "h", "d", "mid", "shift", "x", "y", "T", "edge") if k in r}
        if r.get("ok"):
            print(f"{r['mount']:>12} {keys} OK {r['approach']:>12} r {r['r']:6.1f} z {r['z_arm']:6.1f} SF0.25 {r['sf']['static']:.2f}/{r['sf']['dyn']:.2f} "
                  f"({r['sf']['sj'][:6]}) SF0.05 {r['sf05']['static']:.2f} clr {r['clear_robot'][0]}/{r['clear_env'][0]} [{r['clear_env'][1]}] {r['secs']}s", flush=True)
        else:
            print(f"{r['mount']:>12} {keys} FAIL (n_ik {r['n_ik']}) {r['secs']}s  rejects {r.get('reject')}", flush=True)
