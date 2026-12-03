"""Concept 1: shelf-board pick / place reach at the docking standoff (shelf face x 420 + shift), box model.

Per case (board top, item height h, depth d behind the face, docking shift s, stage z_ref):
  TCP target (420 + s + d, -110, board + h - 20) (TCP 20 mm under the item top; jaw tips 18 mm under the TCP),
  approach top-down or tilted 15 / 30 deg in the X-Z plane (outward or inward); stage r free 0..339 (least squares with the
  5 SO-100 joints), z_ref fixed per run.  PASS = SO-100 links >= 5 mm from robot / stage / shelf uprights+back, >= 3 mm from the
  boards and bin, >= 2 mm from the floor, at the grasp AND along a 70 mm straight vertical hover/lift-out; stage + SO-100 base box
  >= 10 mm from the shelf, >= 5 mm from the bin / tray / laptop / frame; static SF >= 3 (0.25 kg if d <= 100, else 0.05 kg) and
  dynamic SF >= 2 (loads_tol definitions, 11 V hot, SO-100 x1.2, real wrist camera).  Best-SF solution kept.
Also records: headroom used above the board (max z of any SO-100 point with x > face), lowest jaw point, z_arm per variant.
    PYTHONDONTWRITEBYTECODE=1 python3 shelf_pick.py low|high  -> shelf_pick_<which>.json
"""
import os, sys, json, math, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
_M = {}


def _init():
    import c1model as M
    _M["M"] = M


def approaches():
    out = [("down", np.array([0.0, 0.0, -1.0]))]
    for t in (15.0, 30.0):
        for sgn, nm in ((1, "out"), (-1, "in")):
            tt = math.radians(t)
            out.append((f"tilt{int(t)}{nm}", np.array([sgn * math.sin(tt), 0.0, -math.cos(tt)])))
    return out


SEEDS = [(0, 2.6, -1.0, -1.5, 0), (0, 2.2, -0.6, -1.6, 0), (0, 1.66, -0.46, 0.03, 0), (0, 2.0, -1.5, 0.0, 0),
         (0, 3.0, -0.6, -1.5, 0), (0, 1.2, -2.0, 0.5, 0), (0, 2.6, -1.0, -0.5, 1.57), (0, 1.6, -2.6, 1.0, 0)]


def ik(M, target, a_t, zr, seeds, r_seeds, r_fix=None):
    from scipy.optimize import least_squares
    B = M.B
    lo = [l for l, h in B.LIM] + ([] if r_fix is not None else [0.0])
    hi = [h for l, h in B.LIM] + ([] if r_fix is not None else [339.0])
    lo, hi = np.array(lo), np.array(hi)

    def unpack(v):
        return v[:5], (r_fix if r_fix is not None else v[5])

    def res(v):
        q, r = unpack(v)
        p, a, _ = B.tcp_world(B.q_from(q), r, zr)
        return np.r_[p - target, 150.0 * (a - a_t)]
    sols = []
    for s in seeds:
        for rs in (r_seeds if r_fix is None else [None]):
            v0 = list(s) + ([] if r_fix is not None else [rs])
            v0 = np.clip(np.array(v0, float), lo + 1e-3, hi - 1e-3)
            try:
                Rr = least_squares(res, v0, bounds=(lo, hi), xtol=1e-8, ftol=1e-8, max_nfev=500)
            except Exception:
                continue
            q, r = unpack(Rr.x)
            p, a, _ = B.tcp_world(B.q_from(q), r, zr)
            if np.linalg.norm(p - target) < 1.5 and math.degrees(math.acos(max(-1, min(1, float(a @ a_t))))) < 2.0:
                sols.append((np.array(q), float(r)))
    return sols


def case(args):
    board, h, d, s, zr, mid, fnom = args
    M = _M["M"]; B = M.B
    face = fnom + s
    tgt = np.array([face + d, -110.0, board + h - 20.0])
    low = board < 400
    sh = M.shelf_boxes(face, low_top=board if low else 40.0, high_top=None if low else board, mid_top=mid)
    pl = 0.25 if d <= 100 else 0.05
    best = None; why = {}
    t0 = time.time()
    for an, a in approaches():
        for q, r in ik(M, tgt, a, zr, SEEDS, (339.0, 260.0, 180.0)):
            boxes = M.stage_boxes(r, zr) + M.fixed_boxes(zr) + M.bin_boxes() + sh
            c = M.clearance(q, r, zr, boxes)
            if c[0] < 0:
                why[an] = f"grasp: {c[1]} {c[2]}"; continue
            sv = M.stage_vs(sh + M.content_boxes(face, [board if low else 40.0] + ([] if low else [board])), r, zr)
            if sv[0] < 10.0:
                why[an] = f"stage vs shelf {sv}"; continue
            sr = M.stage_vs_robot(r, zr)
            if sr[0] < 5.0:
                why[an] = f"stage vs robot {sr}"; continue
            # 70 mm straight hover / lift-out along -a
            ok, qq, hmax, cmin = True, q, -1e9, c[0]
            for k in range(1, 6):
                tk = tgt - a * 14.0 * k
                sol = ik(M, tk, a, zr, [qq], None, r_fix=r)
                if not sol or float(np.max(np.abs(sol[0][0] - qq))) > 0.5:
                    ok = False; why[an] = "hover IK"; break
                qq = sol[0][0]
                ck = M.clearance(qq, r, zr, boxes)
                cmin = min(cmin, ck[0])
                if ck[0] < 0:
                    ok = False; why[an] = f"hover: {ck[1]} {ck[2]}"; break
                P = np.vstack(list(B.so_points_world(B.q_from(qq), r, zr, stride=4, links=B.MOVING_LINKS).values()))
                inside = P[P[:, 0] > face]
                if len(inside):
                    hmax = max(hmax, float(inside[:, 2].max()))
            if not ok:
                continue
            S = M.sf(q, pl)
            P = B.so_points_world(B.q_from(q), r, zr, stride=2, links=B.MOVING_LINKS)
            A = np.vstack(list(P.values()))
            inside = A[A[:, 0] > face]
            hmax = max(hmax, float(inside[:, 2].max()) if len(inside) else -1e9)
            jaw_low = float(np.vstack([P["gripper"], P["jaw"]])[:, 2].min())
            cand = dict(ok=bool(S["static"] >= 3.0 and S["dyn"] >= 2.0), approach=an, r=round(r, 1), z_ref=zr, base_bottom=zr + 132.0,
                        sf_static=float(S["static"]), sf_dyn=float(S["dyn"]), sf_joint=S["static_joint"], payload=pl,
                        clear_min=round(cmin, 1), stage_shelf=sv[0], stage_robot=sr[0], headroom_used_over_board=round(hmax - board, 0),
                        jaw_lowest_z=round(jaw_low, 1), q=[round(float(x), 3) for x in q])
            key = (cand["ok"], cand["sf_static"])
            if best is None or key > (best["ok"], best["sf_static"]):
                best = cand
    out = dict(board=board, h=h, d=d, face_nom=fnom, shift=s, face=face, z_ref=zr, mid=mid, secs=round(time.time() - t0))
    out.update(best if best else dict(ok=False, reach=False, why=why))
    if best:
        out["reach"] = True
    return out


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "low"
    FS = [(420.0, -10.0), (420.0, 0.0), (420.0, 15.0), (370.0, -10.0), (370.0, 15.0)]
    if which == "low":
        jobs = [(b, h, d, s, zr, None, fn) for zr in (120.0, 135.0, 150.0) for b in (25.0, 50.0) for h in (50.0, 120.0)
                for d in (50.0, 100.0, 150.0) for fn, s in FS]
    else:
        jobs = [(H, h, d, s, H + dz, None, fn) for H in (800.0, 850.0) for dz in (-110.0, -80.0, -50.0) for h in (50.0, 120.0)
                for d in (50.0, 100.0, 150.0) for fn, s in FS if s != 0.0]
    with ProcessPoolExecutor(int(os.environ.get("NP", "9")), initializer=_init) as ex:
        res = list(ex.map(case, jobs))
    fn = os.path.join(HERE, f"shelf_pick_{which}.json")
    json.dump(res, open(fn, "w"), indent=0)
    for r in res:
        print({k: r.get(k) for k in ("board", "h", "d", "face", "z_ref", "reach", "ok", "approach", "r", "sf_static", "sf_dyn",
                                      "clear_min", "stage_shelf", "headroom_used_over_board", "jaw_lowest_z", "why")}, flush=True)
