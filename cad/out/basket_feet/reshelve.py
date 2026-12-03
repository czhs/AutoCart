"""RESHELVING pose / trajectory library for the film, raised bin (floor F) + loop on the +Y side (bfmodel.py).
Chains (same machinery as cad/so100/B_final/paths_b.py: IK continuity, 10 mm / 0.04 rad sampling, SO-100 links >= 5 mm from
every box, held item >= 10 mm, item vs own links >= 5, links + item vs the stage cable loop (+25 swing) >= 0, stage vs shelf
>= 10). Bin modelled HOLLOW (3 mm walls, 90 mm deep, 4 mm floor). The jaw joint is set to the film's values and the jaw mesh is
checked at that angle.
    RS_low / RS_high : basket spot -> place on the low (350) / high (850) board, depth 60
    SB_low / SB_high : pick from the low / high board, depth 60 -> place in the basket spot
    PYTHONDONTWRITEBYTECODE=1 F=225 python3 reshelve.py"""
import os, sys, json, math, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import bfmodel as M
B = M.B
import paths_b as P

F = float(os.environ.get("F", "230"))
WALL = float(os.environ.get("WALL", "40"))          # bin wall height over the floor (90 = owned bin uncut)
ITEM = dict(h=float(os.environ.get("ITEM_H", "100")), w=50.0, d_model=float(os.environ.get("ITEM_D", "50")))   # film cans 50 x 50 x 100 (cylinder model d 50)
B.CAN = dict(d=ITEM["d_model"], h=ITEM["h"])
GB = B.CAN_GRIP_BELOW_TOP                             # TCP 20 below the item top
HANG = ITEM["h"] - GB                                 # item bottom = TCP z - 80
DEPTH = 60.0
SPOTS = [tuple(map(float, s.split(":"))) for s in os.environ.get("SPOTS", "200:-160").split(",")]   # ITEM CENTRE x : y in the bin
GRIP_STOW, GRIP_PICK_OPEN, GRIP_REL = 0.0, 0.93, 0.70
HOLD = float(np.interp(11.6 - ITEM["w"], [-90.8, -66.8, -51.9, -44.8, -38.0, -33.2, -29.0, -24.8, -20.5, -11.9],
                       [1.2, 1.0, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.0]))
STOW = list(M.A.STOW_Q[:5])
SPEED = dict(stage=60.0, lift=48.0, cart=50.0, joint=0.6, jaw=1.0)    # mm/s, rad/s (film timing, nominal)


def env_boxes(r, z_arm, include_basket=True):
    out = list(B.shelf_boxes()) + [("floor", (-2000, 2000, -2000, 2000, -100, 0))]
    if include_basket:
        out += M.bin_boxes(F, depth=WALL)
    return out + B.robot_boxes(r, z_arm)


B.env_boxes = env_boxes


_ORIG_ITEM_POINTS = P.item_points
_OFF = [np.zeros(3)]


def _item_points(p, a, *args, **kw):          # item centre = TCP + 12 mm toward the moving jaw (paths_b.GAP_AIM convention)
    kw.setdefault("d", B.CAN["d"]); kw.setdefault("h", B.CAN["h"])     # paths_b binds d/h defaults at import (66 x 120)
    return _ORIG_ITEM_POINTS(np.asarray(p, float) + _OFF[0], a, *args, **kw)


P.item_points = _item_points


def jaw_dir(q5, r, z):
    """World direction from the TCP toward the moving jaw (gripper link -x), flattened to horizontal."""
    Tw = B.link_T_world(B.q_from(list(q5)[:5]), r, z)["gripper"]
    u = Tw[:3, :3] @ np.array([-1.0, 0.0, 0.0]); u[2] = 0.0
    return u / max(1e-9, np.linalg.norm(u))


class Ch(P.Chain):
    def __init__(self, name):
        super().__init__(name); self.jaw = GRIP_STOW; self.events = []

    def _rec(self, seg, q, r, z):
        _OFF[0] = P.GAP_AIM * jaw_dir(q, r, z)
        row = super()._rec(seg, np.r_[np.asarray(q, float)[:5], self.jaw], r, z)
        return row

    def grip(self, seg, val, event=None):
        if not self.ok:
            return False
        self.segs.append(dict(seg=seg, kind="jaw", frm=self.jaw, to=val, i0=len(self.samples)))
        n = max(1, int(math.ceil(abs(val - self.jaw) / 0.1))); j0 = self.jaw
        for k in range(1, n + 1):
            self.jaw = j0 + (val - j0) * k / n
            self._rec(seg, self.q, self.r, self.z)
        if event:
            self.events.append(dict(kind=event, sample=len(self.samples) - 1, seg=seg))
        return True


def _q5(C):
    return np.asarray(C.q, float)[:5]


def tcp(C):
    return B.tcp_world(B.q_from(_q5(C)), C.r, C.z)[0]


JAW_Y = (0.0, 1.0, 0.0)    # gripper link z along world Y = jaws close along world X (basket: away from the spine and the walls)


def tcp_for_centre(c, r, z, fam, jaw=JAW_Y):
    """TCP target for an item centre c (top-down): TCP = c - 12 u(q). Returns (tcp, q) or None."""
    c = np.asarray(c, float)
    q = P.ik_fresh(c, r, z, jaw=jaw, pref=fam)
    if q is None:
        return None
    for _ in range(3):
        t = c - P.GAP_AIM * jaw_dir(q, r, z)
        ok, s_ = P.ik_step(t, q, r, z, jaw)
        if not (s_["pos_err_mm"] < 1.0 and s_["dir_err_deg"] < 2.0):
            return None
        q = s_["q"]
    return t, q


def pick_r(centre, z, hover=80.0, rr=None, fams=("pos", "neg"), jaw=JAW_Y):
    """Stage r (and wrist-roll family) with a clear top-down grasp of the item at centre (TCP 20 under its top): links >= 8 mm
    with the jaw open (0.93) at the grasp AND at the hover (grasp + hover). Max clearance, then low torque."""
    best = None
    for fam in fams:
        for r in (rr if rr is not None else np.arange(0.0, 241.0, 10.0)):
            g = tcp_for_centre(centre, r, z, fam, jaw)
            if g is None:
                continue
            t, q = g
            qh, ok = q, True
            for k in range(1, 9):
                ok, sh = P.ik_step(t + [0, 0, hover * k / 8.0], qh, r, z, jaw)
                if not ok:
                    break
                qh = sh["q"]
            if not ok:
                continue
            sh = dict(q=qh)
            m = 1e9
            for qv in (q, sh["q"]):
                qq = B.q_from(list(qv) + [GRIP_PICK_OPEN])
                m = min(m, min(c_["min_mm"] for c_ in B.box_clearance(qq, r, z, True, stride=4)))
            if m < 6.0:
                continue
            w = B.worst_joint(B.q_from(q), r, z, 0.35)[1]
            key = (min(m, 20.0), -w)
            if best is None or key > best[0]:
                best = (key, r, q, t, sh["q"], fam, round(m, 1))
    if best is None:
        return None
    return dict(r=best[1], q=best[2], tcp=best[3], q_hover=best[4], fam=best[5], clear=best[6], u=jaw_dir(best[2], best[1], z))


def roll_to(C, seg, want_u):
    """Wrist-roll joint move (about the vertical approach) so the moving-jaw direction u ~ want_u (unit, horizontal)."""
    best = None
    for d in np.linspace(-math.pi, math.pi, 73):
        q = np.asarray(C.q, float)[:5].copy(); q[4] += d
        if not (B.LIM[4][0] <= q[4] <= B.LIM[4][1]):
            continue
        u = jaw_dir(q, C.r, C.z); sc = float(u @ np.asarray(want_u, float))
        if best is None or (sc, -abs(d)) > best[0]:
            best = ((sc, -abs(d)), q)
    return C.joint(seg, best[1])


def board(shelf):
    return (350.0, 300.0, "shelf board z350") if shelf == "low" else (850.0, 800.0, "shelf board z850")


def to_shelf_hover(C, Z, zt):
    """From a loaded pose over the bin (jaws along X, z_arm 300): lift if needed, raise over the nose, roll the jaws along the shelf
    face (item above the spine), out to the board. Returns the place TCP."""
    nose_clear = Z + P.NOSE_TOP_REL + 20.0 + HANG
    if Z != 300.0:
        if C.r > P.R_MID:
            C.axis("T0 stage -> r 150 (lift rule)", r=P.R_MID)
        C.axis("T1 lift 300->%d (item held, r<=150)" % Z, z=Z)
    p = tcp(C)
    C.cart("T2 raise item over the nose top", [p[0], p[1], max(nose_clear, p[2])], jaw=JAW_Y)
    roll_to(C, "T2r wrist roll: jaws along the shelf face (item turns 90 deg)", (0.0, 1.0, 0.0))
    u = jaw_dir(C.q, C.r, C.z)
    place = np.array([B.FACE + DEPTH, B.Y0, zt + ITEM["h"] - GB + 3.0]) - P.GAP_AIM * u   # item centre on y -110, bottom 3 over the board
    p = tcp(C)
    C.cart("T3 arm to TCP 140 ahead of the pan, on the place line", [B.PAN_X0 + C.r + P.OFFSET_MIN, place[1], p[2]])
    r_h = 339.0 - (P.OFFSET_MIN - (place[0] - (B.PAN_X0 + 339.0)))
    C.axis("T4 stage out r -> %.0f (item over the nose)" % r_h, r=r_h)
    C.cart("T5 descend to pre-place (place + 80)", place + [0, 0, 80.0])
    C.comp("T6 stage r -> 339, TCP held", 339.0)
    return place


def rs_chain(shelf, spot):
    zt, Z, bname = board(shelf)
    xs, ys = spot
    centre = np.array([xs, ys, F + ITEM["h"] - GB])
    C = Ch(f"RS_{shelf}_x{int(xs)}_y{int(ys)}")
    pr = pick_r(centre, 300.0)
    if pr is None:
        C.ok = False; C.fail = dict(seg="basket grasp IK", why=["no clear top-down grasp with the jaw open"]); return C
    r_b, q_h, grasp = pr["r"], pr["q_hover"], pr["tcp"]
    C.family = pr["fam"]
    C.start(STOW, 0.0, 300.0)
    C.axis("B1 stage r 0 -> %.0f (stowed)" % r_b, r=r_b)
    C.joint("B2 joint move stow -> basket hover (grasp + 80)", q_h)
    C.grip("B3 jaw open 0.93", GRIP_PICK_OPEN)
    C.cart("B4 descend 80 to grasp", grasp, jaw=JAW_Y)
    C.grip("G close on the item", HOLD, event="attach")
    C.item = True; C.ignore = "bin floor"
    C.cart("L1a lift item off the floor 30", [grasp[0], grasp[1], grasp[2] + 30.0], jaw=JAW_Y)
    C.ignore = None
    C.cart("L1 lift item straight up (bottom 20 over the rim)", [grasp[0], grasp[1], F + WALL + 20.0 + HANG], jaw=JAW_Y)
    C.cart("L1b lift on (bottom 40 over the rim)", [grasp[0], grasp[1], F + WALL + 40.0 + HANG], jaw=JAW_Y)
    place = to_shelf_hover(C, Z, zt)
    C.ignore = bname
    C.cart("P1 descend 80 to place (bottom 3 over the board)", place)
    C.grip("R release (jaw 0.70)", GRIP_REL, event="detach")
    C.item = False
    C.cart("U1 up 80 (empty)", place + [0, 0, 80.0])
    C.ignore = None
    C.axis("U2 stage r 339 -> 150", r=P.R_MID)
    if Z != 300.0:
        C.axis("U3 lift %d->300 (r 150)" % Z, z=300.0)
    C.grip("U4 jaw -> stow", GRIP_STOW)
    C.joint("U5 joint move -> stow", STOW)
    C.axis("U6 stage r -> 0", r=0.0)
    return C


def sb_chain(shelf, spot):
    zt, Z, bname = board(shelf)
    xs, ys = spot
    grasp = np.array([B.FACE + DEPTH, B.Y0 - P.GAP_AIM, zt + ITEM["h"] - GB])
    centre_b = np.array([xs, ys, F + 3.0 + HANG])                                       # item bottom 3 mm over the bin floor
    C = Ch(f"SB_{shelf}_x{int(xs)}_y{int(ys)}")
    r_g = 339.0
    qg = P.ik_fresh(grasp, r_g, Z, pref="pos")
    if qg is None:
        C.ok = False; C.fail = dict(seg="grasp IK", why=["none"]); return C
    ok, sp = P.ik_step(grasp + [0, 0, 80.0], qg, r_g, Z)
    C.start(STOW, 0.0, 300.0)
    C.axis("IN1 stage r 0 -> 150 (stowed)", r=P.R_MID)
    if Z != 300.0:
        C.axis("IN2 lift 300 -> %d (stowed, r 150)" % Z, z=Z)
    C.joint("IN3a joint move stow -> pre-grasp joints (r 150)", sp["q"])
    C.grip("IN3j jaw open 0.93", GRIP_PICK_OPEN)
    C.axis("IN3b stage r 150 -> 339 at hover height", r=r_g)
    C.cart("IN4 descend 80 to grasp", grasp)
    C.grip("G close on the item", HOLD, event="attach")
    C.item = True; C.ignore = bname
    C.cart("L1a lift item 80", grasp + [0, 0, 80.0])
    C.ignore = None
    off = grasp[0] - (B.PAN_X0 + C.r)
    C.comp("L1b stage back, item held still", C.r - (P.OFFSET_MIN - off))
    nose_clear = Z + P.NOSE_TOP_REL + 20.0 + HANG
    C.cart("L1c lift item clear of the nose top", [grasp[0], grasp[1], max(nose_clear, grasp[2] + 80.0)])
    pr = pick_r(centre_b, 300.0, hover=80.0)
    if pr is None:
        C.ok = False; C.fail = dict(seg="basket place IK", why=["none"]); return C
    r_b, placeb = pr["r"], pr["tcp"]
    if Z != 300.0:
        C.axis("L2 stage -> r %.0f" % min(r_b, P.R_MID), r=min(r_b, P.R_MID))
        C.axis("L3 lift %d -> 300 (item held)" % Z, z=300.0)
        if abs(C.r - r_b) > 0.5:
            C.axis("L3b stage -> r %.0f" % r_b, r=r_b)
    else:
        C.axis("L2 stage -> r %.0f" % r_b, r=r_b)
    p = tcp(C)
    hover_z = max(p[2], F + WALL + 20.0 + HANG)
    C.cart("L4 over the basket spot", [placeb[0], placeb[1], hover_z])
    roll_to(C, "L4r wrist roll: jaws along X (item turns 90 deg)", pr["u"])
    p = tcp(C); u = jaw_dir(C.q, C.r, C.z)
    placeb = centre_b - P.GAP_AIM * u
    C.cart("L4c centre over the spot", [placeb[0], placeb[1], p[2]], jaw=JAW_Y)
    C.ignore = "bin floor"
    C.cart("L5 lower into the bin (bottom 3 over the floor)", placeb, jaw=JAW_Y)
    C.grip("R release (jaw 0.70)", GRIP_REL, event="detach")
    C.item = False
    C.cart("U1 up (fingertips 20 over the item top)", [placeb[0], placeb[1], F + ITEM["h"] + 18.0 + 20.0 + 20.0], jaw=JAW_Y)
    C.ignore = None
    C.grip("U2 jaw -> stow", GRIP_STOW)
    C.joint("U3 joint move -> stow", STOW)
    C.axis("U4 stage r -> 0", r=0.0)
    return C


def timing(S, segs):
    """Nominal film timing: per-sample dt from the axis speeds (stage 60, lift 48, TCP 50 mm/s, joints 0.6 rad/s, jaw 1 rad/s)."""
    t = [0.0]
    for i in range(1, len(S)):
        a, b = S[i - 1], S[i]
        dq = max(abs(x - y) for x, y in zip(a["q"][:5], b["q"][:5]))
        dj = abs(a["q"][5] - b["q"][5])
        dt = max(abs(a["r"] - b["r"]) / SPEED["stage"], abs(a["z_arm"] - b["z_arm"]) / SPEED["lift"],
                 float(np.linalg.norm(np.subtract(a["tcp"], b["tcp"]))) / SPEED["cart"], dq / SPEED["joint"], dj / SPEED["jaw"], 0.02)
        t.append(round(t[-1] + dt, 3))
    return t


def stage_sweep_over_bin(S):
    """Lowest stage part / loop (centreline - bundle) over the bin footprint during the chain (for static basket items)."""
    lo = (1e9, None); x0, x1 = M.BIN_IN["x"]; y0, y1 = M.BIN_IN["y"]
    for s in S:
        for n, b in B.robot_boxes(s["r"], s["z_arm"]):
            if n.startswith("stage/") and b[1] > x0 and b[0] < x1 and b[3] > y0 and b[2] < y1 and b[4] < lo[0]:
                lo = (round(b[4], 1), n, s["r"], [round(b[2]), round(b[3])])
    sb = (1e9, None)
    for s in S:
        for n, b in B.robot_boxes(s["r"], s["z_arm"]):
            if not n.startswith("stage/"):
                continue
            for bn, bb in M.bin_boxes(F, depth=WALL):
                d = B._bb_dist(b, bb)
                if d < sb[0]:
                    sb = (round(d, 1), f"{n} / {bn}", s["r"], s["z_arm"])
    return dict(z=lo[0], part=lo[1], at_r=lo[2], y_band=lo[3], stage_vs_bin_min_mm=sb[0], stage_vs_bin_what=sb[1], stage_vs_bin_at=sb[2:])


def run(kind, shelf, spot):
    C = (rs_chain if kind == "RS" else sb_chain)(shelf, spot)
    if not C.samples:
        return dict(name=C.name, kind=kind, shelf=shelf, spot_item_centre=list(spot), ok=False, fail=C.fail, samples=[], segments=[], events=[])
    S = C.summary()
    samples = [dict(seg=s["seg"], r=s["r"], z=s["z_arm"], q=[round(float(v), 4) for v in s["q"]], tcp=s["tcp"]) for s in C.samples]
    for s in samples:
        s["z_arm"] = s["z"]
    t = timing(samples, S["segments"])
    for s, tt in zip(samples, t):
        s["t"] = tt; del s["z_arm"]
    ev = [dict(e, t=t[e["sample"]]) for e in C.events]
    return dict(name=S["name"], kind=kind, shelf=shelf, spot_item_centre=list(spot), family=getattr(C, "family", "pos"), ok=S["ok"], fail=S["fail"],
                min_link=S["min_link"], min_item=S["min_item"], min_stage_shelf=S["min_stage_shelf"],
                min_lead=min(v["lead"] for v in S["seg_min"].values()), arm_top_max=S["arm_top_max"],
                stage_sweep_over_bin=stage_sweep_over_bin(C.samples) if C.samples else None,
                events=ev, duration_s=t[-1] if t else 0, segments=S["segments"], seg_min=S["seg_min"], samples=samples)


def _job(a):
    return run(*a)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    t0 = time.time()
    jobs = [(k, sh, sp) for sp in SPOTS for k in ("RS", "SB") for sh in ("low", "high")]
    with ProcessPoolExecutor(min(len(jobs), int(os.environ.get("NP", "4")))) as ex:
        res = list(ex.map(_job, jobs))
    for r in res:
        print(r["name"], "OK" if r["ok"] else "FAIL", r["fail"], "link", r.get("min_link"), "item", r.get("min_item"), "lead", r.get("min_lead"),
              "stage_shelf", r.get("min_stage_shelf"), "dur", r.get("duration_s"), "sweep", r.get("stage_sweep_over_bin"), flush=True)
    out = os.environ.get("OUT", "reshelve_raw_F%d.json" % F)
    json.dump(dict(F=F, item=ITEM, hold=HOLD, chains=res, secs=round(time.time() - t0)), open(os.path.join(HERE, out), "w"))
