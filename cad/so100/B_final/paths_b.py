"""B_final REV2 (review 2026-11-22): VERIFIED PICK -> BASKET WAYPOINT CHAINS with the held item modelled, plus headroom,
head-camera line of sight and docking tolerance. Imports robot_b.py read-only; writes paths_results.json + renders/B_path_*.png.

    PYTHONDONTWRITEBYTECODE=1 python3 paths_b.py [--no-render] [--zhigh 840]

The chain is the ONLY allowed motion for the week-1 software (no general planner). Every segment is sampled every 10 mm (TCP,
stage r, lift z) or 0.04 rad (joint moves); at every sample:
  * IK exact (< 1 mm, < 2 deg, joint step < 0.25 rad, continuous from the previous sample: no branch flips);
  * SO-100 moving links vs every box (shelf, basket, funnel lip, floor, stage parts incl. deck, mast, lift carriage, head, tray)
    and vs the stage cable loop (+ its 25 mm swing margin) - box model, link mesh vertices;
  * the HELD ITEM (66 x 120 can, TCP 20 mm below its top, axis along the approach) vs the same boxes and the cable loop;
  * stage + deck + SO-100 base vs the shelf (robot_b.stage_shelf_clear).
Chain (item at depth d behind the face, standing on the board, grasp TCP = board + 100):
  IN  stow (r 0, z 300) -> joint move to the pre-grasp joints -> lift to Z -> extend r 0 -> 339 -> descend 80 to the grasp
  G   close
  L1  lift the item until its bottom is 20 mm over the nose top (z_arm + 138)
  L2  retract r 339 -> r_c (item passes over the nose / end cap / spine on the y -110 centreline)
  L3  lower the lift Z -> 300 (high shelf)
  L4  move out to the outboard line y -200 at the same height, x -> drop x   (close-out 2026-11-23: was y -260 with the TCP
      140 ahead of the pan axis -> shoulder_lift static SF 2.1-2.4 on L5 (integration v5 CR 1, sim CR-SO100-SIM3); now the
      TCP is <= 80 ahead of the pan axis on L4-L6 (stage r_c = x_drop - 121, capped at r 150 so the lift may move in L3))
  L5  lower at y -200 until the item bottom is 20 mm over the funnel-lip top (TCP z 339)
  L6  slide inward to the release line y -160 (item over the bin, jaws open along X)
  R   open; U1 up 120 (empty); U2 retract r -> 0; U3 joint move to stow
"""
import os, sys, json, math, time, argparse
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
import robot_b as B
from concurrent.futures import ProcessPoolExecutor

STEP_MM, STEP_RAD, JUMP_RAD = 10.0, 0.04, 0.25
LINK_MIN, ITEM_MIN, STAGE_MIN = 5.0, 10.0, 10.0          # pass thresholds (mm)
ITEM_SELF_MIN = 5.0                                      # held item vs the SO-100's own shoulder / upper arm / forearm (rigid, no docking error)
R_MID = 150.0                                            # inbound: stow is carried to r 150, the joint move to pre-grasp happens there
NOSE_TOP_REL = 118.0
JAW_X = (1.0, 0.0, 0.0)
DOWN = (0.0, 0.0, -1.0)


# ------------------------------------------------------------------ item model
def item_points(p, a, d=B.CAN["d"], h=B.CAN["h"], top=B.CAN_GRIP_BELOW_TOP, nring=20):
    a = np.asarray(a, float) / np.linalg.norm(a)
    t = np.cross(a, [1.0, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1.0, 0]); t /= np.linalg.norm(t)
    b = np.cross(a, t)
    P = []
    for s in np.linspace(-top, h - top, 7):                 # along the approach: -20 = top, +100 = bottom
        c = p + s * a
        for k in range(nring):
            ang = 2 * math.pi * k / nring
            P.append(c + d / 2 * (math.cos(ang) * t + math.sin(ang) * b))
    for s in (-top, h - top):                               # end caps
        for rr in (d / 4, 0.0):
            for k in range(8):
                ang = 2 * math.pi * k / 8
                P.append(p + s * a + rr * (math.cos(ang) * t + math.sin(ang) * b))
    return np.array(P)


def _pt_dist_lead(P, r, z_arm, extra):
    L = B.bus_lead_points(r, z_arm, 40)
    d = np.linalg.norm(P[:, None, :] - L[None, :, :], axis=2).min()
    return float(d - B.LEAD_R - extra)


def check(q, r, z_arm, item=None, ignore_board=None):
    """Returns dict of the minimum clearances at one sample."""
    out = {}
    bc = B.box_clearance(q, r, z_arm, True, stride=4)
    out["link"] = (bc[0]["min_mm"], bc[0]["obstacle"], bc[0]["link"])
    pts = B.so_points_world(q, r, z_arm, stride=6, links=B.MOVING_LINKS)
    allp = np.vstack(list(pts.values()))
    out["link_lead"] = round(_pt_dist_lead(allp, r, z_arm, B.LEAD_SWING), 1)
    out["stage_shelf"] = B.stage_shelf_clear(r, z_arm)
    if item is not None:
        p, a, _ = B.tcp_world(q, r, z_arm)
        I = item_points(p, a)
        best = (1e9, None); selfb = (1e9, None)
        for nm, bx in B.env_boxes(r, z_arm, True):
            if ignore_board and nm == ignore_board:
                continue
            dd = float(B._box_sd(I, bx).min())
            if dd < best[0]:
                best = (round(dd, 1), nm)
        # held item vs the SO-100's own upper links (not the gripper / jaw that hold it)
        for ln in ("shoulder", "upper_arm", "lower_arm"):
            Pl = pts[ln]
            dd = float(np.linalg.norm(Pl[:, None, :] - I[None, ::3, :], axis=2).min()) - 0.0
            if dd < selfb[0]:
                selfb = (round(dd, 1), "so100 " + ln)
        out["item"] = best
        out["item_self"] = selfb
        out["item_lead"] = round(_pt_dist_lead(I, r, z_arm, B.LEAD_SWING), 1)
        out["item_bottom_z"] = round(float((p + (B.CAN["h"] - B.CAN_GRIP_BELOW_TOP) * a)[2]), 1)
    out["arm_top_z"] = round(float(allp[:, 2].max()), 1)
    ov = allp[allp[:, 0] > B.FACE - 10.0]
    out["arm_top_over_shelf_z"] = round(float(ov[:, 2].max()), 1) if len(ov) else None
    return out


def ik_step(target, q_prev, r, z_arm, jaw=JAW_X):
    sols = B.ik(target, DOWN, r, z_arm, jaw, seeds=[np.array(q_prev)])
    s = min(sols, key=lambda x: x["pos_err_mm"] + x["dir_err_deg"])
    ok = s["pos_err_mm"] < 1.0 and s["dir_err_deg"] < 2.0 and float(np.max(np.abs(s["q"] - np.array(q_prev)))) < JUMP_RAD
    return ok, s


def ik_fresh(target, r, z_arm, jaw=JAW_X, pref="torque"):
    seeds = [np.array(x, float) for x in B.SEEDS]
    seeds += [np.r_[x[:4], rr] for x in seeds[:8] for rr in (1.57, -1.57)]
    sols = B.ik(target, DOWN, r, z_arm, jaw, seeds=seeds)
    good = [s for s in sols if s["pos_err_mm"] < 1.0 and s["dir_err_deg"] < 2.0]
    if not good:
        return None
    best = None
    for s in good:
        q = B.q_from(s["q"])
        m = min(c["min_mm"] for c in B.box_clearance(q, r, z_arm, True, stride=4))
        if m <= LINK_MIN:
            continue
        w = round(B.worst_joint(q, r, z_arm, 0.35)[1], 2)
        pos = float(s["q"][4]) >= 0.0
        key = {"torque": (0, w), "pos": (not pos, w), "neg": (pos, w)}[pref]   # wrist-roll family (gripper body side)
        if best is None or key < best[0]:
            best = (key, s)
    return None if best is None else best[1]["q"]


class Chain:
    def __init__(self, name):
        self.name, self.segs, self.samples, self.ok, self.fail = name, [], [], True, None
        self.q = None; self.r = None; self.z = None; self.item = False; self.ignore = None

    def _rec(self, seg, q, r, z):
        c = check(B.q_from(q), r, z, item=True if self.item else None, ignore_board=self.ignore)
        row = dict(seg=seg, r=round(r, 1), z_arm=round(z, 1), q=[round(float(x), 4) for x in q],
                   tcp=[round(float(x), 1) for x in B.tcp_world(B.q_from(q), r, z)[0]], **c)
        self.samples.append(row)
        bad = []
        if c["link"][0] < LINK_MIN: bad.append(f"link {c['link']}")
        if c["link_lead"] < 0: bad.append(f"link vs cable loop {c['link_lead']}")
        if c["stage_shelf"][0] < STAGE_MIN: bad.append(f"stage vs shelf {c['stage_shelf']}")
        if self.item and c["item"][0] < ITEM_MIN: bad.append(f"item {c['item']}")
        if self.item and c["item_self"][0] < ITEM_SELF_MIN: bad.append(f"item vs own links {c['item_self']}")
        if self.item and c["item_lead"] < 0: bad.append(f"item vs cable loop {c['item_lead']}")
        if bad and self.ok:
            self.ok = False; self.fail = dict(seg=seg, why=bad, sample=len(self.samples) - 1)
        return row

    def start(self, q, r, z):
        self.q, self.r, self.z = np.array(q, float), r, z
        self.segs.append(dict(seg="start", i0=0)); self._rec("start", self.q, r, z)

    def cart(self, seg, target, jaw=JAW_X):
        if not self.ok:
            return False
        p0 = B.tcp_world(B.q_from(self.q), self.r, self.z)[0]; target = np.asarray(target, float)
        n = max(1, int(math.ceil(np.linalg.norm(target - p0) / STEP_MM)))
        self.segs.append(dict(seg=seg, kind="cartesian", frm=[round(float(x), 1) for x in p0], to=[round(float(x), 1) for x in target],
                              i0=len(self.samples)))
        for k in range(1, n + 1):
            ok, s = ik_step(p0 + (target - p0) * k / n, self.q, self.r, self.z, jaw)
            if not ok:
                if self.ok:
                    self.ok = False; self.fail = dict(seg=seg, why=[f"IK {s['pos_err_mm']:.1f} mm / {s['dir_err_deg']:.1f} deg / jump"], sample=len(self.samples))
                return False
            self.q = s["q"]; self._rec(seg, self.q, self.r, self.z)
        return True

    def axis(self, seg, r=None, z=None):
        if not self.ok:
            return False
        r1 = self.r if r is None else r; z1 = self.z if z is None else z
        n = max(1, int(math.ceil(max(abs(r1 - self.r), abs(z1 - self.z)) / STEP_MM)))
        self.segs.append(dict(seg=seg, kind="stage" if r is not None else "lift", frm=[self.r, self.z], to=[r1, z1], i0=len(self.samples)))
        r0, z0 = self.r, self.z
        for k in range(1, n + 1):
            self.r = r0 + (r1 - r0) * k / n; self.z = z0 + (z1 - z0) * k / n
            self._rec(seg, self.q, self.r, self.z)
        return True

    def comp(self, seg, r):
        if not self.ok:
            return False
        """Stage move with the TCP held still in the world (the arm extends while the stage retracts)."""
        p0 = B.tcp_world(B.q_from(self.q), self.r, self.z)[0]
        n = max(1, int(math.ceil(abs(r - self.r) / STEP_MM)))
        self.segs.append(dict(seg=seg, kind="stage, TCP held", frm=[self.r, self.z], to=[r, self.z], i0=len(self.samples)))
        r0 = self.r
        for k in range(1, n + 1):
            rr = r0 + (r - r0) * k / n
            ok, s = ik_step(p0, self.q, rr, self.z)
            if not ok:
                if self.ok:
                    self.ok = False; self.fail = dict(seg=seg, why=[f"IK {s['pos_err_mm']:.1f} mm / jump"], sample=len(self.samples))
                return False
            self.q = s["q"]; self.r = rr; self._rec(seg, self.q, rr, self.z)
        return True

    def joint(self, seg, q1):
        if not self.ok:
            return False
        q1 = np.asarray(q1, float)
        n = max(1, int(math.ceil(float(np.max(np.abs(q1 - self.q))) / STEP_RAD)))
        self.segs.append(dict(seg=seg, kind="joint", frm=[round(float(x), 4) for x in self.q], to=[round(float(x), 4) for x in q1],
                              i0=len(self.samples)))
        q0 = self.q.copy()
        for k in range(1, n + 1):
            self.q = q0 + (q1 - q0) * k / n; self._rec(seg, self.q, self.r, self.z)
        return True

    def summary(self):
        S = self.samples
        def mn(key, filt=lambda s: True):
            v = [s[key][0] if isinstance(s[key], (list, tuple)) else s[key] for s in S if key in s and filt(s)]
            return None if not v else round(min(v), 1)
        seg_min = {}
        for s in S:
            d = seg_min.setdefault(s["seg"], dict(link=1e9, item=None, item_self=None, stage_shelf=1e9, lead=1e9))
            if "item_self" in s and (d["item_self"] is None or s["item_self"][0] < d["item_self"]): d["item_self"] = s["item_self"][0]
            if s["link"][0] < d["link"]: d["link"] = s["link"][0]; d["link_what"] = s["link"][1] + " / " + str(s["link"][2])
            if s["stage_shelf"][0] < d["stage_shelf"]: d["stage_shelf"] = s["stage_shelf"][0]; d["stage_what"] = s["stage_shelf"][1] + " / " + s["stage_shelf"][2]
            ld = min(s["link_lead"], s.get("item_lead", 1e9))
            if ld < d["lead"]: d["lead"] = ld
            if "item" in s and (d["item"] is None or s["item"][0] < d["item"]): d["item"] = s["item"][0]; d["item_what"] = s["item"][1]
        return dict(name=self.name, ok=self.ok, fail=self.fail, n_samples=len(S), segments=self.segs, seg_min=seg_min,
                    min_link=mn("link"), min_item=mn("item", lambda s: not s["seg"].startswith("L1")), min_stage_shelf=mn("stage_shelf"),
                    arm_top_max=max(s["arm_top_z"] for s in S),
                    arm_top_over_shelf_max=max([s["arm_top_over_shelf_z"] for s in S if s["arm_top_over_shelf_z"] is not None] or [None]))


# ------------------------------------------------------------------ shelf shift (docking error), same method as poses_b.py
_B0 = (list(B.BOARDS), list(B.UPRIGHTS), list(B.BACKP))


def shift_env(s):
    sh = lambda b: (b[0] + s, b[1] + s) + tuple(b[2:])
    B.BOARDS[:] = [sh(b) for b in _B0[0]]; B.UPRIGHTS[:] = [sh(b) for b in _B0[1]]; B.BACKP[:] = [sh(b) for b in _B0[2]]
    return B.FACE + s


def stow_q():
    R = json.load(open(os.path.join(HERE, "results.json")))
    return R["poses"]["stow"]["q"]


OFFSET_MIN = 140.0       # TCP at least this far ahead of the pan axis before the lift-out (item clear of the nose x range)
OFFSET_DROP = 80.0       # close-out 2026-11-23: TCP this far ahead of the pan axis on the drop legs (was OFFSET_MIN)
DROP_Y_OUT = -200.0      # close-out 2026-11-23: outboard lowering line (robot_b.DROP_Y_OUT -260 kept for the drop-strip study)
GAP_AIM = 12.0           # close-out 2026-11-23 (sim CR-SO100-SIM1): jaws close along CAD Y; the TCP is aimed 12 mm toward -Y of
                         # the item so the open gap is centred on it (the moving jaw then pushes the item onto the fixed pad)


def pick_chain(shelf, depth, x_drop, z_high, shift=0.0, q_stow=None):
    best = None
    for pref in ("pos", "neg"):
        C = _pick_chain(shelf, depth, x_drop, z_high, shift, q_stow, pref)
        C.roll_family = pref
        if C.ok:
            return C
        best = best or C
    return best


def _pick_chain(shelf, depth, x_drop, z_high, shift, q_stow, pref):
    face = shift_env(shift)
    zt = 350.0 if shelf == "low" else 850.0
    Z = 300.0 if shelf == "low" else z_high
    board = "shelf board z350" if shelf == "low" else "shelf board z850"
    grasp = np.array([face + depth, B.Y0 - GAP_AIM, zt + B.CAN["h"] - B.CAN_GRIP_BELOW_TOP])
    pre = grasp + [0, 0, 80.0]
    C = Chain(f"{shelf}_d{int(depth)}_x{int(x_drop)}_s{int(shift)}_z{int(Z)}")
    r_g = min(339.0, 339.0 + shift)          # docked too close: stop the stage short so the arm pose is the nominal one
    qg = ik_fresh(grasp, r_g, Z, pref=pref)
    if qg is None:
        C.ok = False; C.fail = dict(seg="grasp IK", why=["no clear top-down solution with jaws along X"]); shift_env(0.0); return C
    ok, sp = ik_step(pre, qg, r_g, Z)
    qp = sp["q"]
    # ---- inbound (empty)
    C.start(q_stow, 0.0, 300.0)
    C.axis("IN1 extend r 0->150 (stowed)", r=R_MID)
    if Z != 300.0:
        C.axis("IN2 lift 300->Z (stowed, r 150)", z=Z)
    C.joint("IN3a joint move stow->pre-grasp joints (r 150)", qp)
    C.axis("IN3b extend r 150->r_g (339) at hover height", r=r_g)
    C.cart("IN4 descend 80 to grasp", grasp)
    # ---- loaded
    C.item = True; C.ignore = board
    lift_to = Z + NOSE_TOP_REL + 20.0 + (B.CAN["h"] - B.CAN_GRIP_BELOW_TOP)        # TCP z with item bottom 20 over the nose top
    off = grasp[0] - (B.PAN_X0 + r_g)
    if off < OFFSET_MIN:                                                             # front row: item over the nose x range
        C.cart("L1a lift item 80", grasp + [0, 0, 80.0])
        C.ignore = None
        C.comp("L1b stage back, item held still", r_g - (OFFSET_MIN - off))
        C.cart("L1c lift item clear of the nose top", [grasp[0], grasp[1], max(lift_to, grasp[2] + 80.0)])
    else:
        C.cart("L1 lift item clear of the nose top", [grasp[0], grasp[1], max(lift_to, grasp[2] + 80.0)])
    C.ignore = None
    p_now = B.tcp_world(B.q_from(C.q), C.r, C.z)[0]
    off = p_now[0] - (B.PAN_X0 + C.r)                                                # TCP x ahead of the pan axis
    r_c = float(np.clip(x_drop - B.PAN_X0 - OFFSET_DROP, 0.0, R_MID))       # drop point <= 80 ahead of the pan; r <= 150 (lift may move)
    if Z != 300.0:
        r_l = min(r_c, float(np.clip(x_drop - B.PAN_X0 - OFFSET_MIN, 0.0, 339.0)))   # lower OFFSET_MIN-retracted (board edge)
        C.axis("L2 retract r -> r_l", r=r_l)
        C.axis("L3 lower lift Z->300", z=300.0)
        if r_c > r_l + 0.5:
            C.axis("L3b stage out r -> r_c (z 300)", r=r_c)
    else:
        C.axis("L2 retract r -> r_c", r=r_c)
    p_now = B.tcp_world(B.q_from(C.q), C.r, C.z)[0]
    C.cart("L4 out to y -200 (x -> drop x)", [x_drop, DROP_Y_OUT, p_now[2]])
    C.cart("L5 lower outboard to TCP z 339", [x_drop, DROP_Y_OUT, B.DROP_Z])
    C.cart("L6 slide in to y -160 (release)", [x_drop, B.DROP_Y, B.DROP_Z])
    q_rel, r_rel = C.q.copy(), C.r
    # ---- release, empty return
    C.item = False
    C.cart("U1 up 120 (empty, jaws open)", [x_drop, B.DROP_Y, B.DROP_Z + 120.0])
    C.axis("U2 retract r->0", r=0.0)
    C.joint("U3 joint move to stow", q_stow)
    shift_env(0.0)
    out = C
    out.release = dict(q=[round(float(x), 4) for x in q_rel], r=r_rel, x=x_drop)
    return out


# ------------------------------------------------------------------ drop strip: how far +Y can the release go, max item width
def drop_strip(x_drop=200.0):
    rows = []
    for y in np.arange(-175.0, -129.0, 5.0):
        q = ik_fresh(np.array([x_drop, y, B.DROP_Z]), max(0.0, x_drop - 191.0), 300.0)
        if q is None:
            for rr in (0.0, 25.0, 50.0, 100.0):
                q = ik_fresh(np.array([x_drop, y, B.DROP_Z]), rr, 300.0)
                if q is not None:
                    r = rr; break
        else:
            r = max(0.0, x_drop - 191.0)
        if q is None:
            rows.append(dict(y=y, ok=False)); continue
        c = check(B.q_from(q), r, 300.0, item=True)
        rows.append(dict(y=y, ok=True, r=r, link=c["link"], item=c["item"], link_lead=c["link_lead"]))
    return rows


# ------------------------------------------------------------------ head camera line of sight
def _tris(q, r, z_arm):
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    Tw = B.link_T_world(q, r, z_arm)
    T = []
    for ln, L in B.K.LINKS.items():
        for m in L["meshes"]:
            key = ("tri", m)
            if key not in B._MESH:
                rd = vtk.vtkSTLReader(); rd.SetFileName(os.path.join(B.K.VEND, m)); rd.Update()
                pd = rd.GetOutput(); P = vtk_to_numpy(pd.GetPoints().GetData()).astype(float)
                C = vtk_to_numpy(pd.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
                B._MESH[key] = P[C]
            V = B._MESH[key]
            M = Tw[ln]
            T.append(np.einsum("ij,nkj->nki", M[:3, :3], V) + M[:3, 3])
    return np.vstack(T)


def ray_hits_tris(o, p, T):
    d = p - o; L = np.linalg.norm(d); d = d / L
    v0, v1, v2 = T[:, 0], T[:, 1], T[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    h = np.cross(d, e2); a = np.einsum("ij,ij->i", e1, h)
    with np.errstate(divide="ignore", invalid="ignore"):
        f = 1.0 / a; s = o - v0; u = f * np.einsum("ij,ij->i", s, h)
        qv = np.cross(s, e1); v = f * (qv @ d); t = f * np.einsum("ij,ij->i", e2, qv)
    hit = (np.abs(a) > 1e-9) & (u >= 0) & (u <= 1) & (v >= 0) & (u + v <= 1) & (t > 1.0) & (t < L - 1.0)
    return bool(hit.any())


def ray_hits_box(o, p, b):
    d = p - o; tmin, tmax = 0.0, 1.0
    for i in range(3):
        lo, hi = b[2 * i], b[2 * i + 1]
        if abs(d[i]) < 1e-12:
            if o[i] < lo or o[i] > hi:
                return False
            continue
        t1, t2 = (lo - o[i]) / d[i], (hi - o[i]) / d[i]
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
        if tmin > tmax:
            return False
    return tmax > 0.002 and tmin < 0.998


CAM_O = np.array([-127.7, -55.0, 1202.0])               # head_report.json: optical centre at pan 0
CAM_N = np.array([0.766, 0.0, -0.643])                   # view direction (tilt -40)
CAM_U = np.array([0.643, 0.0, 0.766])                    # image up
CAM_FOV = (34.7, 45.3)                                   # C270 640x480 portrait (H, V) deg


def in_fov(p):
    d = p - CAM_O; left = np.cross(CAM_U, CAM_N)
    x, yl, zu = d @ CAM_N, d @ left, d @ CAM_U
    return abs(math.degrees(math.atan2(yl, x))) <= CAM_FOV[0] / 2 and abs(math.degrees(math.atan2(zu, x))) <= CAM_FOV[1] / 2


def camera_check(q, r, z_arm, face, depth, board_top):
    """Tag 60 mm on the item's FRONT face (facing the robot), centre at board + 60; and the item top centre."""
    T = _tris(q, r, z_arm)
    xf = face + depth - B.CAN["d"] / 2
    pts = {"tag centre": np.array([xf, B.Y0, board_top + 60.0])}
    for nm, dy, dz in (("tag TL", 30, 30), ("tag TR", -30, 30), ("tag BL", 30, -30), ("tag BR", -30, -30)):
        pts[nm] = np.array([xf, B.Y0 + dy, board_top + 60.0 + dz])
    pts["item top centre"] = np.array([face + depth, B.Y0, board_top + B.CAN["h"]])
    stage = [b for n, b in B.robot_boxes(r, z_arm) if n.startswith("stage/")]
    out = {}
    for nm, p in pts.items():
        occ_arm = ray_hits_tris(CAM_O, p, T)
        occ_stage = any(ray_hits_box(CAM_O, p, b) for b in stage)
        occ_board = any(ray_hits_box(CAM_O, p, b) for b in B.BOARDS if not (b[5] == board_top))
        out[nm] = dict(in_fov=in_fov(p), blocked_by_so100=occ_arm, blocked_by_stage=occ_stage, blocked_by_other_board=occ_board,
                       visible=in_fov(p) and not (occ_arm or occ_stage or occ_board))
    return out


# ------------------------------------------------------------------ renders of a chain (key frames as ghosts)
def render_chain(tag, C, frames, item_frames):
    import vtk
    from cadquery.occ_impl.assembly import toVTK
    S = C.samples
    main = S[frames[-1]]
    q = B.q_from(main["q"])
    assy = B.robot_assembly(main["r"], main["z_arm"], tag)
    ren = toVTK(assy, tolerance=0.5, angularTolerance=0.4)
    for act in B.so_actors(q, main["r"], main["z_arm"]):
        ren.AddActor(act)
    for i in frames[:-1]:
        s = S[i]
        for act in B.so_actors(B.q_from(s["q"]), s["r"], s["z_arm"]):
            act.GetProperty().SetOpacity(0.25); ren.AddActor(act)
    # held item along the chain + the TCP trace + the cable loop
    for i in item_frames:
        s = S[i]
        p, a, _ = B.tcp_world(B.q_from(s["q"]), s["r"], s["z_arm"])
        cyl = vtk.vtkCylinderSource(); cyl.SetRadius(B.CAN["d"] / 2); cyl.SetHeight(B.CAN["h"]); cyl.SetResolution(30)
        tf = vtk.vtkTransform(); c = p + (B.CAN["h"] / 2 - B.CAN_GRIP_BELOW_TOP) * a
        tf.Translate(*c); tf.RotateX(90)
        f = vtk.vtkTransformPolyDataFilter(); f.SetInputConnection(cyl.GetOutputPort()); f.SetTransform(tf)
        mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(f.GetOutputPort())
        ac = vtk.vtkActor(); ac.SetMapper(mp); ac.GetProperty().SetColor(0.85, 0.2, 0.2)
        ac.GetProperty().SetOpacity(1.0 if i == item_frames[-1] else 0.35); ren.AddActor(ac)
    pts = vtk.vtkPoints(); lines = vtk.vtkCellArray()
    tr = [s["tcp"] for s in S]
    for k, t in enumerate(tr):
        pts.InsertNextPoint(*t)
    pl = vtk.vtkPolyLine(); pl.GetPointIds().SetNumberOfIds(len(tr))
    for k in range(len(tr)):
        pl.GetPointIds().SetId(k, k)
    lines.InsertNextCell(pl)
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetLines(lines)
    tube = vtk.vtkTubeFilter(); tube.SetInputData(pd); tube.SetRadius(2.5); tube.SetNumberOfSides(8)
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(tube.GetOutputPort())
    ac = vtk.vtkActor(); ac.SetMapper(mp); ac.GetProperty().SetColor(0.1, 0.6, 0.2); ren.AddActor(ac)
    L = B.bus_lead_points(main["r"], main["z_arm"], 60)[:-2]
    pts2 = vtk.vtkPoints(); [pts2.InsertNextPoint(*x) for x in L]
    pl2 = vtk.vtkPolyLine(); pl2.GetPointIds().SetNumberOfIds(len(L))
    for k in range(len(L)):
        pl2.GetPointIds().SetId(k, k)
    la = vtk.vtkCellArray(); la.InsertNextCell(pl2)
    pd2 = vtk.vtkPolyData(); pd2.SetPoints(pts2); pd2.SetLines(la)
    tb2 = vtk.vtkTubeFilter(); tb2.SetInputData(pd2); tb2.SetRadius(4.0); tb2.SetNumberOfSides(8)
    mp2 = vtk.vtkPolyDataMapper(); mp2.SetInputConnection(tb2.GetOutputPort())
    ac2 = vtk.vtkActor(); ac2.SetMapper(mp2); ac2.GetProperty().SetColor(0.1, 0.1, 0.1); ren.AddActor(ac2)
    # funnel lip
    lip = B._box(*B.LIP)
    import cadquery as cq
    a2 = cq.Assembly(); a2.add(lip, color=cq.Color(0.95, 0.75, 0.1))
    r2 = toVTK(a2, tolerance=0.5)
    acs = r2.GetActors(); acs.InitTraversal()
    for _ in range(acs.GetNumberOfItems()):
        ren.AddActor(acs.GetNextActor())
    ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1400, 1050)
    paths = []
    for v in ("iso", "side", "front"):
        cam = ren.GetActiveCamera(); d, up = B.VIEWS[v]
        cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up); cam.SetParallelProjection(v != "iso")
        ren.ResetCamera(); cam.Zoom(1.15); win.Render()
        f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.ReadFrontBufferOff(); f.Update()
        w = vtk.vtkPNGWriter(); p = os.path.join(B.OUTDIR, f"B_path_{tag}_{v}.png"); w.SetFileName(p); w.SetInputConnection(f.GetOutputPort()); w.Write()
        paths.append(os.path.relpath(p, HERE))
    return paths


def loaded_torques(C, payloads=(0.05, 0.25, 0.30)):
    """close-out 2026-11-23: static gravity torque (robot_b.joint_torques) on every LOADED sample (grasp .. release), item at
    the TCP; arm mass x1.0 and x1.2. Returns {joint_payload: [max x1.0, max x1.2, segment]} and the SF on 2.29 N*m."""
    out = {}
    for s in C.samples:
        if not (s["seg"].startswith("L") or s["seg"].startswith("IN4")):
            continue
        q = B.q_from(s["q"]); t0 = B.joint_torques(q, s["r"], s["z_arm"], 0.0)
        for m in payloads:
            t = B.joint_torques(q, s["r"], s["z_arm"], m)
            for k in ("shoulder_lift", "elbow_flex", "wrist_flex"):
                v1, v12 = abs(t[k]), abs(t[k] + 0.2 * t0[k])
                key = f"{k}_{m}"
                cur = out.get(key, [0.0, 0.0, None])
                out[key] = [max(cur[0], round(v1, 3)), max(cur[1], round(v12, 3)), s["seg"].split()[0] if v12 > cur[1] else cur[2]]
    for m in payloads:
        w = max(("shoulder_lift", "elbow_flex", "wrist_flex"), key=lambda k: out[f"{k}_{m}"][1])
        out[f"static_sf_worst_{m}"] = [w, round(2.29 / out[f"{w}_{m}"][0], 2), round(2.29 / out[f"{w}_{m}"][1], 2), out[f"{w}_{m}"][2]]
    return out


def _run_case(a):
    sh, d, x, z, s, qs = a
    C = pick_chain(sh, d, x, z, s, qs)
    C.torques = loaded_torques(C) if C.ok else None
    return C


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--zhigh", type=float, default=B.Z_HIGH_PICK)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--workers", type=int, default=4)
    A = ap.parse_args()
    t0 = time.time()
    qs = stow_q()
    R = dict(note="paths_b.py REV3 + close-out 2026-11-23 (drop legs TCP <= 80 ahead of the pan at y -200, r_c <= 150; grasp aimed 12 mm -Y = open-gap centre): verified pick->basket waypoint chains with the held item (66 x 120 can) modelled",
             thresholds=dict(link_mm=LINK_MIN, item_mm=ITEM_MIN, stage_shelf_mm=STAGE_MIN, cable_swing_margin_mm=B.LEAD_SWING),
             z_high=A.zhigh, chains=[])
    cases = [(sh, d, x, 0.0) for sh in ("low", "high") for d in (50.0, 100.0, 150.0) for x in (150.0, 220.0, 290.0)]
    cases += [(sh, d, 220.0, s) for sh in ("low", "high") for d in (50.0, 100.0, 150.0) for s in (-10.0, 10.0)]   # REV3: + the governing 100 mm row
    if A.quick:
        cases = [("low", 100.0, 220.0, 0.0), ("high", 100.0, 220.0, 0.0)]
    keep = {}
    with ProcessPoolExecutor(max_workers=A.workers) as ex:
        res = list(ex.map(_run_case, [(sh, d, x, A.zhigh, s, qs) for sh, d, x, s in cases]))
    for (sh, d, x, s), C in zip(cases, res):
        S = C.summary(); S.update(shelf=sh, depth=d, x_drop=x, shift=s, release=getattr(C, "release", None),
                                  roll_family=getattr(C, "roll_family", None), loaded_torques=getattr(C, "torques", None))
        R["chains"].append(S)
        print(S["name"], "OK" if S["ok"] else f"FAIL {S['fail']}", "link", S["min_link"], "item", S["min_item"], "stage", S["min_stage_shelf"],
              "top", S["arm_top_max"], "SF 0.25/0.05 kg (x1.0, x1.2)", (S["loaded_torques"] or {}).get("static_sf_worst_0.25"), (S["loaded_torques"] or {}).get("static_sf_worst_0.05"),
              round(time.time() - t0), "s", flush=True)
        if s == 0.0 and d == 100.0 and x == 220.0:
            keep[sh] = C
    # headroom (high shelf): highest SO-100 point in every high chain, above the high board top
    hi = [c for c in R["chains"] if c["shelf"] == "high"]
    ov = [c["arm_top_over_shelf_max"] for c in hi if c["arm_top_over_shelf_max"] is not None]
    R["headroom"] = dict(arm_top_max_z_anywhere=max(c["arm_top_max"] for c in hi),
                         arm_top_over_shelf_max_z=max(ov), free_height_needed_above_high_board_mm=round(max(ov) - 850.0, 1),
                         note="max z of any SO-100 mesh vertex with x > face - 10 over every high-shelf chain sample")
    # drop strip
    R["drop_strip_x200"] = drop_strip(200.0)
    print("drop strip", [(r["y"], r.get("link"), r.get("item")) for r in R["drop_strip_x200"]], flush=True)
    # camera
    cam = {}
    for sh in ("low", "high"):
        zt = 350.0 if sh == "low" else 850.0; Z = 300.0 if sh == "low" else A.zhigh
        for d in (50.0, 100.0, 150.0):
            grasp = np.array([B.FACE + d, B.Y0, zt + 100.0])
            qg = ik_fresh(grasp, 339.0, Z)
            ok, sp = ik_step(grasp + [0, 0, 80.0], qg, 339.0, Z)
            cam[f"{sh}_d{int(d)}"] = {"look (arm stowed, r 0, lift DOWN at 300)": camera_check(B.q_from(qs), 0.0, 300.0, B.FACE, d, zt),
                                      "look (arm stowed, r 0, lift at Z)": camera_check(B.q_from(qs), 0.0, Z, B.FACE, d, zt),
                                      "pre-grasp (r 339, TCP +80)": camera_check(B.q_from(sp["q"]), 339.0, Z, B.FACE, d, zt),
                                      "grasp": camera_check(B.q_from(qg), 339.0, Z, B.FACE, d, zt)}
    R["camera"] = cam
    print("camera", json.dumps({k: {p: sum(v["visible"] for v in pv.values()) for p, pv in vv.items()} for k, vv in cam.items()}), flush=True)
    # renders
    if not A.no_render:
        R["renders"] = []
        for sh, C in keep.items():
            S = C.samples
            idx = {sg["seg"]: sg["i0"] for sg in C.segs}
            segs = [sg["seg"] for sg in C.segs]
            def first(prefix):
                return next(idx[s] for s in segs if s.startswith(prefix))
            iL1 = first("L1"); iL2 = first("L2"); iL4 = first("L4"); iL5 = first("L5"); iL6 = first("L6"); iU1 = first("U1")
            fr = [iL1, iL2 - 1, iL4, iL5, iL6 - 1, iU1 - 1]
            R["renders"] += render_chain(sh, C, fr, [iL1, iL2 - 1, iL4, iL5, iL6 - 1, iU1 - 1])
            print("rendered", sh, round(time.time() - t0), flush=True)
    R["runtime_s"] = round(time.time() - t0)
    json.dump(R, open(os.path.join(HERE, "paths_results.json" if A.zhigh == B.Z_HIGH_PICK else f"paths_results_z{int(A.zhigh)}.json"), "w"),
              indent=1, default=float)
    print("done", R["runtime_s"])


if __name__ == "__main__":
    main()
