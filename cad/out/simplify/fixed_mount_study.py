"""Quick feasibility study (simplify/arm_platform.md, option C): SO-100 on a FIXED mount (no telescoping stage).

Reuses cad/so100/B_final/{robot_b,paths_b}.py READ-ONLY (monkeypatched in memory, nothing written there).
Model: the pan axis is fixed at x = 41 + r_f (r_f = the old stage value it is frozen at). The SO-100 base stays at
z_arm + 132 on a printed riser block over a shortened fixed 2020 spine (spine x -120 .. pan + 10, z_arm + 78..98; riser
x pan-75 .. pan+33, y -170..-50, z_arm + 98..132 = the SO-100 base footprint + 5 mm, front edge where today's deck front is). No carrier, no belt, no end cap, no nose, no
stage cable loop. The robot docks CLOSER by (339 - r_f), so every pick sees the same arm-relative geometry as today's r 339
pick. The stage moves of the old chain are replaced by BASE moves (shelf shifted in 10 mm steps):

  stow (undocked +40) -> lift to Z -> joint move to pre-grasp -> BASE in 40 -> descend 80 -> close -> lift item 80
  -> BASE out 210 (item held) -> lower lift to 300 -> L4 out to y -200 -> L5 lower to TCP z 339 -> L6 slide to y -160
  -> open, up 120 -> joint move to stow.

Same checks and thresholds as paths_b.py (links >= 5, item >= 10, item vs own links >= 5, platform vs shelf >= 10).
    PYTHONDONTWRITEBYTECODE=1 python3 fixed_mount_study.py
"""
import os, sys, json, math, types
HERE = os.path.dirname(os.path.abspath(__file__))
BF = os.path.abspath(os.path.join(HERE, "..", "..", "so100", "B_final"))
sys.path.insert(0, BF)
import numpy as np
import robot_b as B
import paths_b as P

BACK = 40.0          # undocked standoff added for every lift move and for the arm's joint move to pre-grasp
OUT = 210.0          # loaded back-out before the lift lowers / the drop: item edge 10+ mm clear of the board face at depth 150 (150 failed the 150-deep high row)


def bb(x0, x1, y0, y1, z0, z1):
    return types.SimpleNamespace(xmin=x0, xmax=x1, ymin=y0, ymax=y1, zmin=z0, zmax=z1)


def set_platform(r_f):
    pan = B.PAN_X0 + r_f
    B._ST["bb"] = [("spine_short", bb(-120.0, pan + 10.0, -120.0, -100.0, 78.0, 98.0), False),
                   ("so100_deck", bb(pan - 75.0, pan + 33.0, -170.0, -50.0, 98.0, 132.0), False),
                   ("stage_bracket", bb(-125.0, -95.0, -146.0, -74.0, 30.0, 150.0), False)]
    far = np.array([[5000.0, 5000.0, 5000.0]])
    B.bus_lead_points = lambda r, z, n=60: far
    B._lead_box = lambda r, z, m=0.0: (4990, 5010, 4990, 5010, 4990, 5010)
    P._pt_dist_lead = lambda Pp, r, z, extra: 1e3
    return pan


def base_move(C, seg, s_from, s_to):
    """Robot base moves along X: emulated by shifting the shelf by (s_to - s_from), arm joints frozen."""
    if not C.ok:
        return False
    n = max(1, int(math.ceil(abs(s_to - s_from) / P.STEP_MM)))
    C.segs.append(dict(seg=seg, kind="base", frm=s_from, to=s_to, i0=len(C.samples)))
    for k in range(1, n + 1):
        P.shift_env(s_from + (s_to - s_from) * k / n)
        C._rec(seg, C.q, C.r, C.z)
    return True


def stow_search(r_f, pan, z_arm=300.0):
    """Folded travel pose: links inside x -125 .. max(200, pan + 100) and the base y outline, >= 8 mm from every box."""
    xmax = max(200.0, pan + 100.0)   # folded arm may overhang the riser front (today the spine tip is at x 407)
    best = None
    for q1 in (0.0, 1.57, -1.57):
        for q2 in np.linspace(0.0, 3.5, 22):
            for q3 in np.linspace(-3.14, 0.0, 20):
                for q4 in np.linspace(-2.5, 1.2, 12):
                    q = B.q_from([q1, q2, q3, q4, 0.0])
                    pts = B.so_points_world(q, r_f, z_arm, stride=14, links=B.MOVING_LINKS)
                    A = np.vstack(list(pts.values()))
                    if A[:, 0].max() > xmax or A[:, 0].min() < -125 or A[:, 1].min() < -205 or A[:, 1].max() > 245:
                        continue
                    zt = A[:, 2].max()
                    if best is not None and zt >= best[0]:
                        continue
                    m = min(x["min_mm"] for x in B.box_clearance(q, r_f, z_arm, True, stride=6))
                    if m < 8.0:
                        continue
                    best = (float(zt), [q1, float(q2), float(q3), float(q4), 0.0], float(m), float(A[:, 0].max()))
    return best


def chain(r_f, shelf, depth, x_drop, q_stow, dock_err=0.0):
    s0 = (r_f - 339.0) + dock_err                        # shelf shift so the face sits at 420 - (339 - r_f) (+ docking error)
    zt = 350.0 if shelf == "low" else 850.0
    Z = 300.0 if shelf == "low" else 800.0
    board = "shelf board z350" if shelf == "low" else "shelf board z850"
    pan = B.PAN_X0 + r_f
    face = P.shift_env(s0)
    grasp = np.array([face + depth, B.Y0 - P.GAP_AIM, zt + B.CAN["h"] - B.CAN_GRIP_BELOW_TOP])
    pre = grasp + [0, 0, 80.0]
    C = P.Chain(f"rf{int(r_f)}_{shelf}_d{int(depth)}_x{int(x_drop)}_e{int(dock_err)}")
    qg = None
    for pref in ("pos", "neg"):
        qg = P.ik_fresh(grasp, r_f, Z, pref=pref)
        if qg is not None:
            break
    if qg is None:
        C.ok = False; C.fail = dict(seg="grasp IK", why=["no clear top-down solution"]); P.shift_env(0.0); return C
    ok, sp = P.ik_step(pre, qg, r_f, Z); qp = sp["q"]
    P.shift_env(s0 + BACK)
    C.start(q_stow, r_f, 300.0)
    if Z != 300.0:
        C.axis("IN2 lift 300->Z (stowed, undocked +40)", z=Z)
    C.joint("IN3 joint move stow->pre-grasp (undocked +40)", qp)
    base_move(C, "IN4 BASE in 40 (dock)", s0 + BACK, s0)
    C.cart("IN5 descend 80 to grasp", grasp)
    C.item = True; C.ignore = board
    C.cart("L1 lift item 80", grasp + [0, 0, 80.0])
    C.ignore = None
    base_move(C, "L2 BASE out 210 (item held)", s0, s0 + OUT)
    if Z != 300.0:
        C.axis("L3 lower lift Z->300", z=300.0)
    p_now = B.tcp_world(B.q_from(C.q), C.r, C.z)[0]
    C.cart("L4 out to y -200 (x -> drop x)", [x_drop, P.DROP_Y_OUT, p_now[2]])
    C.cart("L5 lower outboard to TCP z 339", [x_drop, P.DROP_Y_OUT, B.DROP_Z])
    C.cart("L6 slide in to y -160 (release)", [x_drop, B.DROP_Y, B.DROP_Z])
    C.item = False
    C.cart("U1 up 120 (empty)", [x_drop, B.DROP_Y, B.DROP_Z + 120.0])
    C.joint("U2 joint move to stow", q_stow)
    P.shift_env(0.0)
    return C


def main():
    out = dict(model=__doc__.strip().splitlines()[0], runs=[])
    for r_f in (149.0, 189.0):          # face 230 / 270: the base side rail is at x 200, so r_f < ~149 puts the base into the shelf
        pan = set_platform(r_f)
        st = stow_search(r_f, pan)
        row = dict(r_f=r_f, pan_x=pan, face_x=420.0 - (339.0 - r_f), riser_front_x=pan + 33.0,
                   stow=None if st is None else dict(top_z=round(st[0], 1), q=[round(x, 3) for x in st[1]], clear_mm=round(st[2], 1),
                                                    max_x=round(st[3], 1)), chains=[])
        print("r_f", r_f, "pan", pan, "stow", row["stow"], flush=True)
        if st is None:
            out["runs"].append(row); continue
        drops = [x for x in (pan + 80, pan + 100, pan + 60, pan + 40) if 120.0 <= x <= 290.0]   # release line x 120..290 (bin)
        for shelf in ("low", "high"):
            for depth in (100.0, 150.0):
                for err in (0.0, -10.0, 10.0):
                    for xd in (drops if err == 0.0 else drops[:1]):
                        C = chain(r_f, shelf, depth, xd, st[1], err)
                        S = C.summary()
                        tq = P.loaded_torques(C) if C.ok else None
                        rr = dict(name=C.name, ok=C.ok, fail=C.fail, min_link=S["min_link"], min_item=S["min_item"],
                                  min_platform_shelf=S["min_stage_shelf"],
                                  sf_025=None if tq is None else tq["static_sf_worst_0.25"],
                                  sf_005=None if tq is None else tq["static_sf_worst_0.05"])
                        row["chains"].append(rr)
                        print(" ", rr["name"], "OK" if C.ok else ("FAIL " + json.dumps(C.fail)), rr["min_link"], rr["min_item"],
                              rr["min_platform_shelf"], rr["sf_025"], flush=True)
        out["runs"].append(row)
    json.dump(out, open(os.path.join(HERE, "fixed_mount_results.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
