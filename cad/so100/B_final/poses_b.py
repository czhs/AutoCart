"""B_final loads revision, step 1: COLLISION-CHECKED pick poses for the positioning-tolerance study (review 2026-11-22).

Uses robot_b.py (read-only import) for the IK and its box clearance (SO-100 link meshes vs shelf boards / uprights / back, stage,
mast, deck, tray; > 5 mm), with robot_b's own policy: top-down first, 15 / 30 deg tilt toward the shelf only if top-down fails,
lowest worst-joint gravity torque among the clear solutions. REV2 (review 2026-11-22): the stage-vs-shelf check is now
robot_b.stage_shelf_clear() - every fixed stage part (spine, end cap, bumper nose, pads, belt, bracket), the carrier, the whole
deck (front edge x 74 + r = 413 at r 339, not the SO-100 base front 405.8) and the SO-100 base box must clear every shelf box by
>= 10 mm. High-shelf lift candidates are 800 / 840 / 880 only (600-780 put the nose, deck or base level with the board).

Cases: shelf low / high x item depth 50 / 100 / 150 mm behind the face x docking shift s (robot parked s mm FARTHER from the
shelf than nominal; the whole shelf is moved +s in x, so s = -15 is the "face at x 405" case) x grasp height (board + 60, and
board + 35 for a short item). Writes poses_cache.json; loads_tol.py evaluates the loads from that cache in seconds.

    PYTHONDONTWRITEBYTECODE=1 python3 poses_b.py          (6 processes, ~80 min, rewrites the cache)
    PYTHONDONTWRITEBYTECODE=1 python3 poses_b.py --append (only the cases missing from poses_cache.json; keeps the rest)

The depth-100 / board+35 cases (shift 0 and +10) are the HEADLINE design case of loads.md (0.30 kg front-row cap).
"""
import os, sys, json, time, itertools, math
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SHIFTS = [-15.0, 0.0, 10.0, 20.0, 30.0, 40.0]
DEPTHS = [50.0, 100.0, 150.0]
SHELVES = {"low": (350.0, [300.0]), "high": (850.0, [800.0])}   # REV3: high lift PINNED at board top - 50 (driver rule; was 800/840/880)
R_LIST = [339.0, 325.0, 310.0, 290.0, 260.0, 220.0]
GRASP_DZ = [60.0, 35.0]
BASE_CLEAR = 10.0


def shift_env(B, s):
    face0 = B.SH["front_face_x"]
    sh = lambda b: (b[0] + s, b[1] + s) + tuple(b[2:])
    B.BOARDS = [sh(b) for b in B._BOARDS0]
    B.UPRIGHTS = [sh(b) for b in B._UPR0]
    B.BACKP = [sh(b) for b in B._BACK0]
    return face0 + s


def base_ok(B, r, z_arm, face, board_top):
    """REV2: whole stage + deck (front x pan + 33) + SO-100 base + bus lead vs every (shifted) shelf box, >= BASE_CLEAR."""
    return B.stage_shelf_clear(r, z_arm)[0] >= BASE_CLEAR


def run_case(args):
    shelf, depth, s, dz = args[:4]
    dy, yaw = (args[4], args[5]) if len(args) > 4 else (0.0, 0.0)
    import numpy as np
    import robot_b as B
    if not hasattr(B, "_BOARDS0"):
        B._BOARDS0, B._UPR0, B._BACK0 = list(B.BOARDS), list(B.UPRIGHTS), list(B.BACKP)
    face = shift_env(B, s)
    zt, zl = SHELVES[shelf]
    x0, y0 = face + depth, B.Y0 + dy                 # REV3: lateral item offset dy (+Y) from the arm centre line
    c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    x0, y0 = c * x0 - sn * y0, sn * x0 + c * y0     # REV3: base yaw error = the item rotated about the robot origin (shelf boxes
    target = (x0, y0, zt + dz)                       #       are NOT rotated: +-2 deg moves a board edge < 1.1 mm over 30 mm)
    APPR = [(0, 0, -1), (0.259, 0, -0.966), (0.5, 0, -0.866)]
    best = None
    for ap in APPR:
        for za in zl:
            rl = [r for r in R_LIST if base_ok(B, r, za, face, zt)]
            if not rl:
                continue
            P = B.solve_pose("tol", target, [ap], rl, [za])
            if not P["feasible"]:
                continue
            w = B.worst_joint(B.q_from(P["q"]), P["r"], P["z_arm"], 0.35)[1]
            if best is None or w < best[0]:
                best = (w, P)
        if best is not None:
            break                                    # robot_b policy: first approach with a clear solution
    out = dict(shelf=shelf, depth=depth, shift=s, face_x=face, grasp_dz=dz, dy=dy, yaw_deg=yaw, target=[float(v) for v in target])
    if best is None:
        out.update(feasible=False)
    else:
        P = best[1]
        out.update(feasible=True, q=P["q"], r=P["r"], z_arm=P["z_arm"], approach=P["approach"], box_min_mm=P["box_min_mm"],
                   tau_worst_static_0p35=round(best[0], 3))
    return out


def all_cases():
    cases = []
    for shelf, depth, s in itertools.product(SHELVES, DEPTHS, SHIFTS):
        cases.append((shelf, depth, s, 60.0))
    for shelf, s in itertools.product(SHELVES, (0.0, 20.0, 30.0)):
        cases.append((shelf, 150.0, s, 35.0))
    for shelf, s in itertools.product(SHELVES, (0.0, 10.0)):         # headline: 100 mm deep, short item, nominal / +10 mm docking
        cases.append((shelf, 100.0, s, 35.0))
    # REV3 (review 2026-11-22): rule edge -10, measurement-error case +20, deep-row cap 150 / +10 / short, lateral and yaw axes
    for shelf in SHELVES:
        cases += [(shelf, 100.0, -10.0, 35.0), (shelf, 100.0, 20.0, 35.0), (shelf, 150.0, 10.0, 35.0), (shelf, 150.0, -10.0, 35.0)]
        cases += [(shelf, 100.0, 10.0, 35.0, dy, 0.0) for dy in (-15.0, 15.0)]
        cases += [(shelf, 100.0, 10.0, 35.0, 0.0, yw) for yw in (-2.0, 2.0)]
    # REV3 combined stack for the 0.25 kg cap: tag-limited true docking +20 mm with +2 deg yaw / +15 mm lateral (low shelf; the
    # high shelf is the same relative pose, every pair above agrees to 0.01)
    cases += [("low", 100.0, 20.0, 35.0, 0.0, 2.0), ("low", 100.0, 20.0, 35.0, 15.0, 0.0), ("low", 150.0, 20.0, 35.0, 0.0, 2.0)]
    return [c if len(c) == 6 else tuple(c) + (0.0, 0.0) for c in cases]


def key(c):
    return (c["shelf"], c["depth"], c["shift"], c["grasp_dz"], c.get("dy", 0.0), c.get("yaw_deg", 0.0))


def main():
    cases = all_cases()
    append = "--append" in sys.argv
    old = []
    if append:
        old = json.load(open(os.path.join(HERE, "poses_cache.json")))["cases"]
        old = [c for c in old if not c.get("feasible") or c["z_arm"] in SHELVES[c["shelf"]][1]]   # REV3: drop poses off the pinned lift
        for c in old:
            c.setdefault("dy", 0.0); c.setdefault("yaw_deg", 0.0)
        have = {key(c) for c in old}
        cases = [c for c in cases if c not in have]
        print("appending", cases, flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=min(7, max(1, len(cases)))) as ex:
        res = list(ex.map(run_case, cases))
    res = old + res
    for r in res:
        print(r["shelf"], r["depth"], r["shift"], r["grasp_dz"], r.get("dy"), r.get("yaw_deg"), r.get("r"), r.get("z_arm"), r.get("approach"), r.get("tau_worst_static_0p35"), flush=True)
    json.dump(dict(note="collision-checked pick poses (robot_b box clearance + base-vs-board), see poses_b.py", runtime_s=round(time.time() - t0),
                   cases=res), open(os.path.join(HERE, "poses_cache.json"), "w"), indent=1)
    print("written poses_cache.json", round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
