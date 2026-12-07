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
import os, sys, json, time, itertools
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SHIFTS = [-15.0, 0.0, 10.0, 20.0, 30.0, 40.0]
DEPTHS = [50.0, 100.0, 150.0]
SHELVES = {"low": (350.0, [300.0]), "high": (850.0, [800.0, 840.0, 880.0])}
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
    shelf, depth, s, dz = args
    import numpy as np
    import robot_b as B
    if not hasattr(B, "_BOARDS0"):
        B._BOARDS0, B._UPR0, B._BACK0 = list(B.BOARDS), list(B.UPRIGHTS), list(B.BACKP)
    face = shift_env(B, s)
    zt, zl = SHELVES[shelf]
    target = (face + depth, B.Y0, zt + dz)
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
    out = dict(shelf=shelf, depth=depth, shift=s, face_x=face, grasp_dz=dz, target=list(target))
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
    return cases


def main():
    cases = all_cases()
    append = "--append" in sys.argv
    old = []
    if append:
        old = json.load(open(os.path.join(HERE, "poses_cache.json")))["cases"]
        have = {(c["shelf"], c["depth"], c["shift"], c["grasp_dz"]) for c in old}
        cases = [c for c in cases if c not in have]
        print("appending", cases, flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=min(6, max(1, len(cases)))) as ex:
        res = list(ex.map(run_case, cases))
    res = old + res
    for r in res:
        print(r["shelf"], r["depth"], r["shift"], r["grasp_dz"], r.get("r"), r.get("z_arm"), r.get("approach"), r.get("tau_worst_static_0p35"), flush=True)
    json.dump(dict(note="collision-checked pick poses (robot_b box clearance + base-vs-board), see poses_b.py", runtime_s=round(time.time() - t0),
                   cases=res), open(os.path.join(HERE, "poses_cache.json"), "w"), indent=1)
    print("written poses_cache.json", round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
