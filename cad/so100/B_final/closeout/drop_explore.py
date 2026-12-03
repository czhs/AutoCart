import sys, os, json, math, time
BF = sys.argv[1]
sys.path.insert(0, BF); os.chdir(BF)
import numpy as np
import paths_b as P
import robot_b as B
from concurrent.futures import ProcessPoolExecutor

def chain_v(shelf, depth, x_drop, shift, off_drop, y_out, qs, z_high=800.0):
    # replicate paths_b._pick_chain with a parameterised drop leg
    orig = P._pick_chain
    def patched(shelf, depth, x_drop, z_high, shift, q_stow, pref):
        face = P.shift_env(shift)
        zt = 350.0 if shelf == "low" else 850.0
        Z = 300.0 if shelf == "low" else z_high
        board = "shelf board z350" if shelf == "low" else "shelf board z850"
        grasp = np.array([face + depth, B.Y0, zt + B.CAN["h"] - B.CAN_GRIP_BELOW_TOP])
        pre = grasp + [0, 0, 80.0]
        C = P.Chain(f"{shelf}_d{int(depth)}_x{int(x_drop)}_s{int(shift)}")
        r_g = min(339.0, 339.0 + shift)
        qg = P.ik_fresh(grasp, r_g, Z, pref=pref)
        if qg is None:
            C.ok = False; C.fail = "grasp IK"; P.shift_env(0.0); return C
        ok, sp = P.ik_step(pre, qg, r_g, Z); qp = sp["q"]
        C.start(q_stow, 0.0, 300.0); C.axis("IN1", r=P.R_MID)
        if Z != 300.0: C.axis("IN2", z=Z)
        C.joint("IN3a", qp); C.axis("IN3b", r=r_g); C.cart("IN4", grasp)
        C.item = True; C.ignore = board
        lift_to = Z + P.NOSE_TOP_REL + 20.0 + (B.CAN["h"] - B.CAN_GRIP_BELOW_TOP)
        off = grasp[0] - (B.PAN_X0 + r_g)
        if off < P.OFFSET_MIN:
            C.cart("L1a", grasp + [0, 0, 80.0]); C.ignore = None
            C.comp("L1b", r_g - (P.OFFSET_MIN - off))
            C.cart("L1c", [grasp[0], grasp[1], max(lift_to, grasp[2] + 80.0)])
        else:
            C.cart("L1", [grasp[0], grasp[1], max(lift_to, grasp[2] + 80.0)])
        C.ignore = None
        # keep the stage where it is during L2 if possible: r_c from off_drop
        r_c = float(np.clip(x_drop - B.PAN_X0 - off_drop, 0.0, 339.0))
        # L2: retract with the TCP following (item over the spine centreline) -> plain stage move as in paths_b
        C.axis("L2", r=r_c)
        if Z != 300.0: C.axis("L3", z=300.0)
        p_now = B.tcp_world(B.q_from(C.q), C.r, C.z)[0]
        C.cart("L4", [x_drop, y_out, p_now[2]])
        C.cart("L5", [x_drop, y_out, B.DROP_Z])
        C.cart("L6", [x_drop, B.DROP_Y, B.DROP_Z])
        C.item = False
        C.cart("U1", [x_drop, B.DROP_Y, B.DROP_Z + 120.0])
        C.axis("U2", r=0.0); C.joint("U3", q_stow)
        P.shift_env(0.0)
        return C
    P._pick_chain = patched
    try:
        C = P.pick_chain(shelf, depth, x_drop, z_high, shift, qs)
    finally:
        P._pick_chain = orig
    # torques on loaded samples
    tmax = {}; 
    for s in C.samples:
        if not s["seg"].startswith(("L", "IN4")) : continue
        q = B.q_from(s["q"])
        t0 = B.joint_torques(q, s["r"], s["z_arm"], 0.0)
        for m in (0.13, 0.18, 0.25, 0.30):
            t = B.joint_torques(q, s["r"], s["z_arm"], m)
            for k in ("shoulder_lift", "elbow_flex"):
                v1 = abs(t[k]); v12 = abs(t[k] + 0.2 * t0[k])
                key = f"{k}_{m}"
                cur = tmax.get(key, (0, 0, None))
                if v1 > cur[0]: tmax[key] = (round(v1, 3), round(max(v12, cur[1]), 3), s["seg"])
                elif v12 > cur[1]: tmax[key] = (cur[0], round(v12, 3), cur[2])
    S = C.summary()
    return dict(name=S["name"], ok=S["ok"], fail=S["fail"], min_link=S["min_link"], min_item=S["min_item"],
                seg_min={k: v for k, v in S["seg_min"].items() if k[0] in "LU"}, tmax=tmax, off_drop=off_drop, y_out=y_out)

def run(a):
    return chain_v(*a)

if __name__ == "__main__":
    qs = P.stow_q()
    variants = [(140.0, -260.0), (90.0, -260.0), (40.0, -260.0), (90.0, -230.0), (40.0, -230.0), (140.0, -230.0)]
    if len(sys.argv) > 2: variants = json.loads(sys.argv[2])
    cases = [(sh, d, x, s) for sh, d, x, s in [("low", 100.0, 220.0, 0.0), ("low", 100.0, 290.0, 0.0), ("low", 50.0, 150.0, 0.0)]]
    jobs = [(sh, d, x, s, od, yo, qs) for (od, yo) in variants for (sh, d, x, s) in cases]
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=int(os.environ.get("W", "6"))) as ex:
        res = list(ex.map(run, jobs))
    out = []
    for r in res:
        print(r["off_drop"], r["y_out"], r["name"], "OK" if r["ok"] else "FAIL %s" % (r["fail"],), "link", r["min_link"], "item", r["min_item"],
              "SL0.25", r["tmax"].get("shoulder_lift_0.25"), "EF0.25", r["tmax"].get("elbow_flex_0.25"), flush=True)
        out.append(r)
    json.dump(out, open(os.environ.get("OUT", "/dev/null"), "w"), indent=1, default=float)
    print("t", round(time.time() - t0))
