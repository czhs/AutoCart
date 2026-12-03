"""B_final loads revision, step 2: servo / lift / tip loads at the COLLISION-CHECKED poses of poses_cache.json (poses_b.py), with
docking shift, face at x 405, short-item grasp height and SO-100 mass x1.0 / x1.2 COMBINED. Uses the loads_b.py models unchanged
(import; no IK here, so it runs in seconds). Also: gripper hold at Protective_Torque, upward-crash tip force. Writes tol_results.json.

    PYTHONDONTWRITEBYTECODE=1 python3 -I loads_tol.py

Definitions (same as loads_b.py):
  design capability  C = 30 kg.cm x V/12 x 0.85 hot  (V = 11.0 V design, 12.0 V reference)  -> 2.29 / 2.50 N.m
  static SF          C / |tau_gravity|                   (worst of shoulder_lift, elbow_flex, wrist_flex)
  dynamic SF         C / (|tau_gravity| + J x 3 rad/s^2) (J = sum m r^2 downstream + 0.0005; scaled x1.2 in the +20 % case)
"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import loads_b as L                                     # noqa: E402  (it puts ../ first on sys.path -> cad/so100/so100_kin.py)
K = L.K
JN = ("shoulder_lift", "elbow_flex", "wrist_flex")
CAP = {"11V": 30.0 * 11.0 / 12.0 * L.KGCM * L.HOT, "12V": 30.0 * L.KGCM * L.HOT}
ITEM = 0.35


def demand(q, pl, scale):
    L.SO_MASS_SCALE = scale
    t = L.so_torques(q, pl)
    L.SO_MASS_SCALE = 1.0
    st = {j: abs(t[j]) for j in JN}
    dy = {j: st[j] + L.so_inertia_about(q, j, pl) * scale * L.ALPHA for j in JN}
    return st, dy


def sfs(q, pl, scale, cap):
    st, dy = demand(q, pl, scale)
    js = max(JN, key=lambda j: st[j]); jd = max(JN, key=lambda j: dy[j])
    return dict(static=round(cap / st[js], 2), static_joint=js, dyn=round(cap / dy[jd], 2), dyn_joint=jd,
                tau_static=round(st[js], 3), tau_dyn=round(dy[jd], 3))


def max_item(q, scale, cap, sf, dynamic):
    lo, hi = 0.0, 3.0
    for _ in range(40):
        mid = (lo + hi) / 2
        st, dy = demand(q, mid, scale)
        d = max((dy if dynamic else st).values())
        lo, hi = (mid, hi) if cap / d >= sf else (lo, mid)
    return round(lo, 3)


def robot_checks(q, r, za, pl, scale):
    cfg = L.CONFIGS["BF"]
    L.SO_MASS_SCALE = scale
    so, tcp = L.so_points(q, cfg, r, za, pl)
    L.SO_MASS_SCALE = 1.0
    fx, mv = L.stage_items(cfg, r, za)
    car = L.carriage(fx + mv + so, tcp[0])
    stab = L.stability(L.nonarm_items(za) + fx + mv + so, tcp)
    lift = L.lift(fx + mv + so)
    # upward crash: lift drives the TCP up into a board; tip when F x (inside distance of the TCP from an edge) > W x margin
    M, c = L.cg(L.nonarm_items(za) + fx + mv + so); W = M * L.G
    up = []
    P =[np.array(p) for p in L.POLY["pts"]]; ctr = np.mean(P, axis=0); n = len(P)
    for i in range(n):
        a, b = P[i], P[(i + 1) % n]
        ev = (b - a) / np.linalg.norm(b - a); nrm = np.array([ev[1], -ev[0]])
        if np.dot(ctr - a, nrm) > 0:
            nrm = -nrm
        m = float(-np.dot(c[:2] - a, nrm)); din = float(-np.dot(tcp[:2] - a, nrm))
        if din > 0:
            up.append(dict(edge=f"{L.POLY['names'][i]} - {L.POLY['names'][(i + 1) % n]}", F_up_to_tip_N=round(W * m / din, 1)))
    up_min = min(up, key=lambda x: x["F_up_to_tip_N"])
    return dict(tcp=[round(float(v), 1) for v in tcp], carriage_M_Nm=car["M_Nm"], lift_wheel_N_160=car["lift_wheel_N"],
                lift_wheel_N_200=round(car["M_Nm"] / 0.200 / 2, 1), carriage_droop_mm=car["carriage_tcp_droop_mm"],
                tip_push_weakest_N=stab["weakest_tip"]["push_N_at_tcp"], tip_edge=stab["weakest_tip"]["edge"],
                tip_push_weakest_N_cal=round(stab["weakest_tip"]["push_N_at_tcp"] / 1.07, 1), upward_crash_tip=up_min,
                lift_sf_dyn=lift["sf_dyn_0p6A_12mm_s"])


def gripper():
    lever = L.gripper_capacity()["lever_mm"] / 1000.0
    out = dict(lever_mm=round(lever * 1000, 1), cases={})
    for vname, cap in CAP.items():
        for reg, frac in (("Protective_Torque 20 % (default; sustained after the 2 s overload trip)", 0.20),
                          ("Protective_Torque 30 % (gripper only)", 0.30), ("Protective_Torque 35 % (gripper only)", 0.35),
                          ("Overload_Torque 25 % (old assumption)", 0.25), ("Max_Torque_Limit 50 % (first 2 s)", 0.50)):
            F = cap * frac / lever
            row = dict(grip_N=round(F, 1))
            for mun, mu in (("bare_PLA_mu0.35", 0.35), ("pads_mu0.64", 0.64)):
                capN = 2 * mu * F
                row[mun] = dict(m_SF2=round(capN / (2 * L.G), 3), m_SF3=round(capN / (3 * L.G), 3), SF_at_0p35=round(capN / (ITEM * L.G), 2))
            out["cases"][f"{vname} | {reg}"] = row
    return out


def main():
    C = json.load(open(os.path.join(HERE, "poses_cache.json")))
    rows = []
    for cse in C["cases"]:
        if not cse["feasible"]:
            rows.append(dict(cse, result="no collision-free pose")); continue
        q = list(cse["q"]) + [0.0]
        r, za = cse["r"], cse["z_arm"]
        _, tcp = L.so_points(q, L.CONFIGS["BF"], r, za)
        kin_err = float(np.linalg.norm(np.array(tcp) - np.array(cse["target"])))    # cross-check of the two so100_kin modules
        row = dict(shelf=cse["shelf"], depth=cse["depth"], shift=cse["shift"], face_x=cse["face_x"], grasp_dz=cse["grasp_dz"],
                   dy=cse.get("dy", 0.0), yaw_deg=cse.get("yaw_deg", 0.0),
                   r=r, z_arm=za, approach=cse["approach"], box_min_mm=cse["box_min_mm"], kin_crosscheck_mm=round(kin_err, 2),
                   joints_deg=[round(math.degrees(v), 1) for v in q[:5]])
        for scale in (1.0, 1.2):
            k = "m1.0" if scale == 1.0 else "m1.2"
            row[k] = dict(sf_11V=sfs(q, ITEM, scale, CAP["11V"]), sf_12V=sfs(q, ITEM, scale, CAP["12V"]),
                          max_item_11V_dynSF2=max_item(q, scale, CAP["11V"], 2.0, True),
                          max_item_11V_statSF3=max_item(q, scale, CAP["11V"], 3.0, False),
                          max_item_12V_dynSF2=max_item(q, scale, CAP["12V"], 2.0, True),
                          max_item_12V_statSF3=max_item(q, scale, CAP["12V"], 3.0, False))
            row[k]["robot_0p35"] = robot_checks(q, r, za, ITEM, scale)
            row[k]["robot_0p25"] = robot_checks(q, r, za, 0.25, scale)          # REV3: at the new front-row cap
            row[k]["sf_11V_0p25"] = sfs(q, 0.25, scale, CAP["11V"])
            row[k]["sf_11V_0p05"] = sfs(q, 0.05, scale, CAP["11V"])
        rows.append(row)
    R = dict(note="loads at collision-checked poses, see loads_tol.py / loads.md section 2b; REV3: + dy (lateral item offset), yaw_deg (base yaw)", capability_Nm={k: round(v, 3) for k, v in CAP.items()},
             rows=rows, gripper=gripper())
    json.dump(R, open(os.path.join(HERE, "tol_results.json"), "w"), indent=1, default=float)
    hdr = "shelf depth shift dz dy yaw | r z_arm appr | SF11 stat/dyn m1.0 | SF11 stat/dyn m1.2 | max dynSF2/statSF3 11V m1.2 | M_Nm tip_cal up_tip | kin"
    print(hdr)
    for w in rows:
        if "m1.0" not in w:
            print(w["shelf"], w["depth"], w["shift"], w["grasp_dz"], "INFEASIBLE"); continue
        a, b = w["m1.0"], w["m1.2"]
        print(f'{w["shelf"]:4s} {w["depth"]:5.0f} {w["shift"]:5.0f} {w["grasp_dz"]:3.0f} {w["dy"]:4.0f} {w["yaw_deg"]:3.0f} | {w["r"]:5.0f} {w["z_arm"]:4.0f} {str(w["approach"]):22s} | '
              f'{a["sf_11V"]["static"]:.2f}/{a["sf_11V"]["dyn"]:.2f} | {b["sf_11V"]["static"]:.2f}/{b["sf_11V"]["dyn"]:.2f} | '
              f'{b["max_item_11V_dynSF2"]:.2f}/{b["max_item_11V_statSF3"]:.2f} | {b["robot_0p35"]["carriage_M_Nm"]:.1f} '
              f'{b["robot_0p35"]["tip_push_weakest_N_cal"]:.1f} {b["robot_0p35"]["upward_crash_tip"]["F_up_to_tip_N"]:.0f} | {w["kin_crosscheck_mm"]}')
    print(json.dumps(R["gripper"], indent=1))


if __name__ == "__main__":
    main()
