"""CONCEPT 2: stow pose, lidar plane, footprint and stability delta for the inverted / dropped SO-100 (box model).
Stow candidates = the verified upright stow STOW_Q (same joint angles -> same self-clearance, the arm only hangs the other way) at
pan 0 / +-90 deg; for each the lowest z_arm at which every moving link is >= 10 mm from every robot box and the bin (rim 204),
inside the base plan outline x -125..200 / y -205..245, and above the lidar plane z 185 (+10).
Stability: base_report.json POSE_STOW items with the arm block replaced by today's SO-100 (+deck) at z_arm 300 (reference) or the
concept arm (+hanger) at its stow z_arm; stage + lift carriage move with z_arm. Edge margins -> tip accel; push-tip at a TCP height.
    PYTHONDONTWRITEBYTECODE=1 python3 stow_stab.py
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import armodel as M
B = M.B
import arm_so100 as A

R = json.load(open(os.path.join(M.CAD, "out", "base_report.json")))["stability_for_integrator"]
EDGES = [(e["edge"], np.array(e["a"], float), np.array(e["b"], float)) for e in R["edges"]]
LIDAR_Z = 185.0


def stow_search(mtok, pans=(0.0, 1.5708, -1.5708), r=0.0):
    import reach
    M.set_mount(**reach.parse_mount(mtok))
    out = []
    for pan in pans:
        q = [pan] + list(A.STOW_Q[1:5])
        best = None
        for z in np.arange(300.0, 700.1, 5.0):
            P = B.so_points_world(B.q_from(q), r, z, stride=3, links=B.MOVING_LINKS)
            Al = np.vstack(list(P.values()))
            c = M.clearance(q, r, z, M.robot_boxes(r, z) + M.bin_boxes(114.0, 90.0))
            inside = Al[:, 0].min() >= -125 and Al[:, 0].max() <= 200 and Al[:, 1].min() >= -205 and Al[:, 1].max() <= 245
            low = float(Al[:, 2].min())
            if c[0] >= 10.0 and low >= LIDAR_Z + 10.0:
                best = dict(pan_deg=round(math.degrees(pan)), z_arm=float(z), clear=[round(c[0], 1), c[1]], lowest_z=round(low, 1),
                            x=[round(float(Al[:, 0].min()), 1), round(float(Al[:, 0].max()), 1)],
                            y=[round(float(Al[:, 1].min()), 1), round(float(Al[:, 1].max()), 1)], inside_footprint=bool(inside),
                            top_z=round(float(max(Al[:, 2].max(), M.so_base_box(r, z)[5])), 1))
                break
        out.append(best or dict(pan_deg=round(math.degrees(pan)), z_arm=None))
    return out


def so_items(q, r, z, extra_kg, extra_c):
    it = [(m, np.asarray(c, float)) for _, m, c in B.so_mass_items(B.q_from(q), r, z)]
    it.append((extra_kg, np.asarray(extra_c, float)))
    return it


def stab(items):
    Mt = sum(m for m, _ in items); c = sum(m * p for m, p in items) / Mt
    poly = np.array([e[1] for e in EDGES]); cen = poly.mean(axis=0); rows = []
    for n, a, b in EDGES:
        t = b - a; nrm = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if (cen - a) @ nrm < 0:
            nrm = -nrm
        m = float((c[:2] - a) @ nrm)
        rows.append(dict(edge=n, margin_mm=round(m, 1), accel_g=round(m / c[2], 3)))
    w = min(rows, key=lambda r: r["accel_g"])
    return dict(mass=round(Mt, 3), cg=[round(float(v), 1) for v in c], weakest=w, rows=rows)


def robot_items(arm_items, z_arm, base_z_arm=300.0):
    """POSE_STOW non-arm items (base, mast, NEMA, head) + lift carriage + stage (moves with z_arm) + given arm items."""
    P = R["by_pose"]["POSE_STOW"]["items"]
    it = []
    for i in P:
        n = i["name"]
        if n.startswith("arm") or n.startswith("payload"):
            continue
        c = np.array(i["cg"], float)
        if n.startswith("lift carriage"):
            c[2] = z_arm + 50.0
        it.append((i["kg"], c))
    # stage (spine, belt, NEMA, carrier...) from robot_b at r 0, minus the deck (counted with the arm mount)
    for n, m, c, mv in B.stage_mass_items(0.0, z_arm):
        if n.endswith("so100_deck"):
            continue
        it.append((m, np.asarray(c, float)))
    return it + arm_items


if __name__ == "__main__":
    res = {}
    for mt in ("up", "inv", "drop250y-75"):
        res[mt] = stow_search(mt) if mt != "up" else stow_search(mt, pans=(0.0,))
        print(mt, json.dumps(res[mt]), flush=True)
    # stability: reference (upright, z_arm 300, deck 0.19 kg) vs inverted at its best stow
    M.set_mount("up")
    q0 = list(A.STOW_Q[:5])
    ref = robot_items(so_items(q0, 0.0, 300.0, 0.19, (-10.0, -110.0, 428.0)), 300.0)
    out = dict(stow=res, ref=stab(ref))
    for mt in ("inv",):
        s = [v for v in res[mt] if v.get("z_arm")]
        s = min(s, key=lambda v: v["z_arm"])
        M.set_mount("inv")
        q = [math.radians(s["pan_deg"])] + list(A.STOW_Q[1:5])
        hanger_c = (M.pan_xy(0.0)[0] - 22.0, -110.0, s["z_arm"] + 70.0)
        it = robot_items(so_items(q, 0.0, s["z_arm"], 0.26, hanger_c), s["z_arm"])
        out[mt] = dict(stow=s, stab=stab(it))
        M.set_mount("up")
    # high-reach push tip (closed form, rear edge): F = M g margin / z_push
    for k in ("ref", "inv"):
        st = out[k] if k == "ref" else out[k]["stab"]
        rear = next(r for r in st["rows"] if r["edge"].startswith("rear"))
        st["push_tip_N_at_z"] = {str(z): round(st["mass"] * 9.81 * rear["margin_mm"] / z, 1) for z in (880.0, 950.0, 975.0)}
    json.dump(out, open(os.path.join(HERE, "stow_stab_results.json"), "w"), indent=1, default=float)
    print(json.dumps({k: (v if k == "stow" else v) for k, v in out.items() if k != "stow"}, default=float)[:3000])
