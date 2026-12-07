"""CONCEPT 3 (side-saddle drop deck) auxiliary checks: stow pose clearance / footprint / lidar, CG + tip (closed form on the
base_report support polygon), carrier + lift-carriage roll load from the lateral offset, travel-over-bin rule.
    PYTHONDONTWRITEBYTECODE=1 python3 side_aux.py  -> side_aux.json"""
import os, json, math
import numpy as np
import hang_model as H
B = H.B
G = 9.81
out = {}
STOW = (0.0, 0.10, 0.0, 0.96, 0.0)          # today's SO100_STOW_Q_RAD (folded)

# ---- stow (side) at r 0, z_arm 300 and r 0..339
H.set_mount("side")
rows = []
for r in (0.0, 60.0, 150.0, 339.0):
    for z in (300.0, 330.0):
        c, s = H.clearance(STOW, r, z, H.robot_boxes(r, z), H.M.bin_boxes(114.0))
        A = H.points(STOW, r, z)
        rows.append(dict(r=r, z_arm=z, clear_robot=round(c[0], 1), why=c[1], clear_bin=round(s[0], 1),
                         z_min=round(float(A[:, 2].min()), 1), z_max=round(float(A[:, 2].max()), 1),
                         x=[round(float(A[:, 0].min()), 1), round(float(A[:, 0].max()), 1)],
                         y=[round(float(A[:, 1].min()), 1), round(float(A[:, 1].max()), 1)]))
out["stow_side"] = rows
bb = H.base_box(0.0, 300.0)
out["base_box_r0_z300"] = [round(float(v), 1) for v in bb]
out["shoulder_lift_axis_z_rel_zarm"] = H.SIDE_DZ + 119.0


# ---- CG: arm mass items today (stow, deck) vs side (stow, saddle)
def arm_items(mount, r=0.0, z=300.0):
    H.set_mount(mount)
    return [(n, m, np.asarray(c, float)) for n, m, c in B.so_mass_items(B.q_from(STOW), r, z)]


today = arm_items("today"); side = arm_items("side")
H.set_mount("side")
deck_kg, saddle_kg = 0.19, 0.30
deck_c = np.array([-10.0, -110.0, 300.0 + 128.0]); saddle_c = np.array([20.0, -20.0, 300.0 + H.SIDE_DZ + 20.0])
R = json.load(open(os.path.join(H.CAD, "out", "base_report.json")))["stability_for_integrator"]
S = json.load(open(os.path.join(H.CAD, "out", "basket_feet", "stab_results.json")))["today"]   # 16.73 kg incl. 4 kg in the bin
M0 = S["mass_kg"]; C0 = np.array(S["cg_mm"], float)    # baseline; the SO-100 change is applied as a DELTA (remove today's, add side)
EDGES = [(e["edge"], np.array(e["a"], float), np.array(e["b"], float)) for e in R["edges"]]


def tip(items):
    Mt = sum(m for _, m, _ in items); c = sum(m * p for _, m, p in items) / Mt
    poly = np.array([e[1] for e in EDGES]); cen = poly.mean(axis=0); res = []
    for n, a, b in EDGES:
        t = b - a; nrm = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if (cen - a) @ nrm < 0:
            nrm = -nrm
        mg = float((c[:2] - a) @ nrm)
        res.append(dict(edge=n, margin_mm=round(mg, 1), accel_g=round(mg / c[2], 3)))
    return dict(mass=round(Mt, 2), cg=[round(float(v), 1) for v in c], edges=res)


base_items = [("robot DEFAULT_POSE", M0, C0)]
arm_today = [(n, m, p) for n, m, p in today]
arm_side = [(n, m, p) for n, m, p in side]
case_today = base_items
case_side = base_items + [(n, -m, p) for n, m, p in arm_today] + [("deck", -deck_kg, deck_c)] + arm_side + [("saddle", saddle_kg, saddle_c)]
out["tip_today_stow"] = tip(case_today)
out["tip_side_stow"] = tip(case_side)
mt = sum(m for _, m, _ in arm_today); ms = sum(m for _, m, _ in arm_side)
out["arm_cg_today"] = [round(float(v), 1) for v in sum(m * p for _, m, p in arm_today) / mt]
out["arm_cg_side"] = [round(float(v), 1) for v in sum(m * p for _, m, p in arm_side) / ms]
# push-tip rear edge (closed form, as bottom_frame tip_scaling_rear_edge): F scales with M * margin at a fixed push height
mt_ = out["tip_today_stow"]; ms_ = out["tip_side_stow"]
rt = next(e for e in mt_["edges"] if e["edge"].startswith("rear edge")); rs = next(e for e in ms_["edges"] if e["edge"].startswith("rear edge"))
out["push_tip_rear_N_scaled_from_17.7"] = round(17.7 * (ms_["mass"] * rs["margin_mm"]) / (mt_["mass"] * rt["margin_mm"]), 2)
ft = min(mt_["edges"], key=lambda e: e["margin_mm"]); fs = min(ms_["edges"], key=lambda e: e["margin_mm"])
out["weakest_edge_today"] = ft; out["weakest_edge_side"] = fs


# ---- roll (torsion about the spine axis) from the lateral offset: carrier wheels (rows 39.4 mm apart) and lift carriage (200 mm pairs)
def roll(item_kg, item_y):
    items = arm_side + [("saddle", saddle_kg, saddle_c), ("item", item_kg, np.array([0.0, item_y, 0.0]))]
    Mx = sum(m * G * (p[1] - (-110.0)) / 1000.0 for _, m, p in items) * 1.2
    return dict(Mx_Nm_x1p2=round(Mx, 2), carrier_lateral_per_wheel_N=round(abs(Mx) / 0.0394 / 2, 1),
                lift_carriage_lateral_per_wheel_N=round(abs(Mx) / 0.200 / 2, 1))


out["roll_empty"] = roll(0.0, -1.0)
out["roll_item_on_shelf_line"] = roll(0.25, -1.0)
out["roll_item_far_+Y"] = roll(0.25, 120.0)
out["roll_item_in_bin_-Y"] = roll(0.25, -175.0)
# today, for reference (pan on the spine line)
H.set_mount("today")
out["roll_today_item_bin_y-160"] = dict(Mx_Nm_x1p2=round(0.25 * G * (-160.0 + 110.0) / 1000 * 1.2, 2))
H.set_mount("side")

# ---- travel over the bin: saddle plate underside vs bin rim / tallest binned item
out["travel_over_bin"] = dict(plate_underside_rel_zarm=H.SIDE_DZ - 8.0, bin_rim=204.0, item120_top=234.0,
                              min_z_arm_plate_over_rim_10=204.0 + 10.0 - (H.SIDE_DZ - 8.0),
                              min_z_arm_over_120_items_10=234.0 + 10.0 - (H.SIDE_DZ - 8.0),
                              plate_y_band=[-68.0, round(float(bb[3]) + 5.0, 1)], bin_y=[-200.0, -30.0])
json.dump(out, open(os.path.join(H.HERE, "side_aux.json"), "w"), indent=1)
print(json.dumps(out, indent=1))
