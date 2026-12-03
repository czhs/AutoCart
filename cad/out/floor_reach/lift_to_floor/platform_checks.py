"""Concept 1: closed-form platform checks (no IK): stroke / z windows, lift screw length + whip, lift umbilical rolling loop,
lidar clear arc (stow + low pick), stow CG change, push-tip scaling, stage drag-chain length.  Box / closed-form only.
    PYTHONDONTWRITEBYTECODE=1 python3 platform_checks.py -> platform_checks.json"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c1model as M
B = M.B
out = {}

# ---------------------------------------------------------------- z windows (base bottom = z_ref + 132)
for v, cfg in M.VARIANTS.items():
    lo, hi = cfg["z_arm"][0] - cfg["drop"], cfg["z_arm"][1] - cfg["drop"]
    out[f"window_{v}"] = dict(drop_mm=cfg["drop"], z_arm=cfg["z_arm"], z_ref=(max(lo, M.ZREF_MIN), hi),
                              base_bottom=(max(lo, M.ZREF_MIN) + 132.0, hi + 132.0),
                              today=dict(z_arm=(300.0, 960.0), base_bottom=(432.0, 1092.0)))

# ---------------------------------------------------------------- lift screw (TR8x8: 4-start, pitch 2 -> minor dia ~5.8-6.2 mm)
E, RHO = 193e9, 7900.0
def crit_rpm(L_mm, lam2, d_mm=5.8):
    d = d_mm / 1000.0; I = math.pi * d ** 4 / 64; A = math.pi * d ** 2 / 4; L = L_mm / 1000.0
    return lam2 / (2 * math.pi * L ** 2) * math.sqrt(E * I / (RHO * A)) * 60.0
run_rpm = 48.0 / 8.0 * 60.0
out["lift_screw"] = dict(
    run_rpm=run_rpm, whip_test_max_rpm=400,
    today=dict(screw_z=(288.0, 1067.6), length=779.6, drive="NEMA17 at the foot via 5->8 flexible coupler; top 2x 608 axially locked",
               span_mm=1040 - 274, fixed_pinned_rpm=round(crit_rpm(1040 - 274, 15.42)), fixed_free_rpm=round(crit_rpm(1040 - 274, 3.516))),
    C1a=dict(change="none (same z_arm 300..960, motor stays at the foot)"),
    C1b=dict(screw_z=(255.0, 1105.0), length=850.0, buy="1x TR8x8 1000 mm + matching brass nut is NOT needed (same nut); cut to 850",
             drive="NEMA17 moved to the mast top, coupler on the screw top above lift_top_cap; motor body z ~1100-1150 -> the head "
                   "(base z 1110, envelope r 130 around (-165, -85); screw at (-148, -159) is 76 mm from the head axis) must rise ~70 mm "
                   "on a printed spacer, or a GT2 belt offset drive is needed",
             span_free_mm=1040 - 255, fixed_free_rpm=round(crit_rpm(1040 - 255, 3.516)),
             fixed_pinned_rpm_with_bottom_bushing=round(crit_rpm(1040 - 255, 15.42)),
             note="free bottom end (fixed-free) is at/below the 360 rpm run speed -> a bottom steady bushing (printed sleeve or 608 on the "
                  "foot cheek) is REQUIRED; with it the first whip mode is ~4x run speed"))

# ---------------------------------------------------------------- lift umbilical (mast.loop_geometry: rolling loops, RIB_ZF 690, RIB_LP 420, tab dz 38)
def umb(z_arm):
    z_tab = z_arm + 38.0; zb = (690.0 + z_tab - 420.0) / 2.0
    return dict(z_arm=z_arm, moving_straight_run=round(z_tab - zb, 1), fixed_run=round(690.0 - zb, 1), bend_bottom_z=round(zb - 32 - 3, 1))
out["lift_umbilical"] = dict(rule="rolling loop: constant length by construction while the moving straight run >= 0 (z_arm >= 232)",
                             C1a=[umb(300.0), umb(960.0)], C1b=[umb(240.0), umb(960.0)],
                             verdict_C1b="OK but only 4 mm of moving run at z_arm 240; lower RIB_ZF 690 -> 670 (ribbon bracket) for 14 mm")

# ---------------------------------------------------------------- lidar arc (base.py / basket_feet lidar.py method)
L = (0.0, 234.0)
def arc(rect):
    (xa, xb), (ya, yb) = rect
    a = [math.degrees(math.atan2(y - L[1], x - L[0])) for x in (xa, xb) for y in (ya, yb)]
    return min(a), max(a)
def clear_deg(rects):
    m = []
    for a, b in sorted(arc(r) for r in rects):
        if m and a <= m[-1][1]:
            m[-1][1] = max(m[-1][1], b)
        else:
            m.append([a, b])
    return round(360 - sum(b - a for a, b in m), 1), [[round(a, 1), round(b, 1)] for a, b in m]
MAST = ((-215.0, -125.0), (-190.0, -60.0))
def crossing(boxes, z=185.0):
    return [((b[0], b[1]), (b[2], b[3])) for n, b in boxes if b[4] <= z <= b[5] and not n.startswith(("base frame", "laptop", "electronics", "lidar", "mast", "head", "floor"))]
li = {}
li["today_bin_uncut"] = clear_deg([((82.0, 328.0), (-206.0, -27.0)), MAST])[0]
for nm, (r, zr) in dict(stow_zref150=(0.0, 150.0), low_pick_zref120_r339=(339.0, 120.0), low_pick_zref120_r200=(200.0, 120.0)).items():
    bx = M.stage_boxes(r, zr) + M.fixed_boxes(zr) + M.bin_boxes()
    cr = crossing(bx)
    li[nm] = dict(clear_deg=clear_deg(cr + [MAST])[0], blockers=[n for n, b in bx if b[4] <= 185.0 <= b[5] and not n.startswith(("base frame", "laptop", "electronics", "lidar", "mast", "head"))])
out["lidar"] = li

# ---------------------------------------------------------------- stow: lowest stage / arm point and CG change
q_st = list(M.spec.SO100_STOW_Q_RAD[:5])
def lowest(zr):
    st = min(b[4] for n, b in M.stage_boxes(0.0, zr))
    P = np.vstack(list(B.so_points_world(B.q_from(q_st), 0.0, zr, stride=3, links=B.MOVING_LINKS).values()))
    return round(st, 1), round(float(P[:, 2].min()), 1)
moving = [(n, m, c) for n, m, c, mv in B.stage_mass_items(0.0, 0.0)]
so = B.so_mass_items(B.q_from(q_st), 0.0, 0.0, 0.0)
m_stage = sum(m for _, m, _ in moving); m_so = sum(i[1] for i in so)
m_car = B.CARR_KG
M_TOT = 12.729; CGZ = 330.5            # base_report DEFAULT_POSE robot (stow-like), mass + CG height
stow = {}
for v, zr_st, za_st in (("today", 300.0, 300.0), ("C1a", 150.0, 330.0), ("C1b", 150.0, 270.0)):
    stow[v] = dict(z_ref=zr_st, z_arm=za_st, lowest_stage_part_z=lowest(zr_st)[0], lowest_arm_z=lowest(zr_st)[1])
for v in ("C1a", "C1b"):
    dz_stage = stow[v]["z_ref"] - 300.0; dz_car = stow[v]["z_arm"] - 300.0
    dcg = ((m_stage + m_so) * dz_stage + m_car * dz_car) / M_TOT
    stow[v]["robot_cg_z_change_mm"] = round(dcg, 1); stow[v]["robot_cg_z_mm"] = round(CGZ + dcg, 1)
stow["masses_kg"] = dict(stage=round(m_stage, 3), so100=round(m_so, 3), carriage=round(m_car, 3))
out["stow"] = stow

# ---------------------------------------------------------------- push-tip (closed form, mass/xy scaling of the 17.7 N rear-edge value)
# + new hanger bracket (C1a ~0.20 kg printed PETG / C1b ~0.08 kg) at (-110, -105); stage bracket today ~ same as C1b root; bin walls
# cut: -0.05 kg at (205, -115).  Rear edge = corner casters y -170, CG y -40.9 (base_report), margin 129.1 mm.
def tipF(dm_list):
    W0, d0 = M_TOT, 129.1; num = W0 * d0; W = W0
    for dm, y in dm_list:
        num += dm * (y - (-170.0)); W += dm
    return round(17.7 * num / (W0 * d0), 2)
out["push_tip"] = dict(today_N=17.7, C1a_N=tipF([(0.20, -105.0), (-0.05, -115.0)]), C1b_N=tipF([(0.08, -105.0), (-0.05, -115.0), (0.05, -159.0)]),
                       note="horizontal push at the same TCP height / xy (high-board pose) -> F scales with W*d only; CG height does not enter")

# ---------------------------------------------------------------- stage drag chain
travel = 339.0
for R_b in (18.0, 28.0):
    out.setdefault("drag_chain", {})[f"R{int(R_b)}"] = dict(chain_len_mm=round(travel / 2 + math.pi * R_b + 40.0),
                                                            u_height_mm=round(2 * R_b + 15.0), cable_extra_mm=round(travel / 2 + math.pi * R_b + 80.0))
out["static_cable_extra_mm"] = dict(C1a=180.0 + 40.0, C1b=120.0 + 40.0, what="J12S 12 V lead + arm USB + wrist USB from the carriage panel down the hanger")

json.dump(out, open(os.path.join(HERE, "platform_checks.json"), "w"), indent=1, default=float)
print(json.dumps(out, indent=1, default=float))
