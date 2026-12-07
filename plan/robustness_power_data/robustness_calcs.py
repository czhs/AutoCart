#!/usr/bin/env python3
"""Independent hand calcs for the robustness audit (plan/robustness_power.md). SI units unless noted.
Every input is either from cad/out/*_report.json / integration_report.md (cited) or marked ESTIMATE.
Writes robustness_calcs.json next to this file."""
import json, math, os

g = 9.81
R = {}

# ---------------- material / hardware allowables (ESTIMATES, conservative) ----------------
PETG_INLAYER, PETG_XLAYER = 45e6, 20e6          # Pa, tensile in-layer / across layers
TNUT_SLIP, TNUT_PULL = 500.0, 1000.0             # N, M5 drop-in T-nut in 20-series slot: slip along slot @4 N*m, pull-out
NEMA17_AXIAL_ALLOW = 15.0                        # N, typical 17HS datasheet "max axial force" (MT-1704 datasheet not found)
STEEL_SHAFT_YIELD = 600e6                        # Pa, FIT0185 output shaft (hardened carbon steel, ESTIMATE)

# ---------------- 1. contact loads (integration_report rev3, section 5/6) ----------------
m_robot, m_pay = 11.167, 0.5
W = (m_robot + m_pay) * g
def three_point(cg_x, cg_y, Wt):
    # L wheel (-190,0), R wheel (190,0), rear caster (0,-160) (inward trail, worst); mm
    yC = -160.0
    Fc = Wt * (cg_y / yC)                     # moment about the axle line (y=0)
    Fw = Wt - Fc
    FR = (Fw * 0.5) + (Wt * cg_x - Fc * 0.0) / (2 * 190.0) * 1.0
    FL = Fw - FR
    return dict(L=FL, R=FR, caster=Fc)
loads = {k: three_point(x, y, W) for k, (x, y) in {"stow+0.5": (-16.5, -34.8), "high_reach+0.5": (14.9, -34.9)}.items()}
R["contact_loads_N"] = {k: {kk: round(vv, 1) for kk, vv in v.items()} for k, v in loads.items()}
Fw_max = max(max(v["L"], v["R"]) for v in loads.values())
Fc_max = max(v["caster"] for v in loads.values())
R["contact_loads_N"]["max_wheel_static"] = round(Fw_max, 1)
R["contact_loads_N"]["max_caster_static"] = round(Fc_max, 1)

# ---------------- 2. drive output shaft bending (FIT0185 6 mm D-shaft, wheel plane 25 mm from the gearbox face) -----
d = 6e-3; Zd = math.pi * d ** 3 / 32 * 0.85       # D-flat ~15 % section loss
for nm, Fz in (("static", Fw_max), ("3g_bump", 3 * Fw_max)):
    M = Fz * 0.025
    s = M / Zd
    R.setdefault("drive_shaft", {})[nm] = dict(F_N=round(Fz, 1), M_Nm=round(M, 2), sigma_MPa=round(s / 1e6, 1), SF_yield=round(STEEL_SHAFT_YIELD / s, 1))

# ---------------- 3. lift: downward pinch / over-drive -> motor shaft axial (decision_lift R10) ----------------------
lead, eta_crash = 0.002, 0.42                     # screw efficiency at mu 0.12 (mast_report friction table)
T_motor_stall = {"0.40A": 0.40 * 0.40 / 1.68 * 1.0, "0.55A": 0.40 * 0.55 / 1.68, "0.80A": 0.40 * 0.80 / 1.68}
lift = {}
for k, T in T_motor_stall.items():
    F_now = T * 2 * math.pi * eta_crash / lead     # thrust at stall, all of it into coupler + motor shaft (current design)
    # FIX: bottom thrust collar on a plain M8 steel washer under the lift_foot bridge (mean friction radius 5.5 mm)
    caps = {}
    for mu in (0.15, 0.3):
        k_screw = lead / (2 * math.pi * eta_crash)      # N*m per N of thrust
        k_collar = mu * 0.0055
        caps[f"mu{mu}"] = round(T / (k_screw + k_collar), 1)
    lift[k] = dict(stall_thrust_N=round(F_now, 0), motor_axial_SF_now=round(NEMA17_AXIAL_ALLOW / F_now, 2),
                   thrust_cap_with_friction_collar_N=caps)
R["lift_downward_stall"] = lift
# helical coupler axial (D19 L25 Al): rated axial offset ~ +-0.2..0.3 mm, axial stiffness ~ 50-150 N/mm (ESTIMATE)
R["lift_coupler_stretch_mm_at_200N"] = [round(200 / 150, 1), round(200 / 50, 1)]

# ---------------- 4. lead screw whip / buckling (Tr8x2 root 5.5, stainless E 193 GPa) ----------------
E, dr, rho = 193e9, 5.5e-3, 7900
I = math.pi * dr ** 4 / 64; A = math.pi * dr ** 2 / 4
for span in (0.773, 0.788):
    w1 = (math.pi / span) ** 2 * math.sqrt(E * I / (rho * A))
    R.setdefault("screw_whip", {})[f"span_{int(span*1000)}"] = dict(n_crit_rpm=round(w1 * 60 / (2 * math.pi)), ratio_12mm_s=round(360 / (w1 * 60 / 2 / math.pi), 2), ratio_20mm_s=round(600 / (w1 * 60 / 2 / math.pi), 2))
    R.setdefault("screw_euler_pinned_N", {})[f"span_{int(span*1000)}"] = round(math.pi ** 2 * E * I / span ** 2, 0)

# ---------------- 5. mast foot, arm moment about Y (mast_report: 8.17 N*m at the foot) ----------------
M_foot = 8.17
lever_tie = 0.056            # foot_tie_mx mast bolts (x -185 face) to the foot_cheek_px compression foot (x ~-129.5)
lever_angle = 0.010          # angle rail-top bolt (x -165) to the rail edge (x -155): the angles' only lever about Y
F_tie = M_foot / lever_tie
R["mast_foot_about_Y"] = dict(
    M_static_Nm=M_foot, M_3g_Nm=round(3 * M_foot, 1),
    tie_tension_static_N=round(F_tie, 0), tie_tension_3g_N=round(3 * F_tie, 0),
    tie_capacity_N=2 * TNUT_SLIP, SF_static=round(2 * TNUT_SLIP / F_tie, 1), SF_3g=round(2 * TNUT_SLIP / (3 * F_tie), 1),
    SF_3g_with_4_bolts=round(4 * TNUT_SLIP / (3 * F_tie), 1),
    angle_railtop_bolt_if_alone_N=round(M_foot / (2 * lever_angle), 0))

# ---------------- 6. arm <-> carriage joint (integration: mismatch M3 captive vs arm's M5 into metal) ----------------
pull_M3_PETG = 450.0         # mast_report estimate per captive M3 nut
cases = {"normal_7.5Nm": 7.5, "3g_bump_22.5Nm": 22.5, "lift_crash_23Nm (arm_report)": 23.0}
arm_joint = {}
for nm, M in cases.items():
    # 40 (Y) x 60 (Z) pattern, top pair in tension, lever ~ 60 mm (pivot at the bottom edge ~ bolt line - 0)
    F_M3 = M / 0.060 / 2
    F_M5_120 = M / 0.120 / 2
    arm_joint[nm] = dict(M3_40x60_tension_N=round(F_M3, 0), SF_M3_captive=round(pull_M3_PETG / F_M3, 1),
                         M5_40x120_tension_N=round(F_M5_120, 0), SF_M5_nut_in_PETG=round(1200 / F_M5_120, 1))
R["arm_carriage_joint"] = arm_joint

# ---------------- 7. crash-into-hard-stop energy per axis ----------------
J_rotor = 54e-7              # kg m^2, NEMA17 40 mm (~54 g cm^2, ESTIMATE)
crash = {}
v = 0.39; crash["drive_wall_0.39m_s"] = dict(KE_J=round(0.5 * (m_robot + m_pay) * v ** 2, 2), stop="lidar-stand foam 10 mm + L-foot (base: SF 7.4)", F_peak_N=181)
for sp in (12, 20):
    w = sp / 2.0 * 2 * math.pi
    crash[f"lift_top_{sp}mm_s"] = dict(KE_rotor_mJ=round(0.5 * J_rotor * w ** 2 * 1e3, 1), KE_carriage_mJ=round(0.5 * 2.0 * (sp / 1000) ** 2 * 1e3, 2),
                                       F_stall_N="170-200 (current-limited; sim 175)", stop="coaxial EVA pad inside lift_top_block (SF 9-67)")
w_arm = 0.1 / 0.006366
crash["arm_out_in_100mm_s"] = dict(KE_rotor_mJ=round(0.5 * J_rotor * w_arm ** 2 * 1e3, 2), KE_stage_mJ=round(0.5 * 0.65 * 0.1 ** 2 * 1e3, 1),
                                   F_cap_N="8-10 (Vref), sim 10.3; mis-set Vref 63", stop="TPU pads rated 210 N (SF 3.3 at 63 N)")
crash["gripper_closed_open_stop"] = dict(F_N=60, stop="printed tab, SF 16 (arm_report)")
crash["head_pan"] = dict(note="no mechanical stop; servo pot limit; shove = the governing case (SF 0.44, head_report)")
R["hard_stop_crash"] = crash

# ---------------- 8. V-wheel loads (creep guideline 30 N) ----------------
R["v_wheels"] = dict(lift_carriage_N=25.4, lift_SF_vs_30N=round(30 / 25.4, 2), arm_front_top_N=22.1, arm_SF_vs_30N=round(30 / 22.1, 2),
                     bearing_static_SF=">13 (625ZZ C0 ~340 N per wheel)")

# ---------------- 9. e-stop slap: horizontal push at z 1.082 m that starts tipping (integration push table) ----------
# integration: STOW push @ TCP (z 0.30 m) to tip, weakest -Y 38.0 N -> moment 11.4 N*m
for nm, F_tcp, z_tcp in (("stow_minus_Y", 38.0, 0.300), ("stow_minus_X", 45.2, 0.300)):
    R.setdefault("estop_slap_tip_force_N", {})[nm] = round(F_tcp * z_tcp / 1.082, 1)

# ---------------- 10. caster over a 13 mm threshold (50 mm wheel) ----------------
r_c, h = 25.0, 13.0
th = math.acos((r_c - h) / r_c)
R["caster_threshold"] = dict(contact_angle_deg=round(math.degrees(th), 1), push_to_climb_over_weight=round(math.tan(th), 2),
                             F_push_N=round(math.tan(th) * Fc_max, 1), caster_rating_N="~200-300 per 2-in rubber caster (ESTIMATE)",
                             SF_static=round(200 / Fc_max, 1), SF_3g=round(200 / (3 * Fc_max), 1))

# ---------------- 11. head servo output under a shove (head_report) ----------------
R["head_servo_shove"] = dict(M_50N_at_cam_centre_Nm=2.29, M_50N_at_cam_top_Nm=4.23, servo_radial_moment_allow_Nm="1.0 (GUESS)", SF=0.44)
# rev2 (guide): 1.0 mm nominal gap, rim rides on 4 raised pads at r 35 (not a full ring). Worst tilt direction lands
# between two pads: effective radius r*cos(45 deg).
r_pad, gap = 0.035, 1.0e-3
R["head_catch_pads_rev2"] = {f"{n}_pads": dict(r_eff_mm=round(r_pad * math.cos(math.pi / n) * 1e3, 1),
                              land_angle_deg_best=round(math.degrees(math.atan(gap / r_pad)), 2),
                              land_angle_deg_worst=round(math.degrees(math.atan(gap / (r_pad * math.cos(math.pi / n)))), 2),
                              pad_load_worst_N=round(4.23 / (r_pad * math.cos(math.pi / n)), 0)) for n in (3, 4)}

# ---------------- 12. regen into an open BMS (full pack): can the bus pump? ----------------
F_dec = (m_robot + m_pay) * 0.4
P_regen = F_dec * 0.39 * 0.7       # 70 % generator path
P_standing = 0.17 * 14.4 + 0.02 * 14.4 + 0.05 * 14.4 + 0.2 * 5 / 0.88
R["regen_vs_standing_load_W"] = dict(regen_W=round(P_regen, 2), standing_W=round(P_standing, 2), pumps=P_regen > P_standing)

# ======================= rev2 additions (guide review 2026-11-22) =======================
# 13. stepper torque convention. TMC2209 current is set as RMS. A holding-torque rating is measured with BOTH phases at
# rated DC current; microstepping at I_rms gives the same vector magnitude, so T = T_hold * I_rms / I_rated ("rms").
# The mast report used T_hold * I_rms * sqrt(2) / I_rated ("peak": 0.19 N*m at 0.55 A). T_hold 0.40 is itself an ESTIMATE.
# -> bracket: use "rms" for lift-capability SF (pessimistic) and "peak" + eta 0.50 for crash / pinch loads (pessimistic).
T_hold, I_rated = 0.40, 1.68
conv = {}
for I in (0.40, 0.55, 0.80):
    Tr, Tp = T_hold * I / I_rated, T_hold * I * math.sqrt(2) / I_rated
    conv[f"{I:.2f}A"] = dict(T_rms_Nm=round(Tr, 3), T_peak_Nm=round(Tp, 3),
                             thrust_N={f"eta{e}": [round(Tr * 2 * math.pi * e / lead), round(Tp * 2 * math.pi * e / lead)] for e in (0.30, 0.42, 0.50)})
R["stepper_convention_bracket"] = conv
F_design = 300.0   # N: worst of the bracket at the expected T2 current (0.55 A, peak convention, eta 0.50 = 291 N)
R["lift_design_thrust_N"] = F_design

# 14. CR-M1 rev2: coupler top face = thrust collar, bearing on a 3 mm Al plate on 4 M3 F-F 30 mm standoffs on the
# motor's own 4 holes (31 mm square). Load path collar->plate->standoffs->M3 into motor endbell->motor face->shelf->tower->2 M5.
AL_6063_YIELD, AL_6061_YIELD = 145e6, 240e6
b_net, t_pl, span = 0.042 - 0.009, 0.003, 0.031
M_pl = F_design * span / 4                        # simply supported beam, point load (conservative vs plate action)
s_pl = M_pl / (b_net * t_pl ** 2 / 6)
shelf_Z = 0.0475 * 0.008 ** 2 / 6                 # mast_report: shelf 8 x 47.5 mm, 23 mm motor axis -> tower
s_shelf = F_design * 0.023 / shelf_Z
k_coupler = (50e3, 150e3)                         # N/m helical coupler axial stiffness ESTIMATE
R["CR_M1_rev2"] = dict(
    plate_sigma_MPa=round(s_pl / 1e6, 1), plate_SF_6063=round(AL_6063_YIELD / s_pl, 1), plate_SF_6061=round(AL_6061_YIELD / s_pl, 1),
    standoff_M3_brass_strip_per_N="~1500 N each, 4 in parallel", standoff_SF=round(4 * 1500 / F_design, 0),
    motor_endbell_M3_pullout_SF=round(4 * 2000 / F_design, 0),
    coupler_setscrews_in_thread_groove_SF=round(2 * 900 / F_design, 1),
    shelf_bending_MPa_inlayer=round(s_shelf / 1e6, 1), shelf_SF=round(PETG_INLAYER / s_shelf, 1),
    lift_foot_2xM5_slip_SF=round(2 * TNUT_SLIP / F_design, 1),
    motor_shaft_axial_N_at_gap={f"{g_mm}mm": [round(k_coupler[0] * g_mm / 1e3, 0), round(k_coupler[1] * g_mm / 1e3, 0)] for g_mm in (0.1, 0.3, 0.5)},
    note="gap 0.1 mm (one sheet of printer paper) keeps the helix preload on the motor shaft at 5-15 N, inside the 15 N guess; 0.3-0.5 mm would allow 15-75 N")

# 15. CR-M2 rev2: 4x M5 on 40 x 120 with two 20 x 3 x 140 Al backing strips (cut from the 25x25x3 angle leg)
for nm, M in cases.items():
    F = M / 0.120 / 2
    arm_joint[nm]["M5_strip_backed_tension_N"] = round(F, 0)
    arm_joint[nm]["SF_M5_strip_backed"] = round(1200 / F, 1)   # limited by the PETG flange under 15 mm fender washers ~1.2 kN
R["arm_carriage_joint"] = arm_joint

# 16. arm step loss on sills (sim): f_avail 6.1 N at hold 0.18 A (TMC standstill reduction, PDN_UART = GND)
R["arm_sill_step_loss"] = dict(sim_SF={"threshold_13mm": 1.32, "threshold_13mm_fast": 1.38, "threshold_13mm_yaw15": 1.00,
                                       "threshold_13mm_yaw30": 1.47, "threshold_13mm_13kg": 1.14},
                               f_hold_N=6.1, f_run_cap_N=8.0,
                               SF_if_full_current_hold="x1.3 (8/6.1): still < 3 -> detect and recover (re-home), not prevent")

# 17. runtime realism (EP1210 10 Ah, 8.5 Ah planned)
Ah = 8.5
R["runtime_h"] = {"sim_demo_mix_0.51A_upper_bound": round(Ah / 0.51, 1), "sim_x2_for_rolling_gearbox_losses_1.0A": round(Ah / 1.0, 1),
                  "elec_typical_1.9A": round(Ah / 1.9, 1), "plan": "4-10 h robot; session limited by the laptop 1.5-2.5 h"}

json.dump(R, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "robustness_calcs.json"), "w"), indent=1)
print(json.dumps(R, indent=1))
