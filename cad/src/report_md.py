"""Markdown writer for out/integration_report_final.md (called by `python3 src/assembly.py report`).
Numbers come from out/integration_data/*.json (stages checks / lift / pan / export / web / robot + validation.json from
gpu-4090); the SUMMARY / FINDINGS / CHANGE_REQUESTS / QUESTIONS text below is written by the integrator after reviewing a run."""
import os
import shutil
import spec
from common import OUT

POSE_ORDER = ("stow", "default", "high_reach")
POSES = {"stow": spec.POSE_STOW, "default": spec.DEFAULT_POSE, "high_reach": spec.POSE_HIGH_REACH}

SUMMARY = [
    "**Reach requirement MET.** Arm REV4 (uncut 500 spine, single stage): reach 0..339 (hard -3/342), TCP x 260..599 vs >= 560 (+39 mm); grasp centre up "
    "to 199 mm behind the shelf face (items must be 50-150 mm behind it). HIGH_REACH (z 880, reach 330) holds the target can on the 850 board with no "
    "shelf contact. Shelf windows at full reach: lower board z_arm 371..711, upper board 871..975.",
    "**Interference:** ONE real clash left, in the head: the head cradle's stop ring + fallback-pin boss refill the mast socket and sit 2 mm into the mast top "
    "(124.6 mm^3, every pose) - the cradle would stand 2 mm proud and rock on the ring. One-line fix verified (change request to head). Otherwise 0 clashes "
    "at STOW / DEFAULT / HIGH_REACH, in the lift sweep (z_arm 290..985 x reach 0/339, 22 configurations) and the pan sweep (+-135, 27 configurations); "
    "the only intended contacts are the head's 2 M5 in the mast's tapped bores.",
    "**Interface mismatch (not a solid clash):** the arm's stage bracket has 4x Ø5.5 holes at (y -130/-90, z_arm +-55) for M5 into a metal plate, the mast's "
    "printed carriage adapter has 8x Ø3.4 M3 captive-nut holes at z_arm +-30/+-60 - no hole lines up, and the arm flange (to z_arm +118) covers the "
    "carriage's upper wheel/eccentric access holes at z_arm +80. Change request to mast + arm (proposal: M5 at +-60).",
    "**Mass:** 11.167 kg (11.667 with 0.5 kg at the TCP); CG z 242 / 287 / 330 mm at STOW / DEFAULT / HIGH_REACH (244 / 301 / 354 with payload), "
    "CG y -31..-35 (behind the axle - the robot stands on wheels + rear caster; the front caster is the 11 mm catch wheel, as designed).",
    "**Stability:** static tip margin >= 79.7 mm everywhere (worst STOW, L wheel - rear caster); HIGH_REACH + 0.5 kg: 86.0 mm (rear caster - R wheel), "
    "0.24 g lateral to tip, another 2.94 kg at the TCP to tip. Horizontal push at TCP height that starts rocking at HIGH_REACH: **17.4 N (+X, item stuck "
    "while retracting) / 21.3 N (-X, pushing into the shelf)** vs the arm's 8 N Vref stall cap = **2.2x / 2.7x, below the 3x target** (sim shelf_push: "
    "14.6 N, 1.83x). Braking deceleration that rocks the robot onto the front catch caster: 0.096-0.143 g (Nav2 cap 0.5 m/s^2 = 0.051 g).",
    "**Ground clearance:** 0 violations; lowest non-exempt parts at exactly 30.0 mm (battery cradle, both motor brackets). **Lidar:** 309.4 deg clear "
    "(blocked: mast group -119..-110 deg, bin + e-stop harness -84..-43 deg, CAD angle from +X).",
    "**Robot description:** `autocart.urdf` (contract frames, CAD masses/inertias, STL visuals, box collisions) passes check_urdf; `sim/model/autocart.xml` "
    "loads in MuJoCo 3.3.7 and stands still 5 s at STOW / DEFAULT / HIGH_REACH (+0.5 kg) on a plane and in the store world (drift <= 0.4 mm, tilt <= 0.13 deg, "
    "joint drift <= 0.11 mm). sim_world suite with the real model: 19/30 OK.",
]
FINDINGS = [
    "**Arm push vs tip-over is the main integration risk (unchanged in kind from rev2, smaller in size).** At HIGH_REACH the 8 N Vref cap is 2.2x below the "
    "+X rock threshold (17.4 N, robot pulled toward the shelf when an item sticks during retract) and 2.7x below the -X one (21.3 N). The dynamic sim gives "
    "14.6 N (1.83x) for the shelf-push reaction and 7.5 N for the worst diagonal (not an arm direction). Once rocked 10.7 deg onto a rear skid only 9.0-10.6 N "
    "carries it over, so the threshold to START rocking is the real limit. If the Vref cap is lost (62.8 N at full current) the robot WILL tip. Options, "
    "simplest first: (1) set the arm stall at the low end of its 6-10 N band (6 N -> 2.9x / 3.5x) and verify with the spring scale in BT-2; (2) mission: never "
    "retract while closed without the 10 mm lift-off slip test passing (already in sw_mission) and approach the shelf at <= 20 mm/s above z_arm 700 so a "
    "contact stalls instead of shoving; (3) accept 2.2x as the team's call. Rock thresholds at DEFAULT are 28-29 N (3.5x) and at STOW 50-63 N.",
    "**Forward rock (by design):** CG 31-35 mm behind the axle; 0.94-1.40 m/s^2 of braking rocks the robot 3.9 deg onto the front catch caster. Nav2 (0.5 "
    "m/s^2) never does; an active e-stop brake at ILIM (up to ~4.5 m/s^2) always does - sim drive_estop_raised passes (tilt 3.4 deg); the locked-gearbox "
    "worst case (estop_locked_raised) shows a -20 mm dynamic ZMP margin but no tip (4.2 deg).",
    "**Lift top:** arm top to the lowest head part (cradle lip, z 1108): 13 mm at the 975 soft limit, 3 mm at the 985 hard stop - no contact anywhere in the "
    "sweep (arm + mast carriage + nut + ribbon vs base/head/mast). Bottom: at z_arm 290 the arm's lowest point is z 223, 23 mm over the bin top (200).",
    "**Shelf planning rule** (from the sweep, gripper past the face at full reach): z_arm >= board_top + 21 and <= next_board_bottom - 121 (arm parts past the "
    "face span z_arm -16..+116). Sweep hits at reach 339: z_arm 290/300 on the 350 board, 800/850 on the 850 board; clear at 400-700 and 900-985.",
    "**Lidar** blocked sectors in the ROS `laser` frame (x forward, CCW): mast group +150.9..+160.2 deg, bin/e-stop harness -174.1..-132.8 deg (scan mask for "
    "sw_nav; 309.4 deg clear vs the 287 deg the team accepted).",
    "**Lift stepper SF in sim is 2.97** (reach scenarios, 0.5 A run current, 12 mm/s, derated): 56 N available vs ~19 N steady + accel; just under the 3x gate. "
    "The arm axis shows 2.8 at speed (6.1 N available of the 8 N cap). Raising lift run current to 0.6 A (mast CR: 'T2 min + 20 %, <= 0.8 A') gives ~3.6x.",
    "**Terrain (sim, real swivel casters + 11 mm catch caster):** 13 mm threshold square-on is crossed but a drive wheel is airborne 0.312 s (gate 0.30) - "
    "marginal; 6 mm lip and elevator entry/exit pass at 0.25 and 0.39 m/s; the yaw-30 deg variants fail on wall contact / not reaching the goal (scenario "
    "geometry, sim_world to judge). This replaces the rev3 placeholder result 'base fails every terrain scenario'.",
    "**Mass/CG** agree three ways: CAD item sum 11.167 kg, URDF/MJCF link sum 11.1666 kg, MuJoCo subtree CoM within 0.6 mm of the CAD CG. sim_world's "
    "`cad_reference.json` (11.042 kg) predates the arm/head adders, hence its 'CoM 35 mm apart' info warning vs rev2.",
    "**Gripper model:** URDF keeps the real kinematics (driven fin-ray revolute about (232 + reach, -73), mimic of the contract gap: angle = 15.41 x gap - 0.785 "
    "rad, closed stop gap 0, open stop 0.107 m at the grasp centre). The MJCF uses a prismatic driven jaw on the same gap scale (an equality-coupled hinge "
    "was tried first and could not hold the coupling under the 18 N actuator limit - the jaw lagged 50 mm).",
]
CHANGE_REQUESTS = [
    "**HEAD (high) `cad/src/head.py` make_cradle():** move the `MAST_SOCKET` cut to AFTER the unions (servo block / stop ring / pin boss start at z -lip and "
    "refill the socket): today the ring + boss sit 2 mm into the mast top (124.6 mm^3 at every pose) so the pad cannot seat. Verified here: cutting the socket "
    "last removes the overlap (0.0 mm^3), the cradle stays one solid, the ring/boss still bear on the mast top face.",
    "**MAST + ARM (high) carriage bolt pattern:** arm REV4 drills 4x Ø5.5 at (y -130/-90, z_arm +-55) for M5 into a 'metal lift plate'; mast rev3b offers a "
    "printed adapter with 8x Ø3.4 M3 captive nuts at z_arm +-30 / +-60 - no common hole. Proposal (one part number each, no new purchase): mast changes the 4 "
    "holes at z_arm +-60 to Ø5.5 with 8 mm AF captive M5 nut pockets from the back (nuts in compression), deletes the +-30 M3 set; arm moves its 4 holes from "
    "+-55 to +-60. Both reports' crash/bolt SF must then be re-stated for M5 in PETG with captive nuts (no metal plate exists).",
    "**MAST + ARM (medium) wheel access:** the arm flange (z_arm -67..+118, y -146..-65) covers the carriage's upper wheel axle / eccentric access holes at "
    "z_arm +80 (y -125.7 and -94.3). Either the arm adds Ø17 access holes there (check against the spine at y -120..-100) or the assembly sequence says "
    "'adjust the eccentric pair BEFORE mounting the arm; wheel swap = remove the arm (4 bolts + IDC)'.",
    "**SPEC `cad/src/spec.py` (owner):** still rev2 in places that the integrated design no longer matches - LIFT_DRIVE omega comment, Z_ARM_MAX 1000 (975 "
    "soft / 985 hard), REACH_MAX 330 (339), ARM_FIXED/ARM_MOVING lengths, PAN_RANGE_DEG +-180 (+-130 soft, +-135 mech), TILT_RANGE_DEG (fixed -40), "
    "HEAD_PAN_AXIS_XY (-165, -110) -> (-165, -85), CASTER_Y +-160 -> +-180 + FRONT_CASTER_LIFT 11, CARRIAGE_BOLT_PATTERN, MASS_EST (base 7.2, head 0.3, "
    "lift carriage 0.23, arm 0.85/0.63), POSE_HIGH_REACH pan 90 (head asks 0). Integration read the ranges from the *_joints.json files instead.",
    "**SW_NAV `sw/ws/src/autocart_description`:** `description.launch.py` still runs the rev2-number xacro (arm_max 0.330, pan 2.356, lift 1.000, laser "
    "0.212, head pan at z 1.065, gripper 0.074, two fingers). Load `urdf/autocart.urdf` (generated) instead, or make the xacro a thin wrapper that includes "
    "it; add `meshes` to `install(DIRECTORY urdf launch meshes ...)` in CMakeLists.txt. Contract 2.2/2.4 numbers to update: lift 0.300..0.975, arm 0..0.339, "
    "pan +-2.269, gripper 0..0.107, laser (0.234, 0, 0.140), cliff_tof (0.252, 0, 0.023) pitch 0.960 (35 deg forward of vertical), head_pan origin "
    "(-0.085, 0.165, 1.1215), head_tilt (0.0373, 0.030, 0.0355) pitch 0.698; right_finger fixed (single-acting jaw). Scan mask sectors: see findings.",
    "**SIM_WORLD `sim/`:** (1) `loader._apply_spec_mods` front_caster_gap assumes a fixed sphere caster; with autocart.xml it would move the caster WHEEL geom "
    "inside its swivel body - skip it for autocart.xml or move the `caster_f_swivel` body instead; (2) regenerate `model/cad_reference.json` from "
    "`cad/out/integration_data/` (11.167 kg); (3) power_cut: apply `custom/lift_self_lock_frictionloss_N` (30 N) to lift_joint if the position hold is ever "
    "released; (4) re-judge shelf_push_worst (7.5 N along (-0.73, 0.69) is not an arm reaction direction).",
    "**ELEC / FW:** lift run current 0.5 -> 0.6 A (sim stepper SF 2.97 -> ~3.6); arm Vref stall at the LOW end of the band (6 N) and checked with a spring "
    "scale (tip-over margin); firmware: above z_arm 700 approach reach moves at <= 20 mm/s.",
    "**BASE:** none required. FYI: lowest non-exempt parts are at exactly 30.0 mm (battery cradle, motor brackets) - zero margin to TERRAIN_REQ; do not let "
    "print tolerances or a sagging cradle go below.",
]
QUESTIONS = [
    "TEAM: accept an arm-push tip-over margin of 2.2x at HIGH_REACH (8 N cap vs 17.4 N), or adopt the 6 N stall setting + slow high approach (2.9x)? "
    "No mechanical change is proposed because every simple one (wider track, lower skids, more mass forward) touches the base layout late in the week.",
    "ARM + MAST: which side changes for the carriage bolt pattern (proposal above: both meet at M5 on 40 x 120)? Who owns the 'metal lift plate' the arm "
    "assumes - is there a team aluminium gantry plate after all (spec rev2 mentioned one) or is the printed adapter final?",
    "HEAD: spec POSE_HIGH_REACH pan 90 vs head stream 'all grasping at pan 0' - which is the grasp pose? Both are clear of everything (pan sweep).",
    "SIM_WORLD: should the gate for shelf_push use the arm's actual push directions only (+-X of the robot) - then the worst real case is 14.6 N (1.83x)?",
    "C270 dimensions, SER0044 torque, MT-1704HS168A holding torque and all printed-part masses are ESTIMATES in every model here; re-weigh the arm and "
    "head sub-assemblies on day 1 and re-run `python3 src/assembly.py checks robot report`.",
]


def _f(v, n=1):
    if v is None:
        return "-"
    return f"{v:.{n}f}" if isinstance(v, float) else str(v)


def _xyz(c, n=0):
    return "(" + ", ".join(f"{x:.{n}f}" for x in c) + ")"


def _hits(h, intended=False):
    rows = [x for x in h if bool(x[3]) == intended]
    return "<br>".join(f"{a} x {b} {v}" for a, b, v, _ in rows) if rows else "-"


def write(D, REPORTS, EDITS):
    L = []
    A = L.append
    A("# AutoCart integration report - FINAL (rev3)")
    A("")
    A("Generated by `cad/src/assembly.py` (stages checks / lift / pan / export / render / web / robot / report) from "
      "`cad/src/{base,mast,arm,head}.py` + `cad/out/*_report.json`, `*_joints.json`. Frame: X right (shelf side), Y forward, Z up, "
      "mm, origin on the floor under the axle midpoint. Raw numbers: `cad/out/integration_data/*.json`. Previous report: "
      "`cad/out/integration_report_rev2.md` (rev2: worm/omega lift, 163 mm arm, tilt head).")
    A("")
    A("Integrated revisions: " + "; ".join(f"**{s}** {str(REPORTS[s].get('revision', REPORTS[s].get('rev', '?')))[:70]}" for s in REPORTS) + ".")
    A("")
    # ---- close-out re-run block (2026-11-22): computed from integration_data, so it stays true on every re-run ----
    try:
        _C = D
        _real = {pz: [h for h in _C[pz]["interferences"] if not str(h[1]).startswith("head/m5x20")] for pz in ("stow", "default", "high_reach")}
        _hr = _C["high_reach"]["stab_pay"]["edges"]
        _wk = min(_hr, key=lambda e: e["push_N_at_tcp_h"])
        A("## Close-out re-run (2026-11-22)")
        A("")
        A("Re-run after the close-out edits (see `plan/crosscheck.md` section 1a): head cradle socket cut after the unions; carriage-arm "
          "interface frozen at 4x M5 on 40 x 120 in mast + arm + spec; base VL53L4CD / wedge / J8 / J13 removed (no `cliff_tof_link`); spec "
          "reconciled. The prose sections below are the rev3 narrative; where they disagree, THIS block and the tables are current.")
        A("")
        A("- Real clashes (excluding the intended head M5s): " + ", ".join(f"{pz} {len(v)}" for pz, v in _real.items()) +
          " (rev3 had 1: head cradle in the mast top - FIXED).")
        A(f"- Mass {_C['stow']['mass_nopay']['M']} kg ({_C['stow']['mass_pay']['M']} kg with 0.5 kg at the TCP).")
        A(f"- HIGH_REACH + 0.5 kg weakest push edge: {_wk['edge']}, {_wk['push_N_at_tcp_h']} N at TCP height "
          "(sim_dynamics rev2: 10-11 N with a 10 N step; rear corner casters recommended -> 15.8 N; see plan/build_plan.md R1).")
        A("- Carriage-arm bolt pattern: mast and arm both 4x M5, y -130/-90, z_arm +-60 (the 'Interface mismatch' bullet below is RESOLVED).")
        A("- Lift top: firmware/bridge soft max is now 0.960 m (videos issue #11: true mesh gap at 985 is -3.4 mm).")
        A("- Still open in CAD: elbow + forearm + wrist cam (arm), rear corner casters + open battery shelf (base), CR-M1 thrust plate + top stop (mast), CR-H1 pads (head).")
        A("")
    except Exception as _e:  # never block the report
        A(f"(close-out block skipped: {_e})")
        A("")
    A("## Summary")
    A("")
    for s in SUMMARY:
        A(f"- {s}")
    A("")

    # ---------------- poses
    A("## 0. Poses")
    A("")
    A("| pose | z_arm | reach | pan | grip_open (driven finger) | TCP (mm) | evaluated payload |")
    A("|---|---|---|---|---|---|---|")
    for pk in POSE_ORDER:
        p = POSES[pk]
        m = D[pk]["mass_nopay"]
        A(f"| {pk} | {p['z_arm']:.0f} | {p['reach']:.0f} -> {m['reach_used']:.0f} | {p['pan_deg']:.0f} | {p['grip_open']} ({-45 + 94.5 * p['grip_open']:.1f} deg) | "
          f"{_xyz(m['tcp'])} | 0 and 0.5 kg |")
    A("")
    A("Spec `tilt_deg` is ignored: the head tilt is fixed at -40 deg (head rev3.1). Arm pose warnings: " +
      (", ".join(f"`{w}`" for w in D.get("pose_log", [])) or "none (all spec poses are inside the arm's 0..339 range)."))
    A("")

    # ---------------- interface edits
    A("## 1. Interface mismatches found and fixed")
    A("")
    for e in EDITS:
        A(f"- {e}")
    A("")

    # ---------------- interference
    A("## 2. Global interference check")
    A("")
    A("Every part of each subsystem against every part of the other three (exact OCC boolean after a bbox filter, > 0.5 mm^3). "
      "*Intended* = interface contact by design.")
    A("")
    A("| pose | clashes | intended contacts | robot vs mock shelf |")
    A("|---|---|---|---|")
    for pk in POSE_ORDER:
        Dp = D[pk]
        sh = Dp["shelf_interferences"]
        A(f"| {pk} | {_hits(Dp['interferences'])} | {_hits(Dp['interferences'], True)} | clash: {_hits(sh)}<br>intended: {_hits(sh, True)} |")
    A("")
    A("Mock shelf (`spec.SHELF`): face x 420, 18 mm boards with tops at z 350 / 850, uprights, back panel, three boxes and a "
      "Ø40 x 120 target can at the HIGH_REACH grasp centre (x 610, y -114, on the 850 board).")
    A("")

    # ---------------- lift sweep
    A("## 3. Lift sweep")
    A("")
    A("z_arm from the mast hard-low stop to the hard-high stop at reach 0 and 339 (arm software max), pan 0, grip 0.7. Arm parts vs "
      "mast/base/head; mast carriage/nut/ribbon vs base/head. Shelf contacts = where the arm may NOT be at that reach (planning rule).")
    A("")
    A("| reach | z_arm | arm z span | arm top -> head gap | robot clashes | shelf contacts |")
    A("|---|---|---|---|---|---|")
    for r in D.get("lift_sweep", []):
        A(f"| {r['reach']:.0f} | {r['z_arm']:.0f} | {r['arm_z_span'][0]:.0f}..{r['arm_z_span'][1]:.0f} | {r['gap_arm_top_to_head_mm']:.1f} | "
          f"{_hits(r['hits']) if any(not h[3] for h in r['hits']) else 'clear'} | {_hits(r['shelf_hits']) if r['shelf_hits'] else '-'} |")
    A("")

    # ---------------- pan sweep
    A("## 4. Head pan sweep")
    A("")
    A("Moving head parts (camera bracket + C270) vs everything else and the shelf, at each pose's z_arm / reach.")
    A("")
    A("| pose | pan (deg) | swept radius (mm) | contacts |")
    A("|---|---|---|---|")
    for pk in POSE_ORDER:
        for r in D.get("pan_sweep", {}).get(pk, []):
            A(f"| {pk} | {r['pan']:.0f} | {r['swept_r']:.1f} | {_hits(r['hits']) if r['hits'] else 'clear'} |")
    A("")

    # ---------------- mass
    A("## 5. Mass and CG")
    A("")
    A("Report masses (arm incl. the 0.75 structural-print adder, head planning mass) at each part's geometric CG at the pose.")
    A("")
    A("| pose | payload | total kg | CG (mm) | base | mast | arm | head |")
    A("|---|---|---|---|---|---|---|---|")
    for pk in POSE_ORDER:
        for tag, pl in (("nopay", "-"), ("pay", "0.5 kg @ TCP")):
            m = D[pk][f"mass_{tag}"]
            g = m["groups"]
            A(f"| {pk} | {pl} | {m['M']:.3f} | {_xyz(m['cg'], 1)} | " + " | ".join(f"{g[k][0]:.3f} @ {_xyz(g[k][1])}" for k in ("base", "mast", "arm", "head")) + " |")
    A("")

    # ---------------- stability
    A("## 6. Stability")
    A("")
    A("Support (base rev G): wheels (+-190, 0); rear caster contact (0, -160) (inward trail, worst case); front caster = catch wheel, "
      f"{D['stow']['fwd_rock_nopay']['rock_angle_deg']} deg forward rock until it touches at (0, +160); rear fixed skids at (+-165, -160), "
      "lowest 20 mm; NO front skids. Margins = CG distance inside the diamond edge. Tip load = vertical load at the TCP that tips the "
      "robot (edges the TCP lies outside of). Push = horizontal force at TCP height, square to the edge.")
    A("")
    A("| pose | payload | CG z | weakest edge | margin mm | lat. accel to tip (g) | tip load @ TCP (kg) | push @ TCP to tip: -X / +X / +Y / -Y (N) | braking decel to rock fwd (g) |")
    A("|---|---|---|---|---|---|---|---|---|")
    for pk in POSE_ORDER:
        for tag, pl in (("nopay", "-"), ("pay", "0.5")):
            st = D[pk][f"stab_{tag}"]
            c = st["critical"]
            tl = st["min_tip_load"]
            dp = st["dir_push"]
            fr = D[pk][f"fwd_rock_{tag}"]
            A(f"| {pk} | {pl} | {D[pk][f'mass_{tag}']['cg'][2]:.0f} | {c['edge']} | {c['margin_mm']} | {c['lat_accel_g']} | "
              f"{(str(tl['tip_load_at_tcp_kg']) + ' (' + tl['edge'] + ')') if tl else 'n/a (TCP inside)'} | "
              + " / ".join(f"{dp[k][0]}" if dp[k] else "-" for k in ("-X", "+X", "+Y", "-Y")) + f" | {fr['decel_to_rock_g']} |")
    A("")
    A("All diamond edges (with payload):")
    A("")
    A("| pose | edge | margin mm | tilt to tip deg | TCP to edge mm | tip load kg | push N |")
    A("|---|---|---|---|---|---|---|")
    for pk in POSE_ORDER:
        for e in D[pk]["stab_pay"]["edges"]:
            A(f"| {pk} | {e['edge']} | {e['margin_mm']} | {e['tilt_deg']} | {e['tcp_to_edge_mm']} | {_f(e['tip_load_at_tcp_kg'], 2)} | {e['push_N_at_tcp_h']} |")
    A("")
    A("Rocked onto a rear skid (CG rotated with the robot), with payload:")
    A("")
    A("| pose | rocked about | rock deg | weakest new edge | margin mm | push to go over (N) |")
    A("|---|---|---|---|---|---|")
    for pk in POSE_ORDER:
        for r in D[pk]["rocked_pay"]:
            w = r["weakest"]
            A(f"| {pk} | {r['rocked_about']} | {r['rock_deg']} | {w['edge']} | {w['margin_mm']} | {w['push_N_at_tcp_h']} |")
    A("")
    A(f"Arm push capability at the TCP: **{REPORTS['arm']['belt_force']['tmc2209']['tcp_push_at_cap_N']} N** (TMC2209 Vref stall cap); "
      f"{REPORTS['arm']['belt_force']['belt_force_at_holding_torque_N']} N if the Vref cap is lost (full current).")
    A("")

    # ---------------- reach
    R = D["reach"]
    A("## 7. Reach and shelf access vs requirement")
    A("")
    A(f"- Reach: software 0..{R['achieved_soft']:.0f} mm (hard stops {R['hard_stops'][0]:.0f} / {R['hard_stops'][1]:.0f}); spec REACH_MAX {R['spec_REACH_MAX']:.0f}. "
      f"TCP x {R['tcp_x_range'][0]:.0f}..{R['tcp_x_range'][1]:.0f} vs required >= {R['requirement_tcp_x']:.0f}: **{'MET' if R['meets_560'] else 'NOT MET'}** "
      f"(+{R['margin_mm']:.0f} mm). Grasp centre (TCP + 20) up to x {R['grasp_centre_x_max']:.0f} = {R['depth_behind_face_max']:.0f} mm behind the "
      f"shelf face (items required 50-150 mm behind it). Fingertips x {R['fingertip_x_max']:.0f}; fixed spine tip (TPU nose) x {R['fixed_spine_tip_x']:.0f}.")
    A(f"- Lift: soft {R['lift_soft'][0]:.0f}..{R['lift_soft'][1]:.0f}, hard {R['lift_hard'][0]:.0f}..{R['lift_hard'][1]:.0f} (spec {R['spec_z'][0]:.0f}..{R['spec_z'][1]:.0f}).")
    A(f"- Arm parts past the shelf face at full reach span z_arm {R['parts_past_face_z_rel'][0]:+.1f} .. {R['parts_past_face_z_rel'][1]:+.1f} mm. "
      "z_arm windows with 5 mm clearance to the board below and the board above:")
    A("")
    A("| board top z | z_arm min | z_arm max | feasible |")
    A("|---|---|---|---|")
    for w in R["shelf_windows"]:
        A(f"| {w['board_top']:.0f} | {w['z_arm_min']} | {w['z_arm_max']} | {'yes' if w['feasible'] else 'NO'} |")
    A("")

    # ---------------- clearance
    A("## 8. Ground clearance")
    A("")
    A(f"TERRAIN_REQ: every part except wheels, casters and anti-tip skids >= {spec.TERRAIN_REQ['min_ground_clearance_mm']:.0f} mm.")
    A("")
    A("| pose | violations | lowest non-exempt parts (z mm) | exempt parts (lowest z) |")
    A("|---|---|---|---|")
    for pk in POSE_ORDER:
        c = D[pk]["clearance"]
        A(f"| {pk} | {'none' if not c['violations'] else '<br>'.join(f'{n} {z}' for z, n, _ in c['violations'])} | "
          + "<br>".join(f"{n} {z}" for z, n, _ in c["lowest_non_exempt"][:4]) + " | " + ", ".join(f"{n} {z}" for n, z in c["exempt_lowest"]) + " |")
    A("")

    # ---------------- lidar
    A("## 9. Lidar")
    A("")
    A("| pose | clear arc deg | blocked sectors (deg, 0 = +X, CCW) | shadowing parts |")
    A("|---|---|---|---|")
    for pk in POSE_ORDER:
        li = D[pk]["lidar"]
        A(f"| {pk} | {li['clear']} | {li['merged']} | {', '.join(s[0] for s in li['shadows'])} |")
    A("")

    # ---------------- printed
    pr = D.get("printed", [])
    A("## 10. Printed parts")
    A("")
    bad = [r for r in pr if not r[3]]
    A(f"{len(pr)} STLs in `cad/out/stl/` ({sum(1 for r in pr if r[4])} are fixtures/fallbacks, not on the robot): "
      + ("**all fit the A1 bed**." if not bad else "DO NOT FIT: " + ", ".join(f"{r[0]}/{r[1]} {r[2]}" for r in bad)))
    A("")

    # ---------------- exports
    A("## 11. Exports")
    A("")
    st = D.get("step", {})
    A("- STEP: " + ", ".join(f"`cad/out/AutoCart_{k}.step` ({v} MB)" for k, v in st.items()))
    A("- Renders: `cad/out/AutoCart_{stow,default,high_reach}_{iso,front,right,top,rear_iso}.png`")
    w = D.get("web")
    if w:
        A(f"- Web explorer: `cad/out/web/` {len(w['files'])} GLBs ({', '.join(w['groups'])}), {w['total_mb']} MB, {w['triangles']} triangles, "
          f"{w['parts']} parts + `rig.json` (joint axes/origins/ranges).")
    A("")

    # ---------------- robot description
    rb = D.get("robot")
    if rb:
        A("## 12. Robot description (URDF + MJCF)")
        A("")
        A("- URDF: `sw/ws/src/autocart_description/urdf/autocart.urdf`, meshes `sw/ws/src/autocart_description/meshes/visual/*.stl` (link frames, metres).")
        A("- MJCF: `sim/model/autocart.xml`, meshes `sim/model/meshes/*.stl` (same files).")
        A(f"- Total mass {rb['total']} kg (CAD item sum {rb['total_items']} kg), CG at the reference pose (z_arm 600, reach 150) {_xyz(rb['cg_ref'], 1)} mm CAD.")
        A("")
        A("| link | mass kg | CoM in link frame (m) | Ixx Iyy Izz (kg m^2) | visual meshes |")
        A("|---|---|---|---|---|")
        for k, v in rb["link_mass"].items():
            A(f"| {k} | {v} | {rb['com_link'][k]} | {rb['inertia_diag'][k]} | {', '.join(f[0] for f in rb['meshes'].get(k, []))} |")
        A("")
        lim = rb["limits"]
        A("| joint | type | URDF limit (soft) | MJCF range (hard) | effort | velocity | source |")
        A("|---|---|---|---|---|---|---|")
        A(f"| left/right_wheel_joint | continuous, +y | - | - | {lim['wheel_effort']} N m | {lim['wheel_vel']} rad/s | elec rev C2 sec. 7 (ILIM 2.13 A); 83 rpm no-load |")
        A(f"| lift_joint | prismatic +z (q = z_arm) | 0.300..0.975 | 0.290..0.985 | {lim['lift_effort']} N | {lim['lift_vel']} m/s (cap {lim['lift_vel_cap']}) | mast_joints urdf |")
        A(f"| arm_joint | prismatic -y (q = reach) | 0..0.339 | -0.003..0.342 | {lim['arm_effort']} N | {lim['arm_vel']} m/s | TMC2209 stall cap (arm_report) |")
        A(f"| head_pan_joint | revolute +z | +-2.269 (130 deg) | +-2.356 (135 deg) | {lim['pan_effort']} N m | {lim['pan_vel']} rad/s | SER0044 stall, head_joints |")
        A(f"| gripper_joint | prismatic, gap at grasp centre | 0..{rb['gap']['max']} | 0..{rb['gap']['max']} | {lim['grip_effort']} N | {lim['grip_vel']} m/s | SER0044 0.9 N m / 40-69 mm lever |")
        A(f"| left_finger_joint | URDF: revolute +z, mimic {rb['gap']['k']:.3f} x gap - 0.785 (-0.785..0.864) | - | MJCF: none (gripper_joint is a prismatic jaw) | - | - | arm gripper stops |")
        A("| head_tilt_joint | fixed, pitch 0.698 rad | - | - | - | - | head rev3.1 |")
        A("| caster_{f,b}_swivel_joint / _wheel_joint | MJCF only (free hinges) | - | - | - | - | 2\" caster, trail 20 mm, inward |")
        A("")
        A(f"MJCF actuators: wheels = torque motors +-{lim['wheel_effort']} N m; lift = position servo kp 2e5, force +-{lim['lift_effort']} N, armature 53 kg "
          f"(self-locking: holds by position; `custom/lift_self_lock_frictionloss_N` = {rb['lift_frictionloss']:.0f} N for the unpowered case, static load "
          f"{rb['lift_static_N']} N incl. payload); arm = position +-{lim['arm_effort']} N; pan = position +-{lim['pan_effort']} N m; gripper = position on the gap, "
          f"+-{lim['grip_effort']} N on the prismatic driven jaw. Contacts: rigid tyres solref 0.004 (wheels mu 1.0, caster wheels 0.8, skids 0.3), "
          "fin-rays collide (mu 0.6, condim 4), robot geoms do not self-collide.")
        A("")
    V = D.get("validation")
    if V:
        A("### Validation (gpu-4090, conda env autocart)")
        A("")
        A(f"- `check_urdf autocart.urdf`: **{'parsed, rc 0' if V['check_urdf_rc0'] else 'FAILED'}** (tree: base_footprint > base_link > wheels, laser, imu_link, cliff_tof_link, "
          "mast_link, lift_link > arm_link > gripper_tcp (> gripper_gap_link, gripper_tof_link > optical), left/right_finger_link; head_pan_link > head_tilt_link > "
          "head_camera_link (> optical), thermal_link (> optical)). Output: `cad/out/integration_validation/check_urdf.txt`.")
        A(f"- MJCF loads in MuJoCo {V['mujoco']}: mass {V['mass']} kg; settled STOW CoM (ROS) {V['runs'][0].get('com_ros')} m vs CAD CG at STOW "
          f"{_xyz(D['stow']['mass_nopay']['cg'], 1)} mm (CAD -> ROS: x = Y, y = -X). "
          "5 s still-stand runs below (`cad/out/integration_validation/mjcf_validation.json`, renders `*_cam_*.png`): position actuators hold their joints, "
          "wheels either held at zero speed (firmware PI, like the harness) or unpowered with the 0.3 N m gearbox coast drag (relay open).")
        A("")
        if V.get("runs"):
            A("| run | stands still | xy drift after 0.5 s settle (mm) | tilt max (deg) | pitch / roll end (deg) | max penetration (mm) | joint drift lift / arm / pan / gap | floor contacts |")
            A("|---|---|---|---|---|---|---|---|")
            for r in V["runs"]:
                jd = r["joint_drift"]
                fc = sorted({(a if not a.startswith("gnd") else b).replace("robot/", "") for a, b in r["contacts"] if a.startswith("gnd") or b.startswith("gnd")})
                A(f"| {r['tag']} | {'YES' if r['stands_still'] else 'NO'} | {1000 * r['drift_xy_m_after_settle']:.3f} | {r['tilt_max_deg']} | {r['pitch_deg']} / {r['roll_deg']} | "
                  f"{r['max_penetration_mm']} | {jd['lift_joint'] * 1000:.2f} mm / {jd['arm_joint'] * 1000:.2f} mm / {jd['head_pan_joint']:.4f} rad / {jd['gripper_joint'] * 1000:.2f} mm | {', '.join(fc)} |")
            A("")
        su = V.get("suite")
        if su:
            A(f"**sim_world scenario suite** (`sim/harness/run.py --robot model/autocart.xml`, {su['n']} scenarios, no video; results "
              f"`cad/out/integration_validation/sim_suite/`). Information for the sim/base/arm owners - the pass limits are sim_world's. "
              f"OK ({len(su['ok'])}): {', '.join(su['ok'])}.")
            A("")
            A("| not OK | failed gates |")
            A("|---|---|")
            for k, v in su["not_ok"].items():
                A(f"| {k} | {'; '.join(f'{c}: {x}' for c, x in v)} |")
            A("")

    # ---------------- findings / CR / questions
    A("## 13. Findings")
    A("")
    for s in FINDINGS:
        A(f"- {s}")
    A("")
    A("## 14. Change requests (other streams' files)")
    A("")
    for s in CHANGE_REQUESTS:
        A(f"- {s}")
    A("")
    A("## 15. Open questions")
    A("")
    for s in QUESTIONS:
        A(f"- {s}")
    A("")
    txt = "\n".join(L) + "\n"
    p = os.path.join(OUT, "integration_report_final.md")
    open(p, "w").write(txt)
    shutil.copyfile(p, os.path.join(OUT, "integration_report.md"))
    return p
