"""Writes render_changes.json: the exact geometry deltas for the film (CAD frame: X right/shelf side, Y forward, Z up, mm;
same frame as choreo_chains.json / robot_b). PROPOSED (2026-11-23), pending user approval.
    F=230 WALL=50 python3 render_changes.py"""
import json, os, math
HERE = os.path.dirname(os.path.abspath(__file__))
F = float(os.environ.get("F", "230")); WALL = float(os.environ.get("WALL", "50"))
FLOOR_TODAY, BOTTOM_TODAY, RIM_TODAY = 114.0, 110.0, 204.0
H = F - FLOOR_TODAY
FOOT = 30.0; LIP = 15.0; T = 4.0
xo, yo = (82.0, 328.0), (-203.0, -27.0)          # bin OUTER footprint (inner 85..325 x -200..-30, 3 mm walls)
feet = []
for i, x in enumerate((xo[0], xo[1])):
    for j, y in enumerate((yo[0], yo[1])):
        sx = 1 if i == 0 else -1; sy = 1 if j == 0 else -1
        # post occupies the corner square under the bin; the lip is an L of 4 mm walls OUTSIDE the bin corner, LIP tall over the seat
        px = (x - T, x + FOOT) if sx > 0 else (x - FOOT, x + T)
        py = (y - T, y + FOOT) if sy > 0 else (y - FOOT, y + T)
        lipx = (x - T, x) if sx > 0 else (x, x + T)
        lipy = (y - T, y) if sy > 0 else (y, y + T)
        feet.append(dict(name=f"bin_foot_{'L' if sx > 0 else 'R'}{'R' if sy > 0 else 'F'}",
                         post_box=dict(x=[round(v, 1) for v in px], y=[round(v, 1) for v in py], z=[BOTTOM_TODAY, BOTTOM_TODAY + H]),
                         lip_boxes=[dict(x=[round(v, 1) for v in lipx], y=[round(v, 1) for v in py], z=[BOTTOM_TODAY + H, BOTTOM_TODAY + H + LIP]),
                                    dict(x=[round(v, 1) for v in px], y=[round(v, 1) for v in lipy], z=[BOTTOM_TODAY + H, BOTTOM_TODAY + H + LIP])]))
out = dict(
    status="PROPOSED 2026-11-23 (cad/out/basket_feet/REPORT.md), pending user approval; film may use it",
    frame="CAD robot frame (robot_b / choreo_chains.json): X right = shelf side, Y forward, Z up, mm; origin = base_footprint",
    basket=dict(
        raise_mm=H, bin_floor_top_z=F, bin_floor_top_z_today=FLOOR_TODAY, bin_bottom_z=BOTTOM_TODAY + H, bin_bottom_z_today=BOTTOM_TODAY,
        rim_z=F + WALL, rim_z_today=RIM_TODAY, wall_height_over_floor=WALL, wall_height_today=90.0,
        wall_cut_mm=90.0 - WALL if WALL < 90.0 else 0.0,
        how=("owned bin translated +%.0f mm in Z on 4 printed corner feet%s" % (H, "" if WALL >= 90 else
             f"; its walls cut down to {WALL:.0f} mm over the floor (saw / hot knife, sanded)")),
        inner_xy=dict(x=[85.0, 325.0], y=[-200.0, -30.0]), outer_xy=dict(x=list(xo), y=list(yo)),
        render_bin_floor_surface_z=F + 2.5, render_note="choreo.BIN_FLOOR_Z = robot_b 114 + 2.5 liner today (116.5) -> %.1f" % (F + 2.5),
        funnel_lip="DELETE (bin_funnel_clip_a/b): items are PLACED into the bin now, not dropped",
        drawer_sled="unchanged (z <= 110); the feet stand on the sled corners, 2x M3 each into the sled",
        feet=dict(count=4, stl="one STL printed 4x (PETG, ~1.2 h each)", section="30 x 30 mm post under each bin corner + an L lip 4 mm thick, 15 mm tall outside the bin corner",
                  parts=feet, colour="same as the other white printed parts")),
    arm=dict(so100_base_yaw_deg=0.0, change="none: pan-zero already points +X, i.e. at the basket AND the shelf (see REPORT.md section 2)",
             mount=dict(PAN_X0=41.0, Y0=-110.0, ZB_OFF=132.0, PAN_IN_BASE=[0.0, -45.2, 0.0], rpy_deg=[0, 0, 90])),
    stage_cable_loop=dict(change="free-hanging service loop moved from the -Y face (plane y -158.5) to the +Y side, plane y +12; same x, same heights, same 330 mm length",
                          LEAD_FIX_rel_z_arm=[-17.0, 12.0, 74.0], LEAD_MOV0_rel_z_arm_at_r0=[-88.0, 12.0, 112.0], LEAD_L=330.0,
                          LEAD_FIX_today=[-17.0, -157.0, 74.0], LEAD_MOV0_today=[-88.0, -160.0, 112.0],
                          why="with the bin raised, the old loop sags into the bin (lowest z 268 at r 240, z_arm 300) and drapes over its -X wall",
                          parts="pclip_fixed + loop_anchor move to a printed outrigger on the stage bracket +Y face; pclip_moving to an outrigger under the deck +Y edge"),
)
json.dump(out, open(os.path.join(HERE, "render_changes.json"), "w"), indent=1)
print(json.dumps(out["basket"], indent=1)[:600])
