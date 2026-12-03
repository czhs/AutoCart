"""reshelve_raw_F*.json -> reshelve_poses.json (film format, same convention as render/choreo_chains.json)."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
F = int(float(os.environ.get("F", "230"))); WALL = float(os.environ.get("WALL", "40"))
raws = [json.load(open(os.path.join(HERE, f))) for f in sys.argv[1:]] or [json.load(open(os.path.join(HERE, f"reshelve_raw_F{F}.json")))]
chains = {}
for raw in raws:
    for c in raw["chains"]:
        if not c.get("ok"):
            continue
        k = c["name"]
        chains[k] = dict(kind={"RS": "basket -> shelf board (reshelve)", "SB": "shelf board -> basket"}[c["kind"]], shelf=c["shelf"],
                         board_top_z=350.0 if c["shelf"] == "low" else 850.0, z_lift=300.0 if c["shelf"] == "low" else 800.0,
                         depth_behind_face=60.0, shelf_item_centre=[480.0, -110.0],
                         basket_item_centre=c["spot_item_centre"], ok=True, duration_s=c["duration_s"],
                         events=[dict(kind=e["kind"], sample=e["sample"], t=e["t"], seg=e["seg"]) for e in c["events"]],
                         min_clearance_mm=dict(link=c["min_link"], held_item=c["min_item"], cable_loop=c["min_lead"], stage_vs_shelf=c["min_stage_shelf"],
                                               stage_vs_bin=c["stage_sweep_over_bin"]["stage_vs_bin_min_mm"]),
                         static_items_rule="other basket items: none under the stage band y -130..-58 taller than %d mm (carrier underside z 327 at z_arm 300 - 10)" % (317 - F),
                         segments=[{k2: v for k2, v in s.items() if k2 in ("seg", "kind", "frm", "to", "i0")} for s in c["segments"]],
                         samples=c["samples"])
out = dict(
    version="v1 2026-11-23 (cad/out/basket_feet/reshelve.py, PROPOSED raised basket; see render_changes.json)",
    convention=("same as choreo_chains.json: CAD robot frame mm (X right = shelf side, Y forward, Z up); per sample r = stage reach, "
                "z = lift z_arm, q = [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper] rad (vendor so100.urdf), "
                "tcp = TCP (robot_b.TCP_GRIP) world mm, t = nominal time s (stage 60 mm/s, lift 48 mm/s, TCP 50 mm/s, joints 0.6 rad/s, jaw 1 rad/s; "
                "retime freely, keep the order). Mount = robot_b.mount_T (pan-zero -> +X, UNCHANGED yaw)."),
    mount=dict(PAN_X0=41.0, Y0=-110.0, ZB_OFF=132.0, PAN_IN_BASE=[0.0, -45.2, 0.0], base_yaw_deg=0.0),
    stow=[0.0, 0.1, 0.0, 0.96, 0.0, 0.0], face_x=420.0,
    item=dict(w=50.0, d=50.0, h=100.0, grip_below_top=20.0, note="film cans 50 x 50 x 100; item centre = TCP + 12 mm toward the moving jaw (gripper link -x); attach at the 'attach' sample, detach at 'detach'"),
    jaw=dict(stow=0.0, pick_open=0.93, hold_50mm=raws[0]["hold"], release=0.70),
    basket=dict(floor_top_z=float(F), rim_z=F + WALL, inner_x=[85.0, 325.0], inner_y=[-200.0, -30.0], render_floor_surface_z=F + 2.5),
    checks=("every sample: SO-100 link meshes (jaw at its sampled angle, wrist camera) >= 5 mm from shelf, hollow raised bin, stage parts, mast, "
            "carriage, tray; held item >= 10 mm (board / bin floor ignored only while it stands on them); item vs own links >= 5; links + item "
            "vs the re-routed cable loop + 25 mm swing; stage vs shelf >= 10; IK continuous (< 0.25 rad / sample)"),
    chains=chains)
json.dump(out, open(os.path.join(HERE, "reshelve_poses.json"), "w"))
print(len(chains), list(chains))
