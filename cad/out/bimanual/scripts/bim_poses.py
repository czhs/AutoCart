"""Build the 4 render poses (IK + box-model checks) and write poses.json (incl. SO-100 link world matrices for Blender)
plus the mass / CG / tip / lift-torque / lidar numbers for each pose into numbers.json."""
import os, sys, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bim_model as M  # noqa: E402
import bim_study as S  # noqa: E402
K = M.K
OUT = os.path.abspath(os.path.join(HERE, ".."))
STOW = list(S.STOW_Q)
XP_RET = -55.0                      # retracted stow (the folded upper arm clears the gantry plates)


def arm_entry(arm, x_p, z_s, q):
    Tb = M.arm_base_T(x_p, M.SPINE_Y[arm], z_s)
    F = M.fk_world(q, Tb)
    links = {ln: F[ln].round(4).tolist() for ln in K.CHAIN}
    return dict(arm="AB"[arm], x_p=x_p, y=M.SPINE_Y[arm], q=[round(float(v), 4) for v in q], links=links,
                tcp=F["tcp"][:3, 3].round(1).tolist(), base_T=Tb.round(4).tolist())


def link_extent(q, Tb):
    W = M.world_points(q, Tb, links=tuple(K.CHAIN))
    P = np.vstack(list(W.values()))
    return P


def stow_check(z_s, x_p, arm):
    Tb = M.arm_base_T(x_p, M.SPINE_Y[arm], z_s)
    obst = [b for b in M.robot_boxes(z_s, [x_p, x_p], arm) if not b["name"].startswith("carrier")]
    ok, clr, off = M.check(STOW, Tb, obst, margin=3.0)
    P = link_extent(STOW, Tb)
    return dict(ok=ok, clear=round(clr, 1), offender=off, x=[round(float(P[:, 0].min()), 1), round(float(P[:, 0].max()), 1)],
                y=[round(float(P[:, 1].min()), 1), round(float(P[:, 1].max()), 1)], zmin=round(float(P[:, 2].min()), 1), zmax=round(float(P[:, 2].max()), 1))


def main():
    poses, notes = {}, {}
    # ---------------- stow / drive
    z = M.ZS_DRIVE
    poses["stow_drive"] = dict(z_s=z, arms=[arm_entry(0, XP_RET, z, STOW), arm_entry(1, XP_RET, z, STOW)],
                               items=[dict(c=(-60.0, M.YC - 30, z - M.BIN['h'] + 3 + 30), size=(60, 50, 60), mat="item_0"),
                                      dict(c=(30.0, M.YC + 35, z - M.BIN['h'] + 3 + 25), size=(50, 50, 50), mat="item_1"),
                                      dict(c=(-10.0, M.YC + 20, z - M.BIN['h'] + 3 + 40), size=(45, 45, 80), mat="item_2")])
    notes["stow_A"] = stow_check(z, XP_RET, 0); notes["stow_B"] = stow_check(z, XP_RET, 1)
    # ---------------- floor pick (board top 40 = middle of 25-50, item 50 cube 60 in), front arm B
    zf = M.ZS_RANGE[0]; best = None
    for x_p in (155.0, 140.0, 120.0):
        tgt, s = S.shelf_pick(40.0, 60.0, zf, x_p, arm=1, headroom=420.0 - 40.0 - 18.0)
        if s and (best is None or s["clear"] > best[2]["clear"]):
            best = (x_p, tgt, s)
    x_p, tgt, s = best
    q = s["q"]
    Tb = M.arm_base_T(x_p, M.SPINE_Y[1], zf)
    P = link_extent(q, Tb)
    inside = P[P[:, 0] > M.SHELF_FACE_X]
    notes["floor_pick"] = dict(x_p=x_p, sol=s, target=tgt.tolist(), links_inside_shelf_zmax=round(float(inside[:, 2].max()), 1) if len(inside) else None,
                               gripper_lowest_z=round(float(link_extent(q, Tb)[:, 2].min()), 1))
    poses["floor_pick"] = dict(z_s=zf, arms=[arm_entry(0, XP_RET, zf, STOW), arm_entry(1, x_p, zf, q)],
                               items=[dict(c=tuple(tgt), size=(50, 50, 50), mat="item_3"),
                                      dict(c=(275.0, -180.0, 65.0), size=(50, 60, 50), mat="item_1"),
                                      dict(c=(-60.0, M.YC, zf - M.BIN['h'] + 3 + 30), size=(60, 50, 60), mat="item_0")])
    # ---------------- high pick (board 800, item 60 in, front arm B)
    best = None
    for z_s in np.arange(600.0, 900.0, 20.0):
        for x_p in (155.0, 130.0):
            tgt, s = S.shelf_pick(800.0, 60.0, float(z_s), x_p, arm=1, headroom=360.0)
            if s and (best is None or s["clear"] > best[3]["clear"]):
                best = (float(z_s), x_p, tgt, s)
    zh, x_p, tgt, s = best
    notes["high_pick"] = dict(z_s=zh, x_p=x_p, sol=s, target=tgt.tolist())
    poses["high_pick"] = dict(z_s=zh, arms=[arm_entry(0, XP_RET, zh, STOW), arm_entry(1, x_p, zh, s["q"])],
                              items=[dict(c=tuple(tgt), size=(50, 50, 50), mat="item_2"),
                                     dict(c=(280.0, -200.0, 830.0), size=(55, 55, 60), mat="item_0"),
                                     dict(c=(-60.0, M.YC, zh - M.BIN['h'] + 3 + 30), size=(60, 50, 60), mat="item_1")])
    # ---------------- bimanual: both arms squeeze a 160 x 130 x 100 box over the front of the basket
    bm = S.bimanual_pose()
    notes["bimanual"] = bm
    zb = bm["z_s"]
    arms = []
    for k in (0, 1):
        a = bm["arms"][k]
        arms.append(arm_entry(k, a["x_p"], zb, a["sol"]["q"]) if a else arm_entry(k, XP_RET, zb, STOW))
    c = bm["box"]["centre"]; L, W, H = bm["box"]["size"]
    poses["bimanual"] = dict(z_s=zb, arms=arms, items=[dict(c=tuple(c), size=(L, W, H), mat="cardboard"),
                                                        dict(c=(-70.0, M.YC + 30, zb - M.BIN['h'] + 3 + 30), size=(60, 50, 60), mat="item_3")])
    json.dump(dict(poses=poses, frame="CAD global (mm)", note="SO-100 link matrices = world 4x4 of each URDF link frame (mm)"),
              open(os.path.join(OUT, "poses.json"), "w"), indent=1, default=float)

    # ---------------- numbers per pose
    num = {}
    for pn, p in poses.items():
        qA, qB = p["arms"][0]["q"], p["arms"][1]["q"]
        for basket in (0.0, 1.5, 4.0):
            I = S.mass_items(p["z_s"], p["arms"][0]["x_p"], p["arms"][1]["x_p"], qA, qB, basket, held_kg=0.25 if pn in ("floor_pick", "high_pick") else (0.5 if pn == "bimanual" else 0.0))
            m, cg, mv = S.summarize_mass(I)
            hp = max(p["arms"][1]["tcp"][2], p["arms"][0]["tcp"][2], 300.0)
            num["%s_basket%.1f" % (pn, basket)] = dict(mass_kg=round(m, 2), moving_kg=round(mv, 2), cg_mm=[round(v, 1) for v in cg],
                                                      push_height_mm=round(hp, 0), tip=S.tip(m, cg, max(hp, 900.0)),
                                                      tip_at_own_tcp=S.tip(m, cg, hp))
        num[pn + "_items"] = [(i[0], i[1], [round(v, 1) for v in i[2]], i[3]) for i in S.mass_items(p["z_s"], p["arms"][0]["x_p"], p["arms"][1]["x_p"], qA, qB, 1.5)]
        num[pn + "_lidar"] = S.lidar_arcs(p["z_s"])
    for mv_case, mv in (("empty", num["stow_drive_basket0.0"]["moving_kg"]), ("basket1.5+held0.5", num["stow_drive_basket1.5"]["moving_kg"] + 0.5),
                        ("basket4.0+held0.5", num["stow_drive_basket4.0"]["moving_kg"] + 0.5)):
        num["lift_" + mv_case] = dict(moving_kg=round(mv, 2), two_motors=S.lift_torque(mv, 2, 2), one_motor_belt=S.lift_torque(mv, 2, 1),
                                      one_motor_one_screw=S.lift_torque(mv, 1, 1))
    # today, same closed form, for comparison (base_report DEFAULT_POSE items + 1 m push)
    today = dict(mass_kg=12.729, cg=[13.4, -40.9, 330.5])
    num["today_default_pose"] = dict(today, tip=S.tip(today["mass_kg"], today["cg"], 900.0), note="base_report by_pose DEFAULT_POSE; 17.7 N reported (rear) by sim")
    num["today_lidar"] = dict(clear_deg=300.4, source="base_report lidar_clear_arc")
    json.dump(dict(notes=notes, numbers=num), open(os.path.join(OUT, "numbers.json"), "w"), indent=1, default=float)
    print(json.dumps(notes, default=float)[:3000])


if __name__ == "__main__":
    main()
