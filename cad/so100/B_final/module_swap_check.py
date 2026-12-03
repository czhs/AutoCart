"""B_final REV3 (review 2026-11-22, two-module decision): checks that the SO-100 module (default) and the REV5.1 elbow module
(fallback) can share ONE stage, ONE carrier and ONE stage harness, and that the stage changes made for the SO-100 do not break
the elbow module. Read-only use of cad/src/{arm,mast,head,spec}.py and robot_b.py. Writes module_swap_results.json.

    PYTHONDONTWRITEBYTECODE=1 python3 module_swap_check.py

Checks (exact B-rep distances, OCC BRepExtrema):
  A  shared carrier = REV5.1 carrier UNCUT + deck boss block (robot_b.DECK_BOSS): boss vs every REV5.1 part (fixed stage, belt,
     elbow module incl. ribbon / USB / elbow loops and fasteners) over r -3..342 and elbow 0 / 90 / 180; boss vs the B parts.
  B  home-switch striker present on the shared carrier (the rev2 cut below z_arm + 52 had removed it).
  (C, D are NOT run since elec REV C4: each module brings its own moving harness from the shared J12S / J15 / J16 panel on the
   stage bracket, so the elbow module keeps its verified REV5.1 rolling loop.)
  C  elbow-module HARNESS CLIP ARM (bolts to the same 4 deck bosses; carries the shared service loop's moving P-clip at the
     same point as the SO-100 deck, so the verified loop geometry is identical for both modules): vs every REV5.1 part over
     the same sweep, and vs the head (pan -117 / 0 / +117) and mast top at the top of the lift (z_arm 960 soft, 971.6 hard).
  D  shared service loop (robot_b.bus_lead_points, bundle radius + 25 mm swing margin) vs the elbow module's moving and turning
     parts and a held 80 x 80 x 150 item envelope over r and elbow angle.
  E  mast change C1 (already in mast.py rev3e: wheel pairs dz -80 / +120, body top +128): the upper wheel pair, its hardware
     and the new upper body vs every static mast / head part at z_arm 960 and 971.6. The lift stops (wing on the
     top pad, nut on the bottom EVA) do not move, so z_arm 300..960 and the elbow's high-board window 938.5..960 are unchanged.
  F  shortened bumper nose (tip x 407 -> 397): distance of the nose to the shelf face for the elbow module's dock (x 420).
  G  post-mount TCP check pose: SO-100 jaw tips on a printed target pip on the end-cap top (fixed, known position).
"""
import os, sys, json, math, time
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(CAD, "src"))
sys.path.insert(0, HERE)
import numpy as np
import cadquery as cq
import spec, arm
import robot_b as B

R_SWEEP = (-3.0, 0.0, 60.0, 120.0, 209.0, 280.0, 339.0, 342.0)
TH_SWEEP = (0.0, 45.0, 90.0, 135.0, 180.0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def dist(a, b):
    sa = a.val() if hasattr(a, "val") else a
    sb = b.val() if hasattr(b, "val") else b
    try:
        return float(sa.distance(sb))
    except Exception:
        return float("nan")


# deck boss with its 4 nut pockets / bolt holes (as in robot_b.DECK_BOSS, DECK_BOLTS)
def deck_boss():
    b = box(*B.DECK_BOSS)
    for x, y in B.DECK_BOLTS:
        b = b.cut(cq.Workplane("XY").circle(2.75).extrude(14).translate((x, y, 103.0)))
        b = b.cut(box(x - 4.1, x + 4.1, y - 4.7, y + 4.7, 105.0, 109.0))     # side-entry M5 nut pocket, 7 mm below the top
    return b


# elbow-module harness clip arm: foot on the bosses + a 35 mm strip over the rear top wheel to the P-clip under it (y -160)
def clip_arm():
    foot = box(-80.0, 8.0, -98.0, -60.0, 116.0, 124.0)
    strip = box(-100.0, -65.0, -170.0, -60.0, 124.0, 132.0)
    return foot.union(strip)


def elbow_parts(r, th):
    return [(n, wp) for n, prov, wp in arm._parts_at(r, 0.7, 0.0, th, with_ribbon=True, with_fasteners=True) if n != "carrier"]


def sweep_vs_elbow(shape0, label, skip=()):
    rows = []
    for th in TH_SWEEP:
        for r in R_SWEEP:
            s = shape0.translate((r, 0, 0))
            best = (1e9, None)
            for n, wp in elbow_parts(r, th):
                if n in skip:
                    continue
                d = dist(s, wp)
                if d < best[0]:
                    best = (round(d, 1), n)
            rows.append(dict(r=r, elbow_deg=th, min_mm=best[0], part=best[1]))
    worst = min(rows, key=lambda x: x["min_mm"])
    print(label, "worst", worst, flush=True)
    return dict(worst=worst, rows=rows)


def check_A_B():
    out = {}
    boss = deck_boss()
    out["A_boss_vs_elbow_module"] = sweep_vs_elbow(boss, "A boss vs REV5.1")
    rowsb = []
    for r in (-3.0, 0.0, 170.0, 339.0, 342.0):
        s = boss.translate((r, 0, 0))
        for n, prov, wp, mv in B.stage_parts0():
            if n in ("carrier", "so100_deck"):
                continue
            d = dist(s, wp.translate((r if mv else 0.0, 0, 0)))
            rowsb.append(dict(r=r, part=n, min_mm=round(d, 1)))
    out["A_boss_vs_so100_stage"] = min(rowsb, key=lambda x: x["min_mm"])
    print("A boss vs B stage", out["A_boss_vs_so100_stage"], flush=True)
    car = [wp for n, prov, wp, mv in B.stage_parts0() if n == "carrier"][0]
    st = box(*arm.STRIKER["x"], *arm.STRIKER["y"], *arm.STRIKER["z"])
    v_int = car.intersect(st).val().Volume()
    out["B_home_striker_on_shared_carrier"] = dict(striker_volume_mm3=round(st.val().Volume(), 0), present_mm3=round(v_int, 0),
                                                   ok=v_int > 0.95 * st.val().Volume())
    print("B striker", out["B_home_striker_on_shared_carrier"], flush=True)
    return out


def check_C():
    out = {}
    ca = clip_arm()
    out["C_clip_arm_vs_elbow_module"] = sweep_vs_elbow(ca, "C clip arm vs REV5.1")
    import head, mast
    rows = []
    for za in (960.0, 971.6):
        stat = [(n, wp) for n, prov, wp in mast.parts(dict(spec.DEFAULT_POSE, z_arm=za))]
        for pan in (-117.0, 0.0, 117.0):
            hp = [(f"head/{n}", wp) for n, prov, wp in head.parts(dict(spec.DEFAULT_POSE, pan_deg=pan))]
            for r in (-3.0, 0.0, 60.0, 120.0):
                s = ca.translate((r, 0, za))
                best = (1e9, None)
                for n, wp in hp + stat:
                    d = dist(s, wp)
                    if d < best[0]:
                        best = (round(d, 1), n)
                rows.append(dict(z_arm=za, pan=pan, r=r, min_mm=best[0], part=best[1]))
    out["C_clip_arm_vs_head_mast_top"] = dict(worst=min(rows, key=lambda x: x["min_mm"]), rows=rows)
    print("C clip arm vs head/mast", out["C_clip_arm_vs_head_mast_top"]["worst"], flush=True)
    return out


def item_box_world(r, th):
    """80 x 80 x 150 item envelope held off-centre and hanging below the fingers (integration v4 worst case), at the TCP."""
    t = arm.tcp_at(r, th, 0.0)
    t = np.array(t[:3] if len(t) >= 3 else t, float)
    return box(t[0] - 40.0, t[0] + 40.0, t[1] - 60.0, t[1] + 20.0, t[2] - 130.0, t[2] + 20.0)


def check_D():
    rows = []
    margin = B.LEAD_R + getattr(B, "LEAD_SWING", 25.0)
    for th in TH_SWEEP:
        for r in R_SWEEP:
            P = B.bus_lead_points(r, 0.0, 40)
            parts = [(n, wp) for n, wp in elbow_parts(r, th) if n not in arm.FIXED_SPECS_NAMES] if hasattr(arm, "FIXED_SPECS_NAMES") \
                else elbow_parts(r, th)
            try:
                parts.append(("held item 80x80x150", item_box_world(r, th)))
            except Exception as e:
                pass
            best = (1e9, None)
            for n, wp in parts:
                if n in ("ribbon_10way", "usb_loop"):              # REV5.1 rolling loop: replaced by the shared service loop
                    continue
                sh = wp.val()
                for p in P[::2]:
                    d = float(sh.distance(cq.Vertex.makeVertex(*map(float, p)))) - margin
                    if d < best[0]:
                        best = (round(d, 1), n)
            rows.append(dict(r=r, elbow_deg=th, min_mm_after_margin=best[0], part=best[1]))
    worst = min(rows, key=lambda x: x["min_mm_after_margin"])
    print("D loop vs elbow module", worst, flush=True)
    return dict(D_service_loop_vs_elbow_module=dict(margin_mm=margin, worst=worst, rows=rows,
                note="z relative to z_arm; the REV5.1 rolling-loop ribbon / USB are not fitted (shared service loop replaces them); "
                     "fixed stage parts excluded (the loop's fixed end is clipped to the stage bracket in both modules)"))


def check_E():
    import mast, head
    MOV = {"v_wheels", "wheel_hardware", "lead_nut", "capture_pins", "eva_washer", "nut_flag", "flag_hw", "nut_switch",
           "nut_switch_lead", "carriage_adapter", "ribbon_moving_run", "ribbon_bend", "limit_switch_home"}
    rows = []
    for za in (960.0, 971.6):
        stat = [(n, wp) for n, prov, wp in mast.parts(dict(spec.DEFAULT_POSE, z_arm=za)) if n not in MOV]
        hp = []
        for pan in (-117.0, 0.0, 117.0):
            hp += [(f"head/{n}@{pan:.0f}", wp) for n, prov, wp in head.parts(dict(spec.DEFAULT_POSE, pan_deg=pan))]
        # mast rev3e already carries C1 (WH_DZS -80 / +120, body top +128): take the as-modelled top pair and the new upper body
        wz = mast.wheels(za).intersect(box(-300, 0, -300, 0, za + 100.0, za + 200.0))
        hz = mast.wheel_hardware(za).intersect(box(-300, 0, -300, 0, za + 100.0, za + 200.0))
        ext = mast.carriage_adapter(za).intersect(box(-300, 0, -300, 0, za + 88.0, za + 200.0))
        for tag, s in (("C1 top wheel pair (+120)", wz), ("C1 top wheel hardware", hz), ("C1 adapter extension (+88..+128)", ext)):
            best = (1e9, None)
            for n, wp in stat + hp:
                if n == "mast_2040x1000" and tag.startswith("C1 top wheel pair"):
                    continue                                              # the wheels ride on the mast (contact by design)
                d = dist(s, wp)
                if d < best[0]:
                    best = (round(d, 1), n)
            bb = s.val().BoundingBox()
            rows.append(dict(z_arm=za, part=tag, min_mm=best[0], vs=best[1], zmax=round(bb.zmax, 1)))
            print("E", rows[-1], flush=True)
    top_wheel_axle = 971.6 + mast.WH_DZS[1]
    return dict(E_C1_vs_mast_top=dict(rows=rows, mast_top_z=spec.MAST["z"][1], head_keepout_z=1105.0,
                                      top_wheel_axle_at_hard_stop=top_wheel_axle,
                                      wheel_on_rail=top_wheel_axle + mast.WH_D / 2 < spec.MAST["z"][1],
                                      lift_stops_unchanged=dict(z_arm_soft=(spec.Z_ARM_MIN, spec.Z_ARM_MAX), hard=(spec.Z_STOP_LO, spec.Z_STOP_HI),
                                                                elbow_high_board_window=spec.HIGH_BOARD_Z_ARM_WINDOW)))


def check_F():
    face = spec.SHELF["front_face_x"]
    return dict(F_nose=dict(nose_tip_rev51=arm.END_X1 + arm.NOSE_T, nose_tip_rev3=B.NOSE_TIP_X, shelf_face_x=face,
                            gap_rev51=face - (arm.END_X1 + arm.NOSE_T), gap_rev3=face - B.NOSE_TIP_X,
                            note="the nose is fixed stage, never past the face; shortening only adds clearance. The elbow window "
                                 "938.5..960 is set by the moving bar / elbow / gripper past the face (integration v4), not the nose."))


def check_G():
    """SO-100 post-mount check: closed jaw tips on a printed 10 mm pip glued on the end-cap CROSSING PLATE top (x 383..392,
    y -101..-61.5, top z_arm + 116; fixed stage, known position). Pip centre (387.5, -82); jaw tips 2 mm above the pip top."""
    out = {}
    for za in (300.0,):
        pip = np.array([387.5, -82.0, za + 126.0])
        tcp = pip + np.array([0.0, 0.0, 18.0 + 2.0])            # TCP is 18 mm above the jaw tips (88 vs 106 mm along the fingers)
        P = B.solve_pose("tcp_check", tuple(tcp), [(0, 0, -1)], [120.0, 140.0, 170.0, 200.0, 230.0, 260.0], [za], min_clear=3.0,
                         include_basket=True, shelf_check=False)
        out = dict(pip=pip.tolist(), tcp_target=tcp.tolist(), **{k: P[k] for k in ("feasible", "r", "z_arm", "q", "box_min_mm", "pos_err_mm") if k in P},
                   note="box model (link mesh vertices vs part boxes), > 3 mm; the pip itself is not modelled")
    return dict(G_tcp_check_pose=out)


def main():
    t0 = time.time()
    R = dict(note="module_swap_check.py: shared carrier / harness / stage checks for the SO-100 (default) and elbow (fallback) modules")
    only = [a for a in sys.argv[1:] if a.startswith("check_")]
    prev = json.load(open(os.path.join(HERE, "module_swap_results.json"))) if only else {}
    R.update({k: v for k, v in prev.items() if k not in ("note", "runtime_s")})
    for f in [globals()[a] for a in only] or (check_F, check_G, check_A_B, check_E):          # C / D kept for reference only: the elbow module keeps its own
                                                              # REV5.1 rolling ribbon + USB loop (module-side harness, elec REV C4)
        try:
            R.update(f())
        except Exception as e:
            import traceback; traceback.print_exc()
            R[f.__name__] = dict(error=repr(e))
        json.dump(R, open(os.path.join(HERE, "module_swap_results.json"), "w"), indent=1, default=float)
    R["runtime_s"] = round(time.time() - t0)
    json.dump(R, open(os.path.join(HERE, "module_swap_results.json"), "w"), indent=1, default=float)
    print("done", R["runtime_s"], "s")


if __name__ == "__main__":
    main()
