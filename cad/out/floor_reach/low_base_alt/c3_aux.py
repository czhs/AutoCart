"""CONCEPT 3 helper-arm auxiliary checks for one mount CFG (box model / closed form):
  stow pose search (helper folded, clear of its outrigger and the robot, inside the footprint, above the lidar plane),
  lidar 185 plane arc (lidar.py method), tip / push-tip (stab.py method + 17.7 N closed-form scaling), elevator swept width
  at +-10 deg skew, main-arm verified samples (basket_feet reshelve chains + 30-cell cover + table) vs the stowed helper,
  helper mass items.
    PYTHONDONTWRITEBYTECODE=1 python3 c3_aux.py CFG  -> c3_aux_<CFG>.json"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c3_study as S
m = S.M()
B = m.B
cfg = S.cfg_of(sys.argv[1]); m.set_helper(**cfg)
out = dict(cfg=cfg, base_box=[round(v, 1) for v in m.base_box()], hw=[(n, [round(v, 1) for v in b]) for n, b in m.helper_hw()])

# ---------------------------------------------------------------- stow search
hw = m.helper_hw()
rows = []
for pan in np.linspace(-2.0, 2.0, 33):
    for lift, el, wf, ro in [(l_, e_, w_, r_) for l_ in (0.1, 0.3, 0.6) for e_ in (0.0, -0.3, -0.6) for w_ in (0.7, 0.96, 1.2) for r_ in (0.0, 1.57)]:
        q = (float(pan), lift, el, wf, ro)
        P = m.pts(q, 3)
        A = np.vstack(list(P.values()))
        c_hw = m.clearance(q, hw, P=P)
        c_rb = m.clearance(q, [b for b in m.robot_static("today") if not b[0].startswith("helper")], P=P)
        c_rf = m.clearance(q, [b for b in m.robot_static("feet") if not b[0].startswith("helper")] + m.bin_boxes("feet"), P=P)
        rows.append(dict(q=[round(v, 3) for v in q], x=[round(float(A[:, 0].min()), 1), round(float(A[:, 0].max()), 1)],
                         y=[round(float(A[:, 1].min()), 1), round(float(A[:, 1].max()), 1)],
                         z=[round(float(A[:, 2].min()), 1), round(float(A[:, 2].max()), 1)],
                         clear_hw=round(c_hw[0], 1), why_hw=c_hw[1], clear_robot_today=round(c_rb[0], 1), clear_robot_feet=round(c_rf[0], 1)))
zmin_req = 192.0 if cfg["zb"] >= 185.0 else cfg["zb"]
good = [r for r in rows if r["clear_hw"] >= 3.0 and r["clear_robot_today"] >= 10.0 and r["clear_robot_feet"] >= 10.0 and r["z"][0] >= zmin_req
        and r["x"][1] <= 410.0]
good.sort(key=lambda r: (r["z"][1], r["y"][1]))          # lowest, most compact stow first
out["stow_candidates"] = good[:6]
out["stow_n_ok"] = len(good)
stow = good[0] if good else min(rows, key=lambda r: r["x"][1])
out["stow"] = stow
STQ = tuple(stow["q"])
SP = m.pts(STQ, 3, links=B.MOVING_LINKS)
stow_boxes = [(f"helper {ln} (stowed)", (p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max()))
              for ln, p in SP.items()]

# ---------------------------------------------------------------- lidar (z 185, lidar at (0, 234)); lidar.py arc method
L = (0.0, 234.0); MAST = ((-215.0, -125.0), (-190.0, -60.0))


def arc(rect):
    (xa, xb), (ya, yb) = rect
    a = [math.degrees(math.atan2(y - L[1], x - L[0])) for x in (xa, xb) for y in (ya, yb)]
    return min(a), max(a)


def merged(rects):
    mm = []
    for a, b in sorted(arc(r) for r in rects):
        if mm and a <= mm[-1][1]:
            mm[-1][1] = max(mm[-1][1], b)
        else:
            mm.append([a, b])
    return mm


def crossing(boxes, z=185.0, tol=3.0):
    return [((b[0], b[1]), (b[2], b[3])) for n, b in boxes if b[4] - tol <= z <= b[5] + tol]


AllPts = np.vstack(list(SP.values()))
band = AllPts[np.abs(AllPts[:, 2] - 185.0) <= 3.0]
arm_rect = [((float(band[:, 0].min()), float(band[:, 0].max())), (float(band[:, 1].min()), float(band[:, 1].max())))] if len(band) else []
hw_full = [("helper base", (m.base_box()[0], m.base_box()[1], m.base_box()[2], m.base_box()[3], m.base_box()[4], m.base_box()[5]))] + hw[1:]
helper_rects = crossing(hw_full) + arm_rect
bin_today = [((82.0, 328.0), (-206.0, -27.0))]
feet = [((x, x + 30.0), (y, y + 30.0)) for x in (82.0, 298.0) for y in (-203.0, -57.0)]
f = lambda mm: round(360 - sum(b - a for a, b in mm), 1)
out["lidar"] = dict(helper_rects=[[list(map(lambda v: round(v, 1), r[0])), list(map(lambda v: round(v, 1), r[1]))] for r in helper_rects],
                    today=f(merged(bin_today + [MAST])), today_plus_helper=f(merged(bin_today + [MAST] + helper_rects)),
                    feet=f(merged(feet + [MAST])), feet_plus_helper=f(merged(feet + [MAST] + helper_rects)),
                    helper_intervals=[[round(a, 1), round(b, 1)] for a, b in merged(helper_rects)])

# ---------------------------------------------------------------- tip (stab.py method; base_report DEFAULT_POSE + 4 kg in the bin)
R = json.load(open(os.path.join(m.CAD, "out", "base_report.json")))["stability_for_integrator"]
M0, C0 = R["by_pose"]["DEFAULT_POSE"]["mass_kg"], np.array(R["by_pose"]["DEFAULT_POSE"]["cg_mm"], float)
EDGES = [(e["edge"], np.array(e["a"], float), np.array(e["b"], float)) for e in R["edges"]]
BIN_C = np.array([205.0, -115.0])
bb = m.base_box()
HW_KG = dict(beam_2020=0.49 * (bb[1] - 175.0) / 1000.0, post_2020=0.49 * max(0.0, cfg["zb"] - 118.0) / 1000.0, plate_petg=0.09,
             cast_brackets_2=0.06, screws_tnuts=0.03, bus_adapter=0.03, cable=0.04)
hw_c = np.array([(bb[0] + bb[1]) / 2 - 30.0, cfg["yp"], (110.0 + cfg["zb"]) / 2])


def helper_items(q, item_kg=0.0):
    its = [(mm, np.asarray(c, float)) for n, mm, c in B.so_mass_items(B.q_from(q), 0.0, 0.0, payload=item_kg)]
    return its + [(sum(HW_KG.values()), hw_c)]


def tip(extra, payload=4.0):
    items = [(M0, C0), (payload, np.r_[BIN_C, 114.0 + 50.0])] + extra
    Mt = sum(mm for mm, _ in items); c = sum(mm * p for mm, p in items) / Mt
    poly = np.array([e[1] for e in EDGES]); cen = poly.mean(axis=0)
    rows_ = []
    for n, a, b in EDGES:
        t = b - a; nrm = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if (cen - a) @ nrm < 0:
            nrm = -nrm
        mg = float((c[:2] - a) @ nrm)
        rows_.append(dict(edge=n, margin_mm=round(mg, 1), accel_to_tip_g=round(mg / c[2], 3)))
    return dict(mass=round(Mt, 2), cg=[round(float(v), 1) for v in c], edges=rows_)


base_t = tip([])
st_t = tip(helper_items(STQ))
out["helper_mass_kg"] = round(sum(mm for mm, _ in helper_items(STQ)), 3)
out["helper_hw_kg"] = {k: round(v, 3) for k, v in HW_KG.items()}
rear0 = next(e for e in base_t["edges"] if e["edge"].startswith("rear"))
push = {}
for e0, e1 in zip(base_t["edges"], st_t["edges"]):
    push[e0["edge"]] = dict(margin_today=e0["margin_mm"], margin_helper=e1["margin_mm"],
                            tip_force_N_scaled=round(17.7 * st_t["mass"] * e1["margin_mm"] / (base_t["mass"] * rear0["margin_mm"]), 1),
                            tip_force_today_N_scaled=round(17.7 * e0["margin_mm"] / rear0["margin_mm"], 1))
out["tip_today_4kg"] = base_t; out["tip_helper_stowed_4kg"] = st_t; out["push_tip_closed_form"] = push
low_files = [p for p in os.listdir(HERE) if p.startswith("c3_low_" + sys.argv[1])]
if low_files:
    L_ = json.load(open(os.path.join(HERE, low_files[0])))
    reach = [r for r in L_ if r["best"]]
    far = max(reach, key=lambda r: r["tcp"][0]) if reach else None
    if far:
        out["tip_helper_reaching_far_0p25"] = dict(tcp=far["tcp"], tip=tip(helper_items(tuple(far["best"]["q"]), 0.25)))

# ---------------------------------------------------------------- elevator swept width (+-10 deg skew, robot-frame outline points)
today_pts = [(397.0, -110.0), (397.0, -60.0), (397.0, -160.0), (328.0, -206.0), (328.0, -30.0), (200.0, 245.0), (200.0, -205.0),
             (-200.0, 245.0), (-215.0, -125.0), (-215.0, -60.0)]
hx = [(r[0][0], r[1][0]) for r in []]
H_pts = [(bb[0], bb[2]), (bb[0], bb[3]), (bb[1], bb[2]), (bb[1], bb[3]), (bb[1] + 5.0, bb[3] + 5.0), (bb[1] + 5.0, bb[2] - 5.0),
         (stow["x"][1], stow["y"][0]), (stow["x"][1], stow["y"][1]), (stow["x"][0], stow["y"][1])]
ew = {}
for th in (-10.0, 0.0, 10.0):
    t = math.radians(th)
    proj = lambda P: max(x * math.cos(t) + y * math.sin(t) for x, y in P)
    ew[f"skew {th:+.0f}"] = dict(today_max_lateral=round(proj(today_pts), 1), with_helper=round(proj(today_pts + H_pts), 1))
out["elevator_lateral_extent_arm_side_mm"] = ew
out["helper_plan_extent"] = dict(x_max=round(max(bb[1] + 5.0, stow["x"][1]), 1), y=[round(min(bb[2] - 5, stow["y"][0]), 1), round(max(bb[3] + 5, stow["y"][1]), 1)])

# ---------------------------------------------------------------- main arm verified samples vs the stowed helper
hel_boxes = stow_boxes + hw_full


def main_vs_helper(samples, tag):
    worst = (1e9, None, None)
    for s in samples:
        q, r, z = s
        P = m.main_pts(q[:5], r, z, stride=6)
        for ln, p in P.items():
            for n, b in hel_boxes:
                d = float(B._box_sd(p, b).min())
                if d < worst[0]:
                    worst = (d, f"main {ln} vs {n}", dict(r=r, z=z))
    return dict(set=tag, n=len(samples), min_mm=round(worst[0], 1), why=worst[1], at=worst[2])


BF = os.path.join(m.CAD, "out", "basket_feet")
res = []
try:
    RS = json.load(open(os.path.join(BF, "reshelve_poses.json")))
    smp = []
    for k, ch in RS["chains"].items():
        for s in ch.get("samples", []):
            if isinstance(s, dict) and "q" in s:
                smp.append((s["q"], s.get("r", 0.0), s.get("z", 300.0)))
    res.append(main_vs_helper(smp[::2], "basket_feet reshelve chains (8)"))
except Exception as e:
    res.append(dict(set="reshelve", error=repr(e)))
try:
    CV = json.load(open(os.path.join(BF, "cover_results2.json")))["F230_D40_h50"]
    smp = [(c["q"], c["r"], 300.0) for c in CV if c.get("ok")]
    res.append(main_vs_helper(smp, "basket_feet 30-cell cover grasps"))
except Exception as e:
    res.append(dict(set="cover", error=repr(e)))
try:
    TB = json.load(open(os.path.join(BF, "table_results.json")))
    smp = [(c["q"], c["r"], c["z_arm"]) for c in TB if c.get("ok") and "q" in c]
    res.append(main_vs_helper(smp, "basket_feet table places"))
except Exception as e:
    res.append(dict(set="table", error=repr(e)))
# envelope of the main SO-100 over its full pan range at the lowest lift (z_arm 300), stage r 0..339, arm stretched low toward +Y
smp = [((pan, sl, el, wf, 0.0), r, 300.0) for pan in np.linspace(0.0, 2.0, 9) for sl, el, wf in ((1.7, -0.3, -0.25), (2.6, -0.9, -0.5), (3.3, -1.1, -1.0))
       for r in (0.0, 150.0, 339.0)]
res.append(main_vs_helper(smp, "main arm generic low poses, pan 0..+115 deg (keep-out evidence)"))
out["main_vs_helper"] = res
json.dump(out, open(os.path.join(HERE, f"c3_aux_{sys.argv[1]}.json"), "w"), indent=1, default=float)
print(json.dumps({k: out[k] for k in ("stow", "lidar", "push_tip_closed_form", "elevator_lateral_extent_arm_side_mm", "main_vs_helper", "helper_mass_kg")}, indent=1, default=float))
