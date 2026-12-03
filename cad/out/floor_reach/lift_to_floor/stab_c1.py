"""Concept 1 stability: static tip margins (base_report pentagon) for the bin at -Y (floor 114, today) vs +Y (C1-Y, floor 195),
4 kg / 0 kg load, stage lowered (z_ref 150 stow vs today 300, stage + SO-100 2.04 kg lower by 150 mm), plus the push-tip scaling
of platform_checks (rear edge, 17.7 N today).  Closed form.   python3 stab_c1.py -> stab_c1.json"""
import json, os, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
R = json.load(open(os.path.join(HERE, "..", "..", "base_report.json")))["stability_for_integrator"]
M0, C0 = R["by_pose"]["DEFAULT_POSE"]["mass_kg"], np.array(R["by_pose"]["DEFAULT_POSE"]["cg_mm"], float)
EDGES = [(e["edge"], np.array(e["a"], float), np.array(e["b"], float)) for e in R["edges"]]
BIN_M = np.array([205.0, -115.0]); BIN_P = np.array([205.0, 55.0])


def case(binc, floor, payload, stage_dz):
    items = [(M0, C0), (payload, np.r_[binc, floor + 50.0]), (0.30, np.r_[binc, floor + 25.0]), (-0.30, np.r_[BIN_M, 159.0]),
             (2.04, np.r_[60.0, -110.0, 300.0 + 170.0 + stage_dz]), (-2.04, np.r_[60.0, -110.0, 300.0 + 170.0])]
    if floor > 120:
        items.append((0.25, np.r_[binc, floor / 2]))        # printed bin stand / outrigger
    M = sum(m for m, _ in items); c = sum(m * p for m, p in items) / M
    poly = np.array([e[1] for e in EDGES]); cen = poly.mean(axis=0)
    rows = []
    for n, a, b in EDGES:
        t = b - a; nrm = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if (cen - a) @ nrm < 0:
            nrm = -nrm
        m = float((c[:2] - a) @ nrm)
        rows.append(dict(edge=n, margin_mm=round(m, 1), accel_to_tip_g=round(m / c[2], 3)))
    return dict(mass=round(M, 2), cg=[round(float(v), 1) for v in c], edges=rows, weakest=min(rows, key=lambda r: r["accel_to_tip_g"]))


out = {}
for nm, binc, fl in (("binMinusY_f114", BIN_M, 114.0), ("binPlusY_f195", BIN_P, 195.0)):
    for pl in (0.0, 4.0):
        for sdz in (0.0, -150.0):
            out[f"{nm}_load{int(pl)}_stagedz{int(sdz)}"] = case(binc, fl, pl, sdz)
# push-tip (platform_checks method: F = 17.7 * (sum m*(y+170)) / (W0*129.1); rear edge y -170)
W0, d0 = 12.729, 129.1
def tipF(dm):
    num = W0 * d0 + sum(m * (y + 170.0) for m, y in dm)
    return round(17.7 * num / (W0 * d0), 2)
out["push_tip_N"] = dict(today_empty=17.7, C1_binMinusY_empty=tipF([(0.20, -105.0), (-0.05, -115.0)]),
                         C1_binPlusY_empty=tipF([(0.20, -105.0), (-0.30, -115.0), (0.30, 55.0), (0.25, 55.0)]),
                         C1_binPlusY_4kg_vs_binMinusY_4kg_extra_N=round(17.7 * 4.0 * 170.0 / (W0 * d0), 2))
json.dump(out, open(os.path.join(HERE, "stab_c1.json"), "w"), indent=1)
for k, v in out.items():
    print(k, v if k == "push_tip_N" else (v["mass"], v["cg"], v["weakest"], [(e["edge"], e["margin_mm"]) for e in v["edges"]]))
