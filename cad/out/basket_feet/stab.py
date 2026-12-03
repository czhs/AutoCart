"""Tip / stability delta of raising the owned bin (+ a 4 kg load) by H on printed feet. Uses base_report.json DEFAULT_POSE
(mass, CG) and its support pentagon; adds the 4 kg payload (centred in the bin, its CG at floor + 50) and moves the bin shell
(0.30 kg) up by H, adds the feet. Margin = distance of the CG (xy) inside each edge; tip accel = margin / CG height (g units).
    python3 stab.py 116"""
import json, os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
R = json.load(open(os.path.join(HERE, "..", "base_report.json")))["stability_for_integrator"]
M0, C0 = R["by_pose"]["DEFAULT_POSE"]["mass_kg"], np.array(R["by_pose"]["DEFAULT_POSE"]["cg_mm"], float)
EDGES = [(e["edge"], np.array(e["a"], float), np.array(e["b"], float)) for e in R["edges"]]
BIN_C = np.array([205.0, -115.0])


def case(H, payload=4.0, feet_kg=0.12):
    items = [(M0, C0), (payload, np.r_[BIN_C, 114.0 + H + 50.0]), (0.30, np.r_[BIN_C, 159.0 + H]), (-0.30, np.r_[BIN_C, 159.0])]
    if H > 0:
        items.append((feet_kg, np.r_[BIN_C, 110.0 + H / 2]))
    M = sum(m for m, _ in items); c = sum(m * p for m, p in items) / M
    poly = np.array([e[1] for e in EDGES]); cen = poly.mean(axis=0)
    rows = []
    for n, a, b in EDGES:
        t = b - a; nrm = np.array([t[1], -t[0]]) / np.linalg.norm(t)
        if (cen - a) @ nrm < 0:
            nrm = -nrm
        m = float((c[:2] - a) @ nrm)
        rows.append(dict(edge=n, margin_mm=round(m, 1), accel_to_tip_g=round(m / c[2], 3), tilt_deg=round(math.degrees(math.atan2(m, c[2])), 1)))
    return dict(H=H, mass_kg=round(M, 2), cg_mm=[round(float(v), 1) for v in c], edges=rows,
                weakest=min(rows, key=lambda r: r["accel_to_tip_g"]))


if __name__ == "__main__":
    H = float(sys.argv[1]) if len(sys.argv) > 1 else 116.0
    out = dict(today=case(0.0), raised=case(H), raised_empty=case(H, payload=0.0), today_empty=case(0.0, payload=0.0))
    for k, v in out.items():
        print(k, v["mass_kg"], v["cg_mm"], v["weakest"])
        for r in v["edges"]:
            print("   ", r)
    json.dump(out, open(os.path.join(HERE, "stab_results.json"), "w"), indent=1)
