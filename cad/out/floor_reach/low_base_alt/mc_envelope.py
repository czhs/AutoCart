"""Monte-Carlo reach/SF envelope of the INVERTED SO-100 (hang_model mount) - joint-limit + SF only, no collision.
For TCP height bands (mm below the mount face) and approach tilt classes: best static SF (0.25 kg) per k bin (distance from pan).
    PYTHONDONTWRITEBYTECODE=1 python3 mc_envelope.py [inv|up]"""
import sys, json, os
import numpy as np
import hang_model as H
B = H.B
mode = sys.argv[1] if len(sys.argv) > 1 else "inv"
H.set_mount("hang" if mode == "inv" else "today")
rng = np.random.default_rng(3)
Z = 300.0; face = Z + B.ZB_OFF
rows = []
for i in range(120000):
    q = H.LO + (H.HI - H.LO) * rng.random(5); q[0] = 0.0
    Q = B.q_from(q)
    p, a, j = B.tcp_world(Q, 0.0, Z)
    if a[2] > -0.5:
        continue
    rows.append((p[0] - H.PAN_X0, face - p[2], -a[2], H.sf(Q, 0.0, Z, 0.25)))
R = np.array(rows)
out = {}
kb = list(range(40, 361, 40))
for name, cmin in (("top-down(<=15deg)", 0.966), ("<=30deg", 0.866), ("<=50deg", 0.643)):
    print(f"== {mode} {name}: best static SF at 0.25 kg; rows = depth below mount face (mm), cols = k from pan")
    print("   dz\\k " + " ".join(f"{k:>5}" for k in kb))
    for dz in range(100, 341, 30):
        cells = []
        for k in kb:
            T = R[(np.abs(R[:, 1] - dz) < 15) & (np.abs(R[:, 0] - k) < 20) & (R[:, 2] >= cmin)]
            v = None if len(T) == 0 else round(float(T[:, 3].max()), 2)
            cells.append(v); out[f"{name}|{dz}|{k}"] = v
        print(f"   {dz:>4} " + " ".join(f"{(c if c is not None else '--'):>5}" for c in cells))
json.dump(out, open(os.path.join(H.HERE, f"mc_envelope_{mode}.json"), "w"))
