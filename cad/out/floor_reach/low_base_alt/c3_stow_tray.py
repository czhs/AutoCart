"""Stow candidates (c3_aux) vs the transfer tray + item in it; static SF of the stow.  python3 c3_stow_tray.py CFG"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import c3_study as S
m = S.M(); cfg = S.cfg_of(sys.argv[1]); m.set_helper(**cfg)
A = json.load(open(os.path.join(HERE, f"c3_aux_{sys.argv[1]}.json")))
tray = m.tray_boxes(); (x0, x1), (y0, y1) = m.TRAY["x"], m.TRAY["y"]
item = ("item 60x60x120 in the tray", ((x0 + x1) / 2 - 30, (x0 + x1) / 2 + 30, (y0 + y1) / 2 - 30, (y0 + y1) / 2 + 30, 230.0, 350.0))
out = []
for c in A["stow_candidates"]:
    q = tuple(c["q"]); P = m.pts(q, 3)
    out.append(dict(q=q, vs_tray=round(m.clearance(q, tray, P=P)[0], 1), vs_tray_item=round(m.clearance(q, [item], P=P)[0], 1),
                    sf_stow=m.sf(q, 0.0)))
json.dump(out, open(os.path.join(HERE, f"c3_stow_tray_{sys.argv[1]}.json"), "w"), indent=1, default=float)
for o in out: print(o)
