"""Long fingers: stow-pose search at r 0, z_arm 300 (box model). Today's stow (spec.SO100_STOW_Q_RAD) is checked first; then a grid
over shoulder_lift / elbow_flex / wrist_flex / wrist_roll (pan 0) keeps poses with links + fingers >= 5 mm from every robot box
(stage, deck, rest, mast, head envelope, loop, bin, laptop) and ranks them by the overall SO-100 + finger bounding box
(x max = how far it sticks out ahead of the stage, z max = height).  Also reports today's stow bounding box for comparison.
    LF_E=260 LOOP=old python3 lf_stow.py  -> lf_stow_E<E>.json"""
import os, sys, json, itertools
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import lf_model as F
M, B = F.M, F.B
Z = 300.0


def bbox(q, links=None):
    P = B.so_points_world(B.q_from(q), 0.0, Z, stride=3, links=links or B.MOVING_LINKS)
    A = np.vstack(list(P.values()))
    return [round(float(v), 1) for v in (A[:, 0].min(), A[:, 0].max(), A[:, 1].min(), A[:, 1].max(), A[:, 2].min(), A[:, 2].max())]


def run():
    rb = M.robot_boxes(0.0, Z) + M.bin_boxes(114.0, 90.0)
    stow = list(M.spec.SO100_STOW_Q_RAD[:5])
    out = dict(E=F.E, today_stow=dict(q=stow, clear=M.clearance(stow, 0.0, Z, rb, stride=3), bbox=bbox(stow)))
    # today's stow WITHOUT fingers for reference
    keep = F.FP
    F.FP = np.zeros((0, 3))
    out["today_stow_no_fingers_bbox"] = bbox(stow)
    F.FP = keep
    lim = B.LIM
    good = []
    for q2, q3, q4, q5 in itertools.product(np.linspace(lim[1][0], lim[1][1], 13), np.linspace(lim[2][0], lim[2][1], 13),
                                            np.linspace(lim[3][0], lim[3][1], 13), (0.0, 1.5708)):
        q = [0.0, float(q2), float(q3), float(q4), float(q5)]
        c = M.clearance(q, 0.0, Z, rb, stride=8)
        if c[0] < 5.0:
            continue
        bb = bbox(q)
        good.append(dict(q=[round(v, 3) for v in q], clear=[round(c[0], 1), c[1]], bbox=bb))
    # rank: inside the base front (x max <= 395) and above the lidar plane (z min >= 195), lowest top first
    out["all"] = [[g["q"], g["clear"][0], g["bbox"]] for g in good]
    good = [g for g in good if g["bbox"][1] <= 395.0 and g["bbox"][4] >= 195.0]
    good.sort(key=lambda g: g["bbox"][5])
    best = []
    for g in good[:60]:
        c = M.clearance(g["q"], 0.0, Z, rb, stride=2)
        if c[0] >= 5.0:
            g["clear_fine"] = [round(c[0], 1), c[1]]; g["sf_hold"] = M.sf(g["q"], 0.0)
            best.append(g)
        if len(best) >= 8:
            break
    out["n_clear"] = len(good); out["best"] = best
    json.dump(out, open(os.path.join(HERE, f"lf_stow_E{int(F.E)}.json"), "w"), indent=1, default=float)
    print(json.dumps(dict(E=F.E, today=out["today_stow"], today_nofinger_bbox=out["today_stow_no_fingers_bbox"], n=len(good),
                          best=best[:4]), default=float))


if __name__ == "__main__":
    run()
