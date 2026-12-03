"""Quick view study for simplify/camera_head.md (2026-11-23, unload update). Pure numpy, reads spec.py only.
Fixed C270 (portrait, 640x480: H 34.7 x V 45.3 deg) at the rev3.5 pan-0 optical centre (-128, -55, 1202), view +X, tilt T.
Targets: shelf grasp tags (board top + 60, depth 50/100/150) and the place spots (board top, 100..250 in) at face distances
420 (today), 380 (arm_platform C look pose) and 230 (arm_platform C docked); a 0.72-0.76 m TABLE edge and place spots 100..250 in;
the basket floor / rim (any pan). Whole 60 mm tag in frame for tags; point in frame for surfaces.
    PYTHONDONTWRITEBYTECODE=1 python3 camera_head_unload_view.py"""
import os, sys, math, json
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src"))
import spec

O = np.array([-128.0, -55.0, 1202.0])
HF, VF = 34.7, 45.3
TAG = 60.0
Y = spec.ARM_Y
LO, HI = spec.SHELF["board_top_z"]


def ang(p, tilt, pan=0.0):
    d = np.array(p, float) - O
    az = math.degrees(math.atan2(d[1], d[0])) - pan
    el = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
    return el - tilt, az, float(np.linalg.norm(d)), el


def inframe(p, tilt, half_tag=True):
    dv, az, dist, el = ang(p, tilt)
    h = math.degrees(math.atan2(TAG / 2, dist)) if half_tag else 0.0
    return min(VF / 2 - abs(dv) - h, HF / 2 - abs(az) - h)        # margin deg (>= 0 = in frame)


res = {}
for face in (420.0, 380.0, 230.0):
    for tilt in (-40.0, -45.0, -50.0):
        k = f"face{int(face)}_tilt{int(tilt)}"
        r = {}
        tags = [(b, d, (face + d, Y, z + 60.0)) for b, z in (("low", LO), ("high", HI)) for d in (50.0, 100.0, 150.0)]
        m = {f"{b}_d{int(d)}": round(inframe(p, tilt), 1) for b, d, p in tags}
        r["shelf_tags_margin_deg"] = m
        r["shelf_tags_ok"] = f"{sum(v >= 0 for v in m.values())}/6"
        for name, zt in (("table720", 720.0), ("table760", 760.0), ("low_board", LO), ("high_board", HI)):
            pts = {f"edge": (face, Y, zt)}
            pts.update({f"in{int(i)}": (face + i, Y, zt) for i in (100.0, 175.0, 250.0)})
            r[name + "_margin_deg"] = {kk: round(inframe(p, tilt, False), 1) for kk, p in pts.items()}
        res[k] = r

# basket: pan does not change elevation, so the question is only which tilt sees which part of the bin FLOOR (z 114)
bx, by, bz = spec.BASKET["x"], spec.BASKET["y"], spec.BASKET["z"]
floor_z = 114.0
pts = [(x, yy) for x in np.linspace(*bx, 25) for yy in np.linspace(*by, 25)]
els = [math.degrees(math.atan2(floor_z - O[2], math.hypot(x - O[0], yy - O[1]))) for x, yy in pts]
rim = max(math.degrees(math.atan2(bz[1] - O[2], math.hypot(x - O[0], yy - O[1]))) for x, yy in pts)
cov = {}
for t in (-40, -45, -50, -60, -70):
    lo, hi = t - VF / 2, t + VF / 2
    cov[str(t)] = f"{100.0 * sum(lo <= e <= hi for e in els) / len(els):.0f} % of the floor grid (elevation only, no occlusion)"
res["basket"] = dict(floor_elev_range_deg=[round(min(els), 1), round(max(els), 1)], far_rim_elev_deg=round(rim, 1),
                     floor_coverage_by_tilt=cov,
                     note="pan does not change elevation; the shelf-side tags need tilt >= ~-45 (high board), so no single tilt sees both; "
                          "the SO-100 base/deck and the arm spine sit directly above the bin and occlude it from the mast top anyway")
print(json.dumps(res, indent=1))
json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_head_unload_view.json"), "w"), indent=1)
