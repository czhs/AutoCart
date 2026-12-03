"""Concept 1, basket variant "C1-Y": the owned bin moved OFF the -Y drawer to the +Y side of the stage, beside it, so the lowered
stage / spine / drag chain never pass over basket contents.  Bin x 85..325, y -30..140 (same 240 x 170 floor), floor top z 195
(bin bottom 191 > lidar plane 185), walls cut to 40 (rim 235).  Box model (same thresholds as cover_c1.py / shelf_pick.py).
Pool uses the 'spawn' context: every worker re-imports this module, so the patch below is applied in each worker
(forking after OCC/c1model is loaded in the parent deadlocked the workers).
    BINY_FLOOR=195 ITEM_H=50 python3 binY.py cover      -> cover_c1Y_f<F>_h<H>.json
    BINY_FLOOR=195 python3 binY.py low                  -> shelf_pick_lowY_f<F>.json  (hard low-board cases with the moved bin)"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import c1model as M
FLOOR = float(os.environ.get("BINY_FLOOR", "195"))
M.BIN_FLOOR = FLOOR
Y0, Y1 = -30.0, 140.0


def bin_boxes():
    x0, x1 = 85.0, 325.0; t = 3.0; zb = M.BIN_FLOOR - 4.0; zt = M.BIN_FLOOR + M.BIN_WALL_H
    return [("bin wall -X", (x0 - t, x0, Y0 - t, Y1 + t, zb, zt)), ("bin wall +X", (x1, x1 + t, Y0 - t, Y1 + t, zb, zt)),
            ("bin wall -Y", (x0, x1, Y0 - t, Y0, zb, zt)), ("bin wall +Y", (x0, x1, Y1, Y1 + t, zb, zt)),
            ("bin floor", (x0, x1, Y0, Y1, zb, M.BIN_FLOOR))]


M.bin_boxes = bin_boxes
import shelf_pick as S
import cover_c1 as C
C.YS = [Y0 + 25.0, Y0 + 55.0, Y0 + 85.0, Y0 + 115.0, Y1 - 25.0]
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor

if __name__ == "__main__":
    which = sys.argv[1]
    if which == "cover":
        h = float(os.environ.get("ITEM_H", "50"))
        jobs = [(x, y, h) for y in C.YS for x in C.XS]
        with ProcessPoolExecutor(int(os.environ.get("NP", "6")), initializer=S._init, mp_context=mp.get_context("spawn")) as ex:
            res = list(ex.map(C.cell, jobs))
        json.dump(res, open(os.path.join(HERE, f"cover_c1Y_f{int(FLOOR)}_h{int(h)}.json"), "w"), indent=0)
        print(f"== C1-Y bin floor {FLOOR:.0f} (rim {FLOOR + 40:.0f}), item {h:.0f}: {sum(c['ok'] for c in res)}/{len(res)}; "
              f"static SF>=3 @0.25kg: {sum(1 for c in res if c['ok'] and c['sf_static'] >= 3)}")
        for c in res:
            print(c, flush=True)
    else:
        FS = [(420.0, -10.0), (420.0, 0.0), (420.0, 15.0), (370.0, 0.0)]
        jobs = [(b, h, d, s, zr, None, fn) for zr in (120.0,) for b in (25.0, 50.0) for h in (50.0, 120.0)
                for d in (50.0, 100.0, 150.0) for fn, s in FS]
        with ProcessPoolExecutor(int(os.environ.get("NP", "6")), initializer=S._init, mp_context=mp.get_context("spawn")) as ex:
            res = list(ex.map(S.case, jobs))
        json.dump(res, open(os.path.join(HERE, f"shelf_pick_lowY_f{int(FLOOR)}.json"), "w"), indent=0)
        for r in res:
            print({k: r.get(k) for k in ("board", "h", "d", "face", "z_ref", "reach", "ok", "approach", "r", "sf_static", "sf_dyn",
                                          "clear_min", "stage_robot", "headroom_used_over_board", "jaw_lowest_z", "why")}, flush=True)
