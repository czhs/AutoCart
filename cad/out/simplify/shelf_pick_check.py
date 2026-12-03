"""Shelf PICK/PLACE reach for a fixed mount (simplify/arm_platform.md): a 120 mm can on the low (350) / high (850) board,
TCP 20 mm under its top (board + 100), 100 / 150 mm behind the shelf face, top-down or leaning 30 deg. Same machinery as
table_place.py (the board is a 'table' whose edge is the shelf face); reports the largest shelf-face x the robot can dock at.
    PYTHONDONTWRITEBYTECODE=1 python3 shelf_pick_check.py OPT [OPT ...]"""
import sys
from concurrent.futures import ProcessPoolExecutor
import unload_reach_study as U

if __name__ == "__main__":
    for opt in sys.argv[1:]:
        fx = opt not in ("A", "B")
        pans = [U.fixed(opt)[0]] if fx else [380.0]
        dl = U.fixed(opt)[1] if fx else 132.0
        jobs = [(opt, T, 115.0, k, z, tilt, pan) for T in (350.0, 850.0) for k in range(100, 241, 10)
                for z in sorted({max(300.0, min(960.0, T + dzb - dl)) for dzb in (-60.0, -20.0, 20.0, 82.0, 120.0)})
                for tilt in (0.0, 30.0) for pan in pans]
        with ProcessPoolExecutor(8) as ex:
            res = list(ex.map(U.table_pose, jobs))
        print(f"== {opt}", flush=True)
        for T in (350.0, 850.0):
            for d in (100.0, 150.0):
                for thr in (3.0, 2.5):
                    c = [(j[6] + r["k"] - d, r) for j, r in zip(jobs, res) if r and j[1] == T and r["sf"] >= thr
                         and j[6] + r["k"] - d >= r["edge_lb"]]
                    b = max(c, key=lambda v: v[0]) if c else None
                    print(f"   board {int(T)} depth {int(d)} SF>={thr}: " + ("none" if b is None else
                          f"face x <= {b[0]:.0f} (k {b[1]['k']}, z_arm {b[1]['z_arm']}, tilt {b[1]['tilt']}, sf {b[1]['sf']}, face lower bound {b[1]['edge_lb']})"), flush=True)
