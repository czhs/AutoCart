"""Table / shelf-board PLACE reach per platform option (simplify/arm_platform.md, unload).
Item (h 50 / 120) released top-down (or leaning 30 deg forward) with its bottom 5 mm over a table top T (720 / 760), placed d
(100 / 175 / 250 mm) in from the table edge. For every feasible arm pose the script finds how far the table edge may stay
OUT from the robot: links and every platform / robot box between T-110 (apron) and T+10 must be in front of the edge.
'edge x' is the table-edge position in the robot frame (x right; base side rail x 200, bin outer wall x 328):
edge x >= 338 means a closed-front cabinet / counter works; smaller means the robot must roll its bin + base under the table top.
    PYTHONDONTWRITEBYTECODE=1 python3 table_place.py OPT [OPT ...]"""
import sys, os, json
from concurrent.futures import ProcessPoolExecutor
import unload_reach_study as U

if __name__ == "__main__":
    allres = {}
    for opt in sys.argv[1:]:
        fx = opt not in ("A", "B")
        pans = [U.fixed(opt)[0]] if fx else [380.0, 330.0, 280.0]
        dl = U.fixed(opt)[1] if fx else 132.0
        jobs = [(opt, T, h, k, z, tilt, pan) for T in (720.0, 760.0) for h in (50.0, 120.0) for k in range(60, 261, 20)
                for z in sorted({max(300.0, min(960.0, T + dzb - dl)) for dzb in (-40.0, 10.0, 60.0, 120.0)}) for tilt in (0.0, 30.0)
                for pan in pans]
        with ProcessPoolExecutor(5) as ex:
            res = list(ex.map(U.table_pose, jobs))
        rows = []
        for j, r_ in zip(jobs, res):
            if r_ is not None:
                r_.update(T=j[1], h=j[2]); rows.append(r_)
        allres[opt] = rows
        print(f"== {opt}", flush=True)
        for T in (720.0, 760.0):
            for h in (50.0, 120.0):
                line = []
                for d in (100.0, 175.0, 250.0):
                    out = {}
                    for thr in (3.0, 2.5):
                        c = [(t["pan"] + t["k"] - d, t) for t in rows if t["T"] == T and t["h"] == h and t["sf"] >= thr
                             and t["pan"] + t["k"] - d >= t["edge_lb"]]
                        out[thr] = max(c, key=lambda v: v[0]) if c else None
                    f = lambda v: "none" if v is None else f"{v[0]:.0f}"
                    line.append(f"d{int(d)}: edge x<= {f(out[3.0])} @SF3 / {f(out[2.5])} @SF2.5")
                print(f"   T{int(T)} h{int(h)}  " + " | ".join(line), flush=True)
        json.dump(allres, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "table_place_results.json"), "w"), indent=0)
