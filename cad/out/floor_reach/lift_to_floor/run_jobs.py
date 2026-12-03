"""Reduced job lists for the shared (loaded) remotes.  python3 run_jobs.py high -> shelf_pick_high.json (0.80 m board; z_ref
H-110/-80/-50, i.e. z_arm C1a 870-930 / C1b 810-870; faces 420-10, 420+15, 370-10)."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import shelf_pick as S
from concurrent.futures import ProcessPoolExecutor
if __name__ == "__main__":
    which = sys.argv[1]
    FS = [(420.0, -10.0), (420.0, 15.0), (370.0, -10.0)]
    jobs = [(800.0, h, d, s, 800.0 + dz, None, fn) for dz in (-110.0, -80.0, -50.0) for h in (50.0, 120.0)
            for d in (50.0, 100.0, 150.0) for fn, s in FS]
    with ProcessPoolExecutor(int(os.environ.get("NP", "3")), initializer=S._init) as ex:
        res = list(ex.map(S.case, jobs))
    json.dump(res, open(os.path.join(HERE, "shelf_pick_high.json"), "w"), indent=0)
    for r in res:
        print({k: r.get(k) for k in ("board", "h", "d", "face", "z_ref", "reach", "ok", "approach", "r", "sf_static", "sf_dyn",
                                      "clear_min", "stage_shelf", "why")}, flush=True)
