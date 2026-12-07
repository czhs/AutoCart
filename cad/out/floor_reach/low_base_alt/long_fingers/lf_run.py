"""Run ../../arm_reach_down/reach.py jobs (mount 'up' = today's platform) with the long-finger patch (lf_model).
    LF_E=220 LOOP=old NP=20 python3 lf_run.py <suite> [<suite> ...]   -> lf_E<E>_<suite>_<LOOP>.json
Suites: reach.py's (shelf_low, shelf_tol, shelf_high, table, bin, bin120, quick) + 'shelf_dock' (low board, face 410/425,
lateral docking error dy +-40) + 'bin_quick' (6 corner/centre cells).
LOOP=old: today's stage service loop (-Y face, sags over the bin); LOOP=new: the pending basket_feet re-route (+Y side).
"""
import os, sys, json, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "..", "arm_reach_down"))
from concurrent.futures import ProcessPoolExecutor
import reach


def _init():
    import lf_model
    reach._M["M"] = lf_model.M


def job(a):
    if "M" not in reach._M:
        _init()
    return reach.job(a)


def suite(name):
    if name == "shelf_dock":
        J = []
        for b in (25.0, 50.0):
            for h in (50.0, 120.0):
                for d in (60.0, 100.0):
                    for sh, dy in ((-10.0, 0.0), (5.0, 0.0), (0.0, 40.0), (0.0, -40.0)):
                        J.append(("up", "shelf", dict(board=b, h=h, d=d, shift=sh, dy=dy)))
        return J
    if name == "bin_quick":
        return [("up", "bin", dict(x=x, y=y, h=50.0)) for x, y in ((110.0, -175.0), (300.0, -175.0), (110.0, -55.0),
                                                                    (300.0, -55.0), (190.0, -115.0), (230.0, -85.0))]
    if name == "bin_feet":       # pending basket_feet proposal geometry: floor 230, walls 40
        return [("up", "bin", dict(x=x, y=y, h=50.0, F=230.0, depth=40.0)) for y in (-175.0, -145.0, -115.0, -85.0, -55.0)
                for x in (110.0, 150.0, 190.0, 230.0, 270.0, 300.0)]
    if name == "bin_cut40":      # bin on the drawer (floor 114) with walls cut to 40 mm (rim 154)
        return [("up", "bin", dict(x=x, y=y, h=50.0, depth=40.0)) for y in (-175.0, -145.0, -115.0, -85.0, -55.0)
                for x in (110.0, 150.0, 190.0, 230.0, 270.0, 300.0)]
    return reach.suite(name, ["up"])


if __name__ == "__main__":
    E = os.environ.get("LF_E", "220"); lp = os.environ.get("LOOP", "new")
    for name in sys.argv[1:]:
        J = suite(name); t0 = time.time()
        with ProcessPoolExecutor(int(os.environ.get("NP", "8")), initializer=_init) as ex:
            res = list(ex.map(job, J, chunksize=1))
        fn = os.path.join(HERE, f"lf_E{E}_{name}_{lp}.json")
        json.dump(res, open(fn, "w"), indent=0, default=float)
        n_ok = sum(1 for r in res if r.get("ok"))
        n_sf = 0
        for r in res:
            if not r.get("ok"):
                continue
            pl_sf = r["sf"] if (r.get("task") != "shelf" or r.get("d", 0) <= 100) else r["sf05"]
            n_sf += pl_sf["static"] >= 3.0 and pl_sf["dyn"] >= 2.0
        print(f"== E{E} {name} LOOP={lp}: geom {n_ok}/{len(J)}, +SF {n_sf}/{len(J)}, {time.time() - t0:.0f} s -> {fn}", flush=True)
        for r in res:
            keys = {k: r[k] for k in ("board", "h", "d", "mid", "shift", "dy", "x", "y", "T", "edge", "F", "depth") if k in r}
            if r.get("ok"):
                print(f"   {keys} OK {r['approach']:>12} r {r['r']:6.1f} z {r['z_arm']:6.1f} SF.25 {r['sf']['static']:.2f}/{r['sf']['dyn']:.2f} "
                      f"SF.05 {r['sf05']['static']:.2f}/{r['sf05']['dyn']:.2f} clr {r['clear_robot'][0]}/{r['clear_env'][0]} [{r['clear_env'][1]}]", flush=True)
            else:
                print(f"   {keys} FAIL n_ik {r['n_ik']} rej {r.get('reject')}", flush=True)
