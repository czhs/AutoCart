"""CONCEPT 3 hand-off window: where can a small printed TRANSFER TRAY sit so that BOTH the helper (placing) and the main arm
(picking, today's mount, r / z_arm free) reach it with static SF >= 3 / dynamic >= 2 (0.25 kg, 50 mm item, straight lift-out)?
Pad 100 x 90 outer centred on the cell, TRAY_WALL lip (default 12 mm), floor z F.   python3 c3_handoff.py CFG [workers] -> c3_handoff_<CFG>.json"""
import os, sys, json, time
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import c3_study as S
import c3_tray as T
WALL = float(os.environ.get("TRAY_WALL", "12"))   # a flat PAD with a 12 mm lip (35 mm walls: the jaws / wrist camera clip them)


def job(a):
    who, cfg, cx, cy, F = a
    m = S.M(); m.TRAY.update(x=(cx - 50.0, cx + 50.0), y=(cy - 45.0, cy + 45.0), floor=F, wall=WALL)
    r = T.helper_job((cfg, -1.625, cx, cy, 50.0)) if who == "helper" else T.main_job((cfg, -1.625, cx, cy, 50.0))
    r.update(who=who, cx=cx, cy=cy, floor=F)
    return r


if __name__ == "__main__":
    cfg = S.cfg_of(sys.argv[1]); nw = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    who = sys.argv[3].split(",") if len(sys.argv) > 3 else ["helper", "main"]
    jobs = [(w, cfg, cx, cy, F) for w in who for cx in (330.0, 350.0) for cy in (-10.0, 10.0) for F in (205.0, 230.0)]
    t0 = time.time()
    with ProcessPoolExecutor(nw) as ex:
        res = list(ex.map(job, jobs, chunksize=1))
    json.dump(res, open(os.path.join(HERE, f"c3_handoff_{'_'.join(who)}_{sys.argv[1]}_wall{WALL:.0f}.json"), "w"), indent=0)
    for r in res:
        b = r["best"] or {}
        print(f"{r['who']:6s} cell ({r['cx']:.0f},{r['cy']:.0f}) floor {r['floor']:.0f}: {'OK' if r['ok'] else '--'} SF {b.get('sf','-')}/{b.get('sf_dyn','-')}", flush=True)
    print(f"== handoff {time.time() - t0:.0f} s")
