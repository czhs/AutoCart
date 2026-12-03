"""CONCEPT 2 driver: reach.job() suites for the side-shifted DROP mounts, with the docking offset aligned to the pan line.
    PYTHONDONTWRITEBYTECODE=1 NP=8 python3 run_c2.py <suite> <mount> [<mount> ...]
Suites:
  sg      : low boards 25/50 + high 800, items 50/120, d 60/100/150, grasp cap 60 mm over the board, dy = DY (robot docks with the
            item on the SO-100 pan line; software offset) AND dy = 0 (today's docking)
  sgtol   : sg cases at d 60/100 with face shift -10/+15 mm (docking band) and dy = DY +- 20 (lateral dock error)
  sga     : sg with dy = DY only
  table   : T 720/760, edge 340/420, d 100/200, dy = DY
  bin/bin120 : as reach.py (today's bin, floor 114, 90 mm walls)
  binf    : 30 cells, 50 mm item, basket on the proposed feet (floor 230, 40 mm walls)
  mid     : low board 25/50 with a board at z 350 above (300 mm opening), dy = DY
Writes res_c2_<suite>_<mounts>.json and prints the reach.py summary line per job.
"""
import os, sys, json
import multiprocessing as mp
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import reach


def jobs(name, m):
    DY = reach.parse_mount(m).get("DY", 0.0)
    J = []
    if name == "sg":
        for dy in sorted({DY, 0.0}):
            for b in (25.0, 50.0, 800.0):
                for h in (50.0, 120.0):
                    for d in (60.0, 100.0, 150.0):
                        J.append((m, "shelf", dict(board=b, h=h, d=d, gmax=60.0, dy=dy)))
    elif name == "sga":        # sg with the aligned docking only (dy = DY)
        for b in (25.0, 50.0, 800.0):
            for h in (50.0, 120.0):
                for d in (60.0, 100.0, 150.0):
                    J.append((m, "shelf", dict(board=b, h=h, d=d, gmax=60.0, dy=DY)))
    elif name == "sgtol":
        for b in (25.0, 800.0):
            for h in (50.0, 120.0):
                for d in (60.0, 100.0):
                    for sh, ddy in ((-10.0, 0.0), (15.0, 0.0), (0.0, -20.0), (0.0, 20.0)):
                        J.append((m, "shelf", dict(board=b, h=h, d=d, gmax=60.0, dy=DY + ddy, shift=sh)))
    elif name == "table":
        for T in (720.0, 760.0):
            for e in (340.0, 420.0):
                for d in (100.0, 200.0):
                    J.append((m, "table", dict(T=T, edge=e, d=d, dy=DY)))
    elif name == "binf":       # basket on the PROPOSED feet (floor 230, walls cut to 40 mm, rim 270; basket_feet/REPORT.md)
        for y in (-175.0, -145.0, -115.0, -85.0, -55.0):
            for x in (110.0, 150.0, 190.0, 230.0, 270.0, 300.0):
                J.append((m, "bin", dict(x=x, y=y, h=50.0, F=230.0, depth=40.0)))
    elif name == "mid":
        for b in (25.0, 50.0):
            for h in (50.0, 120.0):
                for d in (60.0, 100.0, 150.0):
                    J.append((m, "shelf", dict(board=b, h=h, d=d, gmax=60.0, dy=DY, mid=350.0)))
    else:
        J = reach.suite(name, [m])
    return J


if __name__ == "__main__":
    name = sys.argv[1]; mounts = sys.argv[2:]
    J = [j for m in mounts for j in jobs(name, m)]
    ctx = mp.get_context("spawn")
    with ctx.Pool(int(os.environ.get("NP", "8")), initializer=reach._init) as pool:
        res = pool.map(reach.job, J, chunksize=1)
    json.dump(res, open(os.path.join(HERE, f"res_c2_{name}_{'_'.join(mounts)}.json"), "w"), indent=0, default=float)
    for r in res:
        keys = {k: r[k] for k in ("board", "h", "d", "dy", "mid", "shift", "x", "y", "T", "edge") if k in r}
        if r.get("ok"):
            print(f"{r['mount']:>12} {keys} OK {r['approach']:>12} r {r['r']:6.1f} z {r['z_arm']:6.1f} SF0.25 {r['sf']['static']:.2f}/{r['sf']['dyn']:.2f} "
                  f"({r['sf']['sj'][:6]}) SF0.05 {r['sf05']['static']:.2f}/{r['sf05']['dyn']:.2f} clr {r['clear_robot'][0]}/{r['clear_env'][0]} [{r['clear_env'][1]}]", flush=True)
        else:
            print(f"{r['mount']:>12} {keys} FAIL (n_ik {r['n_ik']}) rejects {r.get('reject')}", flush=True)
