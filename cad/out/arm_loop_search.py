import numpy as np, math, itertools, json, sys, os
from scipy.optimize import minimize
from multiprocessing import Pool
M = 5.0
BOXES = [((154, 248), (-124, -48), (26, 54)), ((236, 290), (-62, -48), (-71, 30.2)), ((246, 274), (-131, -48), (24.2, 30.2)),
         ((249, 271), (-121, -79), (16, 62)), ((158, 198), (-125, -95), (58, 61)), ((236, 247), (-133, -124), (48, 54)), ((190, 244), (-134, -125), (54, 59)),
         ((-130, 400), (-149, -95), (71, 140))]


def pen(p):
    s = 0.0
    for x, y, z in p[2:-2]:
        if z < 16: s += 50 * (16 - z) ** 2
        for (x0, x1), (y0, y1), (z0, z1) in BOXES:
            d = min(x - (x0 - M), (x1 + M) - x, y - (y0 - M), (y1 + M) - y, z - (z0 - M), (z1 + M) - z)
            if d > 0: s += 50 * d * d
    return s


def solve(A, tA, B, tB, L, x0, N=30):
    h = L / N; tA = np.array(tA, float) / np.linalg.norm(tA); tB = np.array(tB, float) / np.linalg.norm(tB)
    A = np.array(A, float); B = np.array(B, float); P1 = A + h * tA; Pn = B - h * tB; Mf = N - 3
    pts = lambda x: np.vstack([A, P1, x.reshape(Mf, 3), Pn, B])

    def f(x):
        q = pts(x); d2 = q[2:] - 2 * q[1:-1] + q[:-2]; return (d2 ** 2).sum() + pen(q)
    cons = {'type': 'eq', 'fun': lambda x: (np.linalg.norm(np.diff(pts(x), axis=0), axis=1) - h)[1:-1]}
    r = minimize(f, x0, constraints=[cons], method='SLSQP', options=dict(maxiter=400, ftol=1e-9))
    q = pts(r.x); R = []
    for i in range(1, len(q) - 1):
        a, b, c = q[i - 1], q[i], q[i + 1]; ar = np.linalg.norm(np.cross(b - a, c - a)) / 2
        R.append(1e9 if ar < 1e-9 else np.linalg.norm(b - a) * np.linalg.norm(c - b) * np.linalg.norm(a - c) / (4 * ar))
    return q, min(R), pen(q), r.fun


def inits(A, tA, B, tB, L, N=30):
    h = L / N; tA = np.array(tA, float) / np.linalg.norm(tA); tB = np.array(tB, float) / np.linalg.norm(tB)
    A = np.array(A, float); B = np.array(B, float); P1 = A + h * tA; Pn = B - h * tB; Mf = N - 3
    t = np.linspace(0, 1, Mf + 2)[1:-1]; out = []
    for bulge in ([0, 0, 0], [0, -L / 4, 0], [0, -L / 4, L / 6], [L / 5, -L / 5, 0], [-L / 5, -L / 5, 0]):
        mid = (P1 + Pn) / 2 + (tA - tB) / 2 * L / 4 + np.array(bulge)
        out.append(np.array([(1 - u) ** 2 * P1 + 2 * u * (1 - u) * mid + u * u * Pn for u in t]).ravel())
    return out


def Bpt(th, rb, off, z):
    a = math.radians(-th); ca, sa = math.cos(a), math.sin(a)
    return (260 + rb * ca - off * sa, -110 + rb * sa + off * ca, z)


def evalcfg(cfg):
    A, tA, bz, L, rb, off = cfg; res = []; prev = None
    for th in range(0, 181, 15):
        B = Bpt(th, rb, off, bz); best = None
        x0s = inits(A, tA, B, (0, 0, -1), L) + ([prev[2:-2].ravel()] if prev is not None else [])
        for x0 in x0s:
            q, R, pn, fun = solve(A, tA, B, (0, 0, -1), L, x0)
            if best is None or fun < best[3]: best = (q, R, pn, fun)
        prev = best[0]; res.append((th, round(float(best[1]), 1), round(float(best[2]), 2)))
    ok = max(r[2] for r in res) < 0.05
    return dict(cfg=cfg, minR=min(r[1] for r in res) if ok else -1, R=[r[1] for r in res], maxpen=max(r[2] for r in res))


if __name__ == "__main__":
    cfgs = []
    for Ay, tA, bz, L, (rb, off) in itertools.product((-130, -142), ((1, -0.5, -1), (1, -1, -1), (0.5, -1, -1), (0, -1, -1), (1, -1, 0)), (22, 28, 34), (110, 125, 140), ((60, 26), (50, 26))):
        cfgs.append(((250, Ay, 56), tA, bz, L, rb, off))
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 8) as p:
        out = p.map(evalcfg, cfgs)
    out.sort(key=lambda d: -d["minR"])
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_loop_search.json"), "w"))
    for d in out[:15]: print(d)
