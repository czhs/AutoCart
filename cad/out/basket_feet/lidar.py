"""Lidar scan-plane (z 185, lidar at (0, 234)) blocking: today's bin (z 110..204 spans the plane) vs the bin raised on 4 corner
feet (bin bottom above the plane; only the feet cross it). Same arc method as base.py lidar_clear_arc."""
import math, json, os
L = (0.0, 234.0)
MAST = ((-215.0, -125.0), (-190.0, -60.0))


def arc(rect):
    (xa, xb), (ya, yb) = rect
    a = [math.degrees(math.atan2(y - L[1], x - L[0])) for x in (xa, xb) for y in (ya, yb)]
    return min(a), max(a)


def merged(rects):
    m = []
    for a, b in sorted(arc(r) for r in rects):
        if m and a <= m[-1][1]:
            m[-1][1] = max(m[-1][1], b)
        else:
            m.append([a, b])
    return m


def run(foot=30.0):
    xo, yo = (82.0, 328.0), (-203.0, -27.0)
    feet = [((x, x + foot), (y, y + foot)) for x in (xo[0], xo[1] - foot) for y in (yo[0], yo[1] - foot)]
    today = merged([(xo, (-206.0, -27.0)), MAST])
    raised = merged(feet + [MAST])
    f = lambda m: round(360 - sum(b - a for a, b in m), 1)
    return dict(today=dict(intervals=[[round(a, 1), round(b, 1)] for a, b in today], clear_deg=f(today)),
                raised_on_feet=dict(foot_mm=foot, intervals=[[round(a, 1), round(b, 1)] for a, b in raised], clear_deg=f(raised)))


if __name__ == "__main__":
    out = run()
    print(json.dumps(out, indent=1))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lidar_results.json"), "w"), indent=1)
