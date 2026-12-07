"""Summarise elev.py results: python summ.py results_*.json [--robot BASE] -> pass maps (markdown) + json."""
import json
import re
import sys
from collections import defaultdict

PAT = re.compile(r"elev_(in|out)_(up|down|flush)_y([+-]\d+)_v([\d.]+)_mu([\d.]+)_(direct|square)(?:_r([+-]\d+))?"
                 r"(?:_tyre([\d.]+))?(_stop)?(_retry)?__(.+)$")


def parse(n):
    m = PAT.match(n)
    d, w, y, v, mu, beh, resid, tyre, stop, retry, robot = m.groups()
    return dict(dir=d, world=w, yaw=int(y), v=float(v), mu=float(mu), beh=beh, resid=int(resid) if resid else None,
                tyre=float(tyre) if tyre else None, stop=bool(stop), retry=bool(retry), robot=robot)


def cell(r):
    if r.get("error"):
        return "E"
    if r["passed"]:
        mk = r.get("marks") or {}
        return "p" if (mk.get("v_min_crossing") is not None and mk["v_min_crossing"] < 0.03) else "P"
    fc = {c["check"] for c in r.get("failed_checks", [])}
    mk = r.get("marks") or {}
    if "no_tip" in fc:
        return "T"
    if mk.get("outcome") == "stall":
        return "S"
    if "reach_goal" in fc:
        return "X"
    if any(c.startswith("no_wall") for c in fc):
        return "W"
    return "F"


def load(paths):
    rows = []
    for p in paths:
        rows += json.load(open(p))
    out = []
    for r in rows:
        r.update(parse(r["name"]))
        r["cell"] = cell(r)
        out.append(r)
    return out


def table(rows, title, key_rows, yaws=(-30, -15, -10, -5, 0, 5, 10, 15, 30), vs=(0.15, 0.20, 0.25, 0.30, 0.35)):
    by = defaultdict(dict)
    for r in rows:
        by[tuple(r[k] for k in key_rows)][(r["yaw"], r["v"])] = r["cell"]
    lines = [f"**{title}**", "", "| " + " / ".join(key_rows) + " | " + " | ".join(f"{y:+d}°" for y in yaws) + " |",
             "|---|" + "---|" * len(yaws)]
    for k in sorted(by, key=str):
        cells = []
        for y in yaws:
            cells.append("".join(by[k].get((y, v), ".") for v in vs))
        lines.append("| " + " ".join(str(x) for x in k) + " | " + " | ".join(f"`{c}`" for c in cells) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    paths = [a for a in sys.argv[1:] if a.endswith(".json")]
    rows = load(paths)
    robots = sorted({r["robot"] for r in rows})
    for rb in robots:
        rr = [r for r in rows if r["robot"] == rb]
        print(table(rr, rb, ("dir", "world", "mu", "beh", "tyre", "stop", "retry", "resid")))
        print()
