import json, glob, os, csv
R = os.path.expanduser("~/autocart/runs/dynamics/r2/terrain")
out = {}
def smooth_peak(path, n=5):
    try:
        rows = list(csv.DictReader(open(path)))
    except Exception:
        return None
    L = [abs(float(r["left_wheel_joint_force"])) for r in rows]
    Rr = [abs(float(r["right_wheel_joint_force"])) for r in rows]
    best = 0.0
    for arr in (L, Rr):
        for i in range(len(arr) - n):
            best = max(best, sum(arr[i:i + n]) / n)
    return round(best, 3)
for v in sorted(os.listdir(R)):
    fs = glob.glob(f"{R}/{v}/results_*.json")
    if not fs: continue
    rows = json.load(open(fs[0]))
    o = {}
    for r in rows:
        n = r["name"]; mk = r["marks"]; ex = r.get("extras") or {}
        pk = max((ex.get(s) or {}).get("peak_Nm", 0) for s in ("left", "right"))
        ilim = max((ex.get(s) or {}).get("ilim_longest_s", 0) for s in ("left", "right"))
        o[n] = dict(goal=bool(mk.get("goal_reached")), lowtrac=mk.get("lowtrac_max_s"), air=r.get("drive_wheel_airborne_max_episode_s"),
                    peak=pk, peak50=smooth_peak(f"{R}/{v}/{n}/timeseries.csv"), ilim_s=ilim, nod=mk.get("nod_max_deg"),
                    lidar=mk.get("lidar_floor_hit_m"), t_cross=mk.get("t_cross"), batt=ex.get("battery_peak_A"), walls=[c for c in (r.get("checks") or []) if "coll" in str(c)][:1])
    out[v] = o
json.dump(out, open(os.path.expanduser("~/autocart/runs/dynamics/r2/terrain_summary.json"), "w"), indent=1)
for v, o in out.items():
    print("=====", v, len(o))
    for n in sorted(o):
        x = o[n]
        print("%-44s goal=%d lowtrac=%5s air=%5s peak=%5.2f p50=%5s ilim=%4s nod=%5s lidar=%5s" % (n[4:], x["goal"], x["lowtrac"], x["air"], x["peak"], x["peak50"], x["ilim_s"], x["nod"], x["lidar"]))
