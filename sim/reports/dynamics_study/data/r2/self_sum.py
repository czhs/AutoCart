import json, glob, os, sys
R = os.path.expanduser("~/autocart/runs/dynamics/r2/self")
for v in sorted(os.listdir(R)):
    f = glob.glob(f"{R}/{v}/results_*.json")
    if not f: continue
    print("=====", v)
    for r in sorted(json.load(open(f[0])), key=lambda r: r["name"]):
        mk = r["marks"]
        print("%-46s tip=%-5s maxtilt=%5.1f final=%5.1f peakN=%s trip=%s stall=%s err=%s" % (
            r["name"][5:], r["tipped"], r["max_tilt_deg"] or 0, mk.get("final_tilt_deg") or 0,
            mk.get("snag_peak_N", mk.get("board_peak_N")), mk.get("guard_trip_s"), bool(mk.get("lift_stall")), bool(r["error"])))
