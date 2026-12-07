import json, sys, os
os.chdir(sys.argv[1])
order=["base","base+basket2","base+basket4","base+elbow0","base+elbow180","cc","cc+basket2","cc+basket4","cc+elbow0","cc+elbow180","cc+elbow0+basket4","cc+gap13+battaft90","cc+gap13+battaft90+elbow0+basket4"]
print(json.dumps(json.load(open("cc.json"))["support_points"]))
for v in order:
    d=json.load(open(v+".json"))
    for p in d["poses"]:
        key=(p["lift"],p["reach"],p["payload"])
        if key not in [(0.3,0.0,0.0),(0.45,0.0,0.5),(0.9,0.0,0.5),(0.975,0.339,0.5)]: continue
        f=p["F_tcp_crit_footprint_N"]; r=p["F_tcp_crit_rock_N"]
        back=min(f[a] for a in ("120","150","180","210","240"))
        c=p["com"]
        print("%-36s z%.3f r%.3f com=(%+.3f,%+.3f,%.3f) fp=%5.1f rock=%5.1f Fmin=%5.1f back=%5.1f rock0=%5.1f down=%s up=%s a_rock=%s a_tip=%s" % (
            v,p["lift"],p["reach"],c[0],c[1],c[2],p["static_margin_footprint_mm"],p["static_margin_rock_mm"],f["min_horizontal"],back,r["0"],f["down"],f["up"],p["a_crit_rock"]["brake_fwd"],p["a_crit_footprint"]["min_any_dir"]))
