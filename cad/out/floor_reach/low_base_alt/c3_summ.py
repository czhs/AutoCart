"""Summarise c3_low_*.json / c3_bin_*.json / c3_chain_*.json (light, read-only).  python3 c3_summ.py"""
import json, glob, collections
for f in sorted(glob.glob("c3_low_*.json")):
    R = json.load(open(f)); print(f"\n== {f}: {sum(r['ok'] for r in R)}/{len(R)} ok")
    for r in R:
        b = r["best"] or {}; le = r.get("lowest_elbow_passing") or {}
        print(f"  face {r['face']:.0f} board {r['board']:.0f} h {r['h']:.0f} d {r['d']:.0f} mid {r['mid']} dy {r['dy']:.0f} kg {r['kg']} "
              f"{'OK ' if r['ok'] else 'NO '} SF {b.get('sf','-')}/{b.get('sf_dyn','-')} {b.get('approach','')} clr {b.get('clear_robot','-')}/{b.get('clear_shelf','-')} "
              f"zmax_over_shelf(best SF) {b.get('link_zmax_over_shelf','-')} lowest-passing {le.get('link_zmax_over_shelf','-')} hw-shelf {r['static_hw_vs_shelf']}")
for f in sorted(glob.glob("c3_bin_*.json")):
    R = json.load(open(f))
    g = collections.defaultdict(list)
    for r in R:
        g[(r["mode"], r["cfg"].get("main_z", 300))].append(r)
    print(f"\n== {f}")
    for k, L in g.items():
        ok = [r for r in L if r["ok"]]; reach = [r for r in L if r["reach"]]
        print(f"  bin {k[0]:5s} main z_arm {k[1]:.0f}: {len(ok)}/{len(L)} ok (SF>=3,dyn>=2), {len(reach)} reachable; ok cells:",
              " ".join(f"({r['x']:.0f},{r['y']:.0f}:{r['best']['sf']})" for r in ok))
for f in sorted(glob.glob("c3_chain_*.json")):
    R = json.load(open(f)); print(f"\n== {f}")
    for r in R:
        b = r["result"] or {}
        print(f"  {r['mode']:5s} spot {r['spot']} board {r['board']:.0f} h {r['h']:.0f} mid {r['mid']}: {'OK' if b.get('ok') else 'FAIL'} "
              f"n {b.get('n')} link {b.get('min_link')} ({b.get('why_link')}) item {b.get('min_item')} ({b.get('why_item')}) SFmin {b.get('min_sf')}/{b.get('min_dyn')} {b.get('fail') or ''}")
