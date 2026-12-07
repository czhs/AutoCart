#!/usr/bin/env python3
"""Monte Carlo summary: mc_summary.py DIR [--json out.json] -> markdown on stdout.
Per scenario: pass rate (Wilson 95 % interval), failed checks, item outcomes (why items were skipped = the phase that
failed), order time, lateral error of the item at GRIP (vs the open-gap aim), localisation error, real-time factor."""
import argparse
import collections
import json
import math
import os
import statistics as st


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def pct(v, q):
    v = sorted(v)
    if not v:
        return None
    i = min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))
    return v[i]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    groups = collections.defaultdict(list)
    for d in sorted(os.listdir(a.dir)):
        f = os.path.join(a.dir, d, 'result.json')
        if not os.path.exists(f):
            continue
        r = json.load(open(f))
        pert = {}
        pf = os.path.join(a.dir, d, 'pert.json')
        if os.path.exists(pf):
            pert = json.load(open(pf))
        r['_pert'] = pert
        r['_dir'] = d
        groups['%s%s' % (r.get('job'), '' if r.get('person_mode', 'ideal') == 'ideal' else '@' + r['person_mode'])].append(r)
    out = {}
    print('| scenario | runs | pass | rate (95 % CI) | runs with RTF >= 0.9: pass / n (95 % CI) | failed checks (count) '
          '| item outcomes | order s median [min-max] | grip lateral err mm: mean / sd / max abs | loc err max m '
          '(worst run) | RTF min |')
    print('|---|---|---|---|---|---|---|---|---|---|---|')
    for g, rs in sorted(groups.items()):
        n = len(rs)
        ok = [r for r in rs if r.get('pass')]
        # a run whose sim fell below 0.9 x real time (another user's jobs on the shared machine) is not evidence
        # about the robot: counted separately
        valid = [r for r in rs if r.get('rtf') and min(r['rtf']) >= 0.9]
        ok_valid = [r for r in valid if r.get('pass')]
        infra = [r for r in rs if 'stack not ready' in (r.get('error') or '')]
        fails = collections.Counter()
        for r in rs:
            for k, v in (r.get('checks') or {}).items():
                if not v:
                    fails[k] += 1
            if r.get('error') and not r.get('checks'):
                fails['error:' + r['error'][:40]] += 1
        outcomes = collections.Counter()
        for r in rs:
            for it in r.get('items') or []:
                outcomes['%s%s' % (it.get('status'), '/' + it['reason'] if it.get('reason') and it.get('status') != 'picked' else '')] += 1
        times = [r['order_sim_s'] for r in rs if r.get('order_sim_s')]
        lat = [1000 * gr['lat_err'] for r in rs for gr in r.get('grasps', [])
               if not (g.startswith('missed_grasp') and abs(gr['lat_err']) > 0.1)]     # the deliberate knock
        loc = [r.get('loc_err_max_m') for r in rs if r.get('loc_err_max_m') is not None]
        rtf = [min(r['rtf']) for r in rs if r.get('rtf')]
        lo, hi = wilson(len(ok), n)
        vlo, vhi = wilson(len(ok_valid), len(valid))
        row = dict(runs=n, passed=len(ok), infra_failures=len(infra), rate=len(ok) / n if n else 0, ci95=[lo, hi],
                   valid_runs=len(valid), valid_passed=len(ok_valid), valid_ci95=[vlo, vhi],
                   failed_valid_runs=[r['_dir'] for r in valid if not r.get('pass')],
                   failed_checks=dict(fails), item_outcomes=dict(outcomes),
                   order_s=dict(median=st.median(times) if times else None, min=min(times, default=None),
                                max=max(times, default=None)),
                   grip_lat_err_mm=dict(n=len(lat), mean=st.mean(lat) if lat else None,
                                        sd=st.pstdev(lat) if len(lat) > 1 else None,
                                        max_abs=max((abs(v) for v in lat), default=None),
                                        p95_abs=pct([abs(v) for v in lat], 0.95)),
                   loc_err_max_m=max(loc, default=None), rtf_min=min(rtf, default=None),
                   failed_runs=[r['_dir'] for r in rs if not r.get('pass')])
        if g.startswith('estop'):
            row['estop'] = [dict(run=r['_dir'], mu=round(r['_pert'].get('mu_screw', 0.15), 3),
                                 lift_drift_mm=(r.get('estop') or {}).get('lift_drift_mm'),
                                 recovery_s=(r.get('estop') or {}).get('recovery_s')) for r in rs]
        if g.startswith('person'):
            row['person'] = [dict(run=r['_dir'], **{k: (r.get('person') or {}).get(k) for k in
                                                    ('min_dist', 'slow_reaction_s', 'stop_reaction_s',
                                                     'max_v_slow_zone', 'max_v_hold_zone_after_1_5s')})
                             for r in rs]
        out[g] = row
        print('| %s | %d | %d | %.0f %% (%.0f-%.0f %%) | %d / %d (%.0f-%.0f %%) | %s | %s | %s | %s | %s | %s |' % (
            g, n, len(ok), 100 * row['rate'], 100 * lo, 100 * hi, len(ok_valid), len(valid), 100 * vlo, 100 * vhi,
            ', '.join('%s %d' % kv for kv in fails.most_common()) or '-',
            ', '.join('%s %d' % kv for kv in outcomes.most_common()),
            '%.0f [%.0f-%.0f]' % (row['order_s']['median'], row['order_s']['min'], row['order_s']['max']) if times else '-',
            '%.1f / %.1f / %.1f (n %d)' % (row['grip_lat_err_mm']['mean'], row['grip_lat_err_mm']['sd'] or 0,
                                           row['grip_lat_err_mm']['max_abs'], len(lat)) if lat else '-',
            '%.3f' % row['loc_err_max_m'] if loc else '-', '%.2f' % row['rtf_min'] if rtf else '-'))
    if a.json:
        json.dump(out, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
