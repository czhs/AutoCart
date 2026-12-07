#!/usr/bin/env python3
"""Summarise e2e result.json files: e2e_summary.py DIR [DIR ...] -> markdown tables on stdout (pasted into the report)."""
import json
import os
import sys


def phase_table(res):
    agg = {}
    for p in res.get('phases', []):
        agg.setdefault(p['item'], []).append('%s %.0f' % (p['phase'], p['dur']))
    return '; '.join('item %d: %s' % (k + 1, ', '.join(v)) for k, v in sorted(agg.items()))


def main():
    rows = []
    for d in sys.argv[1:]:
        f = os.path.join(d, 'result.json')
        if not os.path.exists(f):
            rows.append('| %s | (no result) |' % d)
            continue
        r = json.load(open(f))
        checks = r.get('checks') or {}
        failed = [k for k, v in checks.items() if not v]
        items = r.get('items') or []
        it = '; '.join('%s %s%s (%s s, grips %s)' % (i.get('name'), i.get('status'),
                                                     ('/' + i['reason']) if i.get('reason') else '',
                                                     i.get('duration_s'), i.get('grip_attempts')) for i in items)
        rows.append('| %s | %s | %s | %s | %s | %s | %s |' % (
            r.get('job'), 'PASS' if r.get('pass') else 'FAIL', r.get('outcome'), r.get('order_sim_s'), it,
            ', '.join(failed) or 'all checks ok', r.get('error', '') or ''))
        print('### %s (%s)\n' % (r.get('job'), d))
        print('checks: `%s`\n' % json.dumps(checks))
        for k in ('person', 'estop', 'knock', 'restored', 'person_placed', 'estop_press', 'resume',
                  'mission_state_before_resume', 'extra_resumes', 'home_err_m', 'in_basket'):
            if k in r:
                print('- %s: `%s`' % (k, json.dumps(r[k], default=str)))
        print('- phases (sim s): %s\n' % phase_table(r))
    print('| job | result | outcome | order sim s | items | failed checks | error |')
    print('|---|---|---|---|---|---|---|')
    print('\n'.join(rows))


if __name__ == '__main__':
    main()
