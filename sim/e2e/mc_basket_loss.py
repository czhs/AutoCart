#!/usr/bin/env python3
"""Why did a picked item end up outside the basket?  mc_basket_loss.py DIR -> one line per lost item:
when it left the basket (or never got in), the mission phase, lift, elbow angle and gap at that moment."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from e2e_run import in_basket  # noqa: E402


def main():
    root = sys.argv[1]
    rows = []
    for d in sorted(os.listdir(root)):
        f = os.path.join(root, d, 'result.json')
        if not os.path.exists(f):
            continue
        r = json.load(open(f))
        picked = {'item%d' % it['tag_id'] for it in (r.get('order') or [])}
        status = {(it.get('name')): it.get('status') for it in r.get('items') or []}
        lost = [n for n, ok in (r.get('in_basket') or {}).items() if n in picked and not ok]
        if not lost or not r.get('picked'):
            continue
        tr = [json.loads(l) for l in open(os.path.join(root, d, 'truth.jsonl'))]
        st = [json.loads(l) for l in open(os.path.join(root, d, 'status.jsonl'))]

        def phase_at(t):
            best = None
            for s in st:
                if s.get('sim_t') is not None and s['sim_t'] <= t:
                    best = s
            return (best or {}).get('phase'), (best or {}).get('item_index')
        for n in lost:
            was_in = None
            for x in tr:
                inb = in_basket(x, x['items'][n])
                if inb:
                    was_in = x
                elif was_in is not None:
                    ph, idx = phase_at(x['t'])
                    rows.append('%s %s: LEFT the basket at t %.1f (phase %s of item %s, lift %.3f, elbow %s, gap %.3f), '
                                'ends at %s' % (d, n, x['t'], ph, idx, x['lift'], x.get('elbow'), x['gap'],
                                                [round(v, 2) for v in tr[-1]['items'][n]]))
                    break
            else:
                if was_in is None:
                    # never inside: where was it when the gripper opened over the basket?
                    rows.append('%s %s: never in the basket, ends at %s (robot %s)' % (
                        d, n, [round(v, 3) for v in tr[-1]['items'][n]],
                        [round(tr[-1][k], 2) for k in ('x', 'y', 'yaw')]))
    print('\n'.join(rows) or 'no lost items')


if __name__ == '__main__':
    main()
