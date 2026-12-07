"""Summarise an SO-100 e2e batch: python3 e2e_so100_summary.py <batch dir> [...]"""
import glob
import json
import os
import sys

for b in sys.argv[1:]:
    rows = []
    for d in sorted(glob.glob(os.path.join(b, 'so100_order_*'))):
        if d.endswith(('_try1', '_try2')) or not os.path.exists(os.path.join(d, 'result.json')):
            continue
        r = json.load(open(os.path.join(d, 'result.json')))
        its = r.get('items') or []
        rtf = r.get('rtf') or []
        rows.append(dict(run=os.path.basename(d), ready=r.get('ready'), passed=bool(r.get('pass')), outcome=r.get('outcome'),
                         picked=r.get('picked'), in_basket=sum(1 for k in ('item10', 'item13', 'item14')
                                                               if (r.get('in_basket') or {}).get(k)),
                         losses=r.get('basket_losses'), reasons=[(i.get('status'), i.get('reason'), (i.get('detail') or '')[:70]) for i in its],
                         grip_attempts=[i.get('grip_attempts') for i in its], t=r.get('order_sim_s'),
                         rtf_min=min(rtf) if rtf else None, docks=len(r.get('dock_assist') or []),
                         grasps=[(g['item'], g['x_item_minus_tcp'], g['y_item_minus_tcp']) for g in r.get('grasps') or []],
                         error=(r.get('error') or '')[:120]))
    n = len(rows)
    print('== %s: %d runs, %d pass, items picked %d/%d, in basket %d/%d, basket losses %d' % (
        b, n, sum(x['passed'] for x in rows), sum(x['picked'] or 0 for x in rows), 3 * n,
        sum(x['in_basket'] for x in rows), 3 * n, sum(x['losses'] or 0 for x in rows)))
    for x in rows:
        print(json.dumps(x))
