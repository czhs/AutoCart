#!/usr/bin/env python3
"""Design-time collision check of the RUNTIME chains (autocart_so100.chains) with the B_final collision model.

Every chain the driver can be asked to run comes from ChainBuilder inside chains.ENVELOPE. This tool builds the chains of a
dense grid over that envelope (shelf, depth, docking shift, lateral offset, item height and width, drop x) and replays every
sample through the same checks as cad/so100/B_final/paths_b.py (SO-100 links vs every box incl. stage, deck, mast, head,
shelf, basket, funnel lip; held item vs the environment, the SO-100's own upper links and the cable loop; stage + deck vs
the shelf). Rev 3: robot_b is patched in memory to the as-built module by cad/src/arm_so100.py (universal carrier, deck,
REST POST with the pad, 5 mm nose; patch_robot_b), the chains start from the spec stow CONTACT pose (constants_gen.STOW_Q)
and end at the commanded stow, and every IN3a / U3 joint move is checked against the REAL pad with
arm_so100.rest_departure (resting links leave the pad monotonically, other links >= 5 mm from the post). Needs CadQuery +
VTK and the cad/ tree; read-only on cad/.

    python3 tools/verify_chains_cad.py [--cad <repo>/cad] [--workers 8] [--quick] [--out verify_results.json]
Writes a JSON summary (default test/verify_chains_cad.json); exit 1 if any chain fails a threshold.
"""
import argparse
import itertools
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(PKG, '..', '..', '..', '..'))
sys.path.insert(0, PKG)

_B = {}


def _cad(cad):
    if 'B' not in _B:
        sys.path.insert(0, os.path.join(cad, 'so100', 'B_final'))
        sys.path.insert(0, os.path.join(cad, 'src'))
        os.environ.setdefault('PYTHONDONTWRITEBYTECODE', '1')
        import arm_so100 as A     # noqa: E402  (imports spec, cadquery, robot_b)
        A.patch_robot_b()         # rest post + pad, carrier, deck, nose of the as-built module
        import paths_b as PB      # noqa: E402
        _B['B'], _B['PB'], _B['A'] = PB.B, PB, A
    return _B['B'], _B['PB']


REST_ZONE = ('stage/so100_rest', 'stage/so100_stowed_switch')   # pad post + the switch in its pocket
REST_NEAR_RAD = 0.15        # IN3a / U3 samples this close to the stow: the rest zone is checked by rest_departure (real
                            # pad, monotonic leave, >= 5 mm for the other links) and cad arm_so100 lever_and_heads_check
                            # (the commanded stow presses 1.2 mm into the pad by design), not by the 5 mm box rule


def check_sample(B, PB, q6, r, z, item, ignore_board, near_rest=False):
    q = B.q_from(q6)
    out = {}
    bc = B.box_clearance(q, r, z, True, stride=4)
    if near_rest:
        bc = [b for b in bc if b['obstacle'] not in REST_ZONE] or bc
    out['link'] = bc[0]['min_mm']
    out['link_what'] = '%s / %s' % (bc[0]['obstacle'], bc[0]['link'])
    pts = B.so_points_world(q, r, z, stride=6, links=B.MOVING_LINKS)
    allp = np.vstack(list(pts.values()))
    out['link_lead'] = PB._pt_dist_lead(allp, r, z, B.LEAD_SWING)
    out['stage_shelf'] = B.stage_shelf_clear(r, z)[0]
    if item is not None:
        d, h = item
        p, a, _ = B.tcp_world(q, r, z)
        Ipts = PB.item_points(p, a, d=d, h=h, top=B.CAN_GRIP_BELOW_TOP)
        best = 1e9
        for nm, bx in B.env_boxes(r, z, True):
            if ignore_board and nm == ignore_board:
                continue
            best = min(best, float(B._box_sd(Ipts, bx).min()))
        selfb = 1e9
        for ln in ('shoulder', 'upper_arm', 'lower_arm'):
            selfb = min(selfb, float(np.linalg.norm(pts[ln][:, None, :] - Ipts[None, ::3, :], axis=2).min()))
        out['item'] = best
        out['item_self'] = selfb
        out['item_lead'] = PB._pt_dist_lead(Ipts, r, z, B.LEAD_SWING)
    return out


def replay(case, cad):
    from autocart_so100.chains import ChainBuilder, ChainError, PickRequest
    B, PB = _cad(cad)
    from autocart_so100.constants_gen import STOW_Q
    shelf, depth, shift, lateral, height, across, x_drop, sag_e, sag_l = case
    bt = 350.0 if shelf == 'low' else 850.0
    along = 60.0                                  # along_jaw_max (the item model is a can of this diameter)
    req = PickRequest(board_top=bt, depth=depth, x_drop=x_drop, shift=shift, lateral=lateral, height=height,
                      along_jaw=along, across=across, sag_empty=sag_e, sag_loaded=sag_l)
    name = '%s_d%d_s%+d_y%+d_h%d_w%d_x%d_se%d_sl%d' % (shelf, depth, shift, lateral, height, across, x_drop, sag_e, sag_l)
    try:
        C = ChainBuilder().build(req)
    except ChainError as e:
        return dict(name=name, ok=False, fail='build: %s' % e)
    PB.shift_env(shift)
    board = 'shelf board z%d' % int(bt)
    A = _B['A']
    q = np.array(STOW_Q, float)[:5]
    dep = {}
    for s in C.steps:                             # stow <-> away joint moves vs the REAL rest pad
        if s.kind == 'arm' and s.seg in ('IN3a', 'U3'):
            if s.seg == 'IN3a':
                away = s.target[-1]
            else:                                 # U3 starts where the previous arm step (U1) ended
                away = [x for x in C.steps[:C.steps.index(s)] if x.kind == 'arm'][-1].target[-1]
            dep[s.seg] = A.rest_departure(list(STOW_Q[:5]), list(away))
    r, z = 0.0, 300.0
    mins = dict(link=1e9, link_lead=1e9, stage_shelf=1e9, item=1e9, item_self=1e9, item_lead=1e9)
    worst = {}
    n = 0
    fail = None
    for s in C.steps:
        holding = s.holding and s.seg not in ('R',)
        ignore = board if s.seg in ('IN4', 'G', 'L1liftoff', 'L1a', 'L1') else None
        if s.kind == 'grip':
            continue
        if s.kind == 'arm':
            samples = [(np.array(p, float), r, z) for p in s.target]
        else:
            tgt = s.target * 1000.0
            cur = r if s.kind == 'stage' else z
            k = max(1, int(math.ceil(abs(tgt - cur) / 10.0)))
            samples = []
            for i in range(1, k + 1):
                v = cur + (tgt - cur) * i / k
                samples.append((q, v, z) if s.kind == 'stage' else (q, r, v))
        for qq, rr, zz in samples:
            near = s.seg in ('IN3a', 'U3') and float(np.max(np.abs(np.asarray(qq)[:5] - np.asarray(STOW_Q[:5])))) \
                <= REST_NEAR_RAD
            c = check_sample(B, PB, qq, rr, zz, (along, height) if holding else None, ignore, near)
            n += 1
            for k2 in mins:
                if k2 in c and c[k2] < mins[k2]:
                    mins[k2] = c[k2]
                    worst[k2] = s.seg
            bad = []
            if c['link'] < PB.LINK_MIN:
                bad.append('link %.1f (%s)' % (c['link'], c['link_what']))
            if c['link_lead'] < 0:
                bad.append('link vs cable loop %.1f' % c['link_lead'])
            if c['stage_shelf'] < PB.STAGE_MIN:
                bad.append('stage vs shelf %.1f' % c['stage_shelf'])
            if 'item' in c and c['item'] < PB.ITEM_MIN:
                bad.append('item %.1f' % c['item'])
            if 'item_self' in c and c['item_self'] < PB.ITEM_SELF_MIN:
                bad.append('item vs own links %.1f' % c['item_self'])
            if 'item_lead' in c and c['item_lead'] < 0:
                bad.append('item vs cable loop %.1f' % c['item_lead'])
            if bad and fail is None:
                fail = dict(seg=s.seg, why=bad)
        if s.kind == 'arm':
            q = np.array(s.target[-1], float)
        elif s.kind == 'stage':
            r = s.target * 1000.0
        else:
            z = s.target * 1000.0
    PB.shift_env(0.0)
    if fail is None and not all(v['ok'] for v in dep.values()):
        fail = dict(seg='rest departure', why=[k for k, v in dep.items() if not v['ok']])
    return dict(name=name, ok=fail is None, fail=fail, samples=n, mins={k: round(v, 1) for k, v in mins.items()},
                worst_seg=worst, rest_departure=dep)


def grid(quick=False):
    """(shelf, depth, shift, lateral, height, across, x_drop, sag_empty, sag_loaded). Envelope rev 3: shift -10..+5,
    height + sag_loaded <= 120, sag 0..20 (default allowance sag_loaded 10)."""
    cases = []
    if quick:
        return [('low', 100.0, 0.0, 0.0, 110.0, 60.0, 220.0, 0.0, 10.0),
                ('high', 50.0, -10.0, -15.0, 60.0, 50.0, 290.0, 20.0, 20.0)]
    for sh in ('low', 'high'):
        for d, s, y, (h, sl) in itertools.product((50.0, 75.0, 100.0, 125.0, 150.0), (-10.0, 0.0, 5.0),
                                                  (-15.0, 0.0, 15.0), ((110.0, 10.0), (60.0, 10.0))):
            cases.append((sh, d, s, y, h, 60.0, 220.0, 0.0, sl))
        # close-out 2026-11-23: item width w (across) is the JAW axis, <= 60 (was 66 / 100); drop x incl. 270 (mission set)
        for d, x, w in itertools.product((50.0, 100.0, 150.0), (150.0, 185.0, 210.0, 255.0, 270.0, 290.0), (50.0, 60.0)):
            cases.append((sh, d, 0.0, 0.0, 110.0, w, x, 0.0, 10.0))
        for d, s, (h, se, sl) in itertools.product((50.0, 100.0, 150.0), (-10.0, 5.0),
                                                   ((120.0, 0.0, 0.0), (100.0, 20.0, 20.0), (90.0, 0.0, 20.0),
                                                    (60.0, 20.0, 0.0))):
            cases.append((sh, d, s, 0.0, h, 60.0, 220.0, se, sl))
    return cases


def _run(a):
    return replay(*a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cad', default=os.path.join(REPO, 'cad'))
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--out', default=os.path.join(PKG, 'test', 'verify_chains_cad.json'))
    a = ap.parse_args()
    t0 = time.time()
    cases = grid(a.quick)
    with ProcessPoolExecutor(max_workers=a.workers) as ex:
        res = list(ex.map(_run, [(c, a.cad) for c in cases]))
    for r in res:
        print(r['name'], 'OK' if r['ok'] else 'FAIL %s' % r['fail'], r.get('mins'), flush=True)
    keys = ('link', 'link_lead', 'stage_shelf', 'item', 'item_self', 'item_lead')
    from autocart_so100.constants_gen import STOW_Q, STOW_CMD_Q
    summary = dict(tool='sw/ws/src/autocart_so100/tools/verify_chains_cad.py (rev 3: arm_so100 rest pad, spec stow)',
                   stow_q=list(STOW_Q), stow_cmd_q=list(STOW_CMD_Q), n=len(res), ok=sum(r['ok'] for r in res),
                   thresholds=dict(link=5.0, item=10.0, item_self=5.0, stage_shelf=10.0, cable_loop=0.0),
                   min_over_all={k: min(r['mins'][k] for r in res if 'mins' in r) for k in keys},
                   runtime_s=round(time.time() - t0), chains=res)
    json.dump(summary, open(a.out, 'w'), indent=1)
    print('%d/%d chains pass; min %s; %ds' % (summary['ok'], summary['n'], summary['min_over_all'], summary['runtime_s']))
    return 0 if summary['ok'] == summary['n'] else 1


if __name__ == '__main__':
    sys.exit(main())
