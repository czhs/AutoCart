#!/usr/bin/env python3
"""Copy the B_final verified chains (cad/so100/B_final/paths_results.json, 26/26 pass) into this package:

  config/verified_chains.json   chain parameters + segment end points (the envelope the runtime chains must stay in)
  test/fixtures_b_final.json    FK samples (q, r, z_arm, tcp) for the kinematics test

    python3 tools/export_verified.py [--cad <repo>/cad]
Read-only on cad/. Re-run whenever paths_b.py is re-run.
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
REPO = os.path.abspath(os.path.join(PKG, '..', '..', '..', '..'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cad', default=os.path.join(REPO, 'cad'))
    a = ap.parse_args()
    bf = os.path.join(a.cad, 'so100', 'B_final')
    P = json.load(open(os.path.join(bf, 'paths_results.json')))
    R = json.load(open(os.path.join(bf, 'results.json')))
    # stow: spec SO100_STOW_Q_RAD (rev 3 contact pose on the deck rest pad, via sw/constants.yaml -> constants_gen), NOT
    # results.json poses.stow (rev 2 hover pose). cad/src/arm_so100.py rev 2 re-ran these chains from it with the rest pad
    # (cad/out/arm_so100_report.json checks.chains + rest_departure); tools/verify_chains_cad.py does the runtime grid.
    import sys
    sys.path.insert(0, PKG)
    from autocart_so100.constants_gen import STOW_Q
    out = dict(source='cad/so100/B_final/paths_results.json (paths_b.py REV2/rev3 run); stow_q = spec SO100_STOW_Q_RAD',
               z_high=P['z_high'], thresholds=P['thresholds'], stow_q=list(STOW_Q[:5]),
               stow_q_b_final_results=R['poses']['stow']['q'], chains=[])
    fk = []
    for c in P['chains']:
        out['chains'].append(dict(name=c['name'], ok=c['ok'], shelf=c['shelf'], depth=c['depth'], x_drop=c['x_drop'],
                                  shift=c['shift'], roll_family=c['roll_family'], release=c['release'],
                                  min_link=c['min_link'], min_item=c['min_item'],
                                  min_stage_shelf=c['min_stage_shelf'],
                                  segments=[{k: s[k] for k in ('seg', 'kind', 'frm', 'to') if k in s}
                                            for s in c['segments']]))
    # FK fixtures: the paths_results file keeps no per-sample q, so use the segment end points of cartesian segments
    # (their 'to' is the commanded TCP, reached within 1 mm by the verified IK) together with the release poses.
    for c in P['chains'][:6]:
        rel = c['release']
        fk.append(dict(chain=c['name'], q=rel['q'], r=rel['r'], z_arm=300.0,
                       tcp=[c['x_drop'], -160.0, 339.0]))   # DROP_Y, DROP_Z
    stow = R['poses']['stow']
    fk.append(dict(chain='stow', q=stow['q'], r=stow['r'], z_arm=stow['z_arm'], tcp=stow['tcp']))
    for name in ('pick_low', 'pick_high', 'place_basket'):
        p = R['poses'].get(name)
        if p and p.get('feasible'):
            fk.append(dict(chain=name, q=p['q'], r=p['r'], z_arm=p['z_arm'], tcp=p['tcp']))
    json.dump(out, open(os.path.join(PKG, 'config', 'verified_chains.json'), 'w'), indent=1)
    json.dump(fk, open(os.path.join(PKG, 'test', 'fixtures_b_final.json'), 'w'), indent=1)
    print('chains %d (%d ok), fk fixtures %d' % (len(out['chains']), sum(c['ok'] for c in out['chains']), len(fk)))


if __name__ == '__main__':
    main()
