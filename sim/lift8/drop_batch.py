"""Run the power-cut matrix of drop.py (8 workers, nice 10) -> out/drop_results.jsonl."""
import itertools
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'out')
os.makedirs(OUT, exist_ok=True)
jobs = []
for mod, pose, det, mu in itertools.product(('so100', 'elbow'), ('out080', 'out096', 'stow096'), (0.0, 0.02),
                                            (0.10, 0.15, 0.20)):
    jobs.append(dict(module=mod, pose=pose, detent=det, mu=mu, brake=0, lead=8, t=3.0))
for mod, pose, det, mu in itertools.product(('so100', 'elbow'), ('out080', 'out096', 'stow096', 'lower048'),
                                            (0.0, 0.02), (0.10, 0.15, 0.20)):
    jobs.append(dict(module=mod, pose=pose, detent=det, mu=mu, brake=1, lead=8, t=30.0))
# full creep descent to the bottom stop (brake, worst mu, no detent) and the Ke sensitivity
for mod in ('so100', 'elbow'):
    jobs.append(dict(module=mod, pose='stow096', detent=0.0, mu=0.10, brake=1, lead=8, t=480.0, tag='full'))
jobs.append(dict(module='so100', pose='stow096', detent=0.0, mu=0.10, brake=1, lead=8, t=30.0, ke=0.238, tag='ke238'))
jobs.append(dict(module='so100', pose='out096', detent=0.0, mu=0.10, brake=1, lead=8, t=240.0, tag='full'))
# TR8x2 switch regression (self-lock model)
for mu in (0.10, 0.15):
    jobs.append(dict(module='so100', pose='stow096', detent=0.0, mu=mu, brake=0, lead=2, t=5.0))


def run(j):
    tag = '%s_%s_L%d_mu%.2f_d%.2f_b%d%s' % (j['module'], j['pose'], j['lead'], j['mu'], j['detent'], j['brake'],
                                             ('_' + j['tag']) if j.get('tag') else '')
    cmd = ['nice', '-n', '10', sys.executable, os.path.join(HERE, 'drop.py'), '--module', j['module'], '--pose',
           j['pose'], '--lead', str(j['lead']), '--mu', str(j['mu']), '--detent', str(j['detent']), '--brake',
           str(j['brake']), '--t', str(j['t']), '--out', os.path.join(OUT, tag + '.json')]
    if j.get('ke'):
        cmd += ['--ke', str(j['ke'])]
    if j['t'] > 60:
        cmd += ['--dt', '0.001']
    p = subprocess.run(cmd, capture_output=True, text=True)
    try:
        r = json.loads(p.stdout.strip().splitlines()[-1])
    except Exception:  # noqa: BLE001
        r = dict(error=p.stderr[-800:])
    r['tag'] = tag
    return r


with ThreadPoolExecutor(8) as ex, open(os.path.join(OUT, 'drop_results.jsonl'), 'w') as f:
    for r in ex.map(run, jobs):
        f.write(json.dumps(r) + '\n')
        f.flush()
        print(r['tag'], r.get('t_bottom'), r.get('v_peak'), r.get('creep_mm_s'), r.get('error', '')[:200])
