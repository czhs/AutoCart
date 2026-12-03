"""shared runner for drop batches."""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'out')
os.makedirs(OUT, exist_ok=True)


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


