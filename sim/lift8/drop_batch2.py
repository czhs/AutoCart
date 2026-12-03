"""Second matrix: elbow module out pose that clears the shelf, driver-rectifier (no brake) cases, elbow full creep."""
import json, os, sys
from concurrent.futures import ThreadPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drop_batch_lib import run, OUT
jobs = []
for det in (0.0, 0.02):
    for mu in (0.10, 0.15, 0.20):
        for b in (0, 1):
            jobs.append(dict(module='elbow', pose='eout080', detent=det, mu=mu, brake=b, lead=8, t=3.0 if b == 0 else 30.0))
for mod, pose in (('so100', 'stow096'), ('so100', 'out080'), ('elbow', 'stow096')):
    for mu in (0.10, 0.20):
        jobs.append(dict(module=mod, pose=pose, detent=0.0, mu=mu, brake=2, lead=8, t=3.0))
jobs.append(dict(module='elbow', pose='stow096', detent=0.0, mu=0.10, brake=1, lead=8, t=560.0, tag='full'))
jobs.append(dict(module='so100', pose='out080', detent=0.0, mu=0.10, brake=1, lead=8, t=240.0, tag='full'))
with ThreadPoolExecutor(8) as ex, open(os.path.join(OUT, 'drop_results2.jsonl'), 'w') as f:
    for r in ex.map(run, jobs):
        f.write(json.dumps(r) + '\n'); f.flush()
        print(r['tag'], r.get('t_bottom'), r.get('v_peak'), r.get('creep_mm_s'), r.get('vbus_peak_V'), r.get('error', '')[:300])
