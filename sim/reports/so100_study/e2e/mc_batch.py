#!/usr/bin/env python3
"""Run many e2e jobs in parallel (<= --workers stacks, each in its own ROS_DOMAIN_ID / web port / pty), nice 10.

  mc_batch.py --out out/mc --map out/map1/map/store --workers 8 --jobs full_order:0-29 estop:0-29 ...
  job spec  <scenario>[@person]:<seed range>  e.g. person@off:0-9 ; seed 'nom' = nominal world (video recorded)
A run whose stack never came up ('stack not ready') is an infrastructure failure, not a robot one: retried once.
"""
import argparse
import json
import os
import queue
import subprocess
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def parse(specs):
    jobs = []
    for s in specs:
        name, rng = s.split(':')
        person = 'ideal'
        if '@' in name:
            name, person = name.split('@')
        if rng == 'nom':
            jobs.append((name, person, None))
            continue
        a, b = (int(v) for v in rng.split('-'))
        jobs += [(name, person, k) for k in range(a, b + 1)]
    return jobs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', required=True)
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--domain0', type=int, default=110)
    ap.add_argument('--port0', type=int, default=8200)
    ap.add_argument('--jobs', nargs='+', required=True)
    ap.add_argument('--extra', default='', help='extra e2e_run.py args')
    ap.add_argument('--timeout', type=float, default=800.0, help='wall s per order (a stuck run = a failed run)')
    ap.add_argument('--force', action='store_true', help='start even if other e2e stacks are running')
    a = ap.parse_args()
    # another batch's stacks on the same ports / domains silently corrupt both (seen twice): refuse to start
    busy = subprocess.run(['pgrep', '-f', 'e2e/e2e_sim[.]py'], capture_output=True, text=True).stdout.split()
    if busy and not a.force:
        raise SystemExit('e2e stacks already running (pids %s): wait for them or kill them first' % ' '.join(busy))
    os.makedirs(a.out, exist_ok=True)
    q = queue.Queue()
    for j in parse(a.jobs):
        q.put(j)
    log = open(os.path.join(a.out, 'batch.log'), 'a')
    lock = threading.Lock()

    def worker(slot):
        dom = a.domain0 + slot
        while True:
            try:
                name, person, seed = q.get_nowait()
            except queue.Empty:
                return
            tag = '%s%s_%s' % (name, '' if person == 'ideal' else '_' + person, 'nom' if seed is None else 's%02d' % seed)
            d = os.path.join(a.out, tag)
            for attempt in (1, 2):
                cmd = ['python3', os.path.join(HERE, 'e2e_run.py'), name, '--out', d, '--map', a.map,
                       '--web-port', str(a.port0 + slot), '--person', person, '--timeout', str(a.timeout)] + a.extra.split()
                if seed is not None:
                    cmd += ['--seed', str(seed), '--no-video']
                env = dict(os.environ, ROS_DOMAIN_ID=str(dom))
                t0 = time.time()
                p = subprocess.run(cmd, env=env, capture_output=True, text=True)
                try:
                    r = json.load(open(os.path.join(d, 'result.json')))
                except Exception:  # noqa: BLE001
                    r = {}
                with lock:
                    log.write('%s %s attempt %d rc %d pass %s %.0f s %s\n' % (
                        time.strftime('%H:%M:%S'), tag, attempt, p.returncode, r.get('pass'), time.time() - t0,
                        (r.get('error') or '')[:120].replace('\n', ' ')))
                    log.flush()
                if 'stack not ready' not in (r.get('error') or ''):
                    break
                # keep the failed first attempt's logs (rev B: the retry used to overwrite them)
                import shutil
                shutil.move(d, d + '_try%d' % attempt)
                time.sleep(5)

    th = [threading.Thread(target=worker, args=(i,)) for i in range(a.workers)]
    for i, t in enumerate(th):
        t.start()
        time.sleep(8)            # stagger the launches (startup is the CPU peak)
    for t in th:
        t.join()
    log.write('done\n')


if __name__ == '__main__':
    main()
