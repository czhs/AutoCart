"""Runs every launch test in test/launch/ through the `launch_test` CLI (works with any pytest version)."""
import glob
import os
import subprocess
import sys
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
FILES = sorted(glob.glob(os.path.join(HERE, 'launch', '*_launch.py')))


@pytest.mark.parametrize('path', FILES, ids=[os.path.basename(f) for f in FILES])
def test_launch(path):
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(60 + zlib.crc32(os.path.basename(path).encode()) % 40)   # isolate runs
    env.setdefault('ROS_LOCALHOST_ONLY', '1')
    env.setdefault('PYTHONUNBUFFERED', '1')
    r = subprocess.run(['launch_test', path], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=600)
    out = r.stdout.decode('utf-8', 'replace')
    sys.stdout.write(out[-20000:])
    assert r.returncode == 0, 'launch_test %s failed (exit %d)' % (os.path.basename(path), r.returncode)
