"""bridge.yaml limits/speeds vs cad/src/spec.py (the master spec). Skipped when the spec is not next to the workspace."""
import math
import os
import runpy

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE_YAML = os.path.join(HERE, '..', 'config', 'bridge.yaml')


def _find_spec():
    d = HERE
    for _ in range(8):
        f = os.path.join(d, 'cad', 'src', 'spec.py')
        if os.path.exists(f):
            return f
        d = os.path.dirname(d)
    return None


@pytest.fixture(scope='module')
def cfg():
    with open(BRIDGE_YAML) as f:
        return yaml.safe_load(f)['bridge']['ros__parameters']


@pytest.fixture(scope='module')
def spec():
    f = _find_spec()
    if f is None:
        pytest.skip('cad/src/spec.py not found next to the workspace')
    return runpy.run_path(f)


def test_lift(cfg, spec):
    assert math.isclose(cfg['lift_min'] * 1000.0, spec['Z_ARM_MIN'], abs_tol=0.5)
    assert cfg['lift_max'] * 1000.0 <= spec['Z_ARM_MAX'] + 0.5
    assert math.isclose(cfg['vmax_lift'] * 1000.0, spec['LIFT_DRIVE']['speed_mm_s'], abs_tol=0.5)
    # 1/8 step, 200 step/rev: 1600 / lead (TR8x8 200 steps/mm, TR8x2 800)
    steps_per_m = 200 * 8 / (spec['LIFT_DRIVE']['lead_mm'] / 1000.0)
    assert math.isclose(cfg['config']['lift_steps_per_m'], steps_per_m, rel_tol=1e-6)
    # the two screw switches agree (spec LIFT_SCREW_CHOICE = sw/constants.yaml lift_screw): firmware e-stop homed rule
    from autocart_hw_bridge.constants_gen import C
    assert C['lift']['screw'].lower() == spec['LIFT_SCREW_CHOICE'].lower()
    assert bool(C['lift']['self_locking']) == bool(spec['LIFT_DRIVE']['self_locking'])


def test_arm(cfg, spec):
    assert cfg['arm_max_fallback'] * 1000.0 >= spec['REACH_MAX']   # requirement 330, spec override ~339


def test_head(cfg, spec):
    # soft limit = spec PAN_RANGE_DEG (+-130, mech +-135) = firmware PAN_LIMIT
    assert math.isclose(math.degrees(cfg['pan_servo_limit']), spec['PAN_RANGE_DEG'][1], abs_tol=0.1)


def test_elbow(cfg, spec):
    assert cfg['elbow_min'] == 0.0 and math.isclose(math.degrees(cfg['elbow_max']), spec['ELBOW']['range_deg'][1],
                                                    abs_tol=0.01)


def test_one_constants_source_generates_every_consumer():
    """sw/constants.yaml -> fw params_gen.h, bridge.yaml, mission.yaml, perception.yaml, URDFs, constants_gen.py."""
    d = HERE
    for _ in range(8):
        gen = os.path.join(d, 'sw', 'tools', 'gen_constants.py')
        if os.path.exists(gen):
            break
        d = os.path.dirname(d)
    else:
        pytest.skip('sw/tools/gen_constants.py not found next to the workspace')
    import subprocess
    import sys
    r = subprocess.run([sys.executable, gen, '--check'], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_no_thermal_or_stale_keys(cfg):
    assert not any('thermal' in k for k in cfg)
