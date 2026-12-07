import sys, os
sys.path.insert(0, os.path.expanduser("~/autocart/proj/sim/harness"))
import render  # noqa
import mujoco, loader
src = open(os.path.expanduser("~/autocart/runs/dynamics/r2/v/cc.xml")).read()
for solref, solimp in [("0.004 1", None), ("0.012 1", None), ("0.012 1", "0.5 0.9 0.003"), ("0.02 1", "0.5 0.9 0.003"), ("0.012 1", "0.3 0.9 0.004"), ("0.02 1", "0.3 0.9 0.004")]:
    s = src
    for cls in ('class="wheel"><geom', 'class="caster_wheel"><geom'):
        a = s.index(cls); b = s.index("/>", a)
        seg = s[a:b].replace('solref="0.004 1"', f'solref="{solref}"' + (f' solimp="{solimp}"' if solimp else ""))
        s = s[:a] + seg + s[b:]
    p = "/tmp/sink_test.xml"; open(p, "w").write(s)
    m, d, info = loader.build(p, spawn=(0.5, -1.9, 0.0))
    for _ in range(1000): mujoco.mj_step(m, d)
    rid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, info["root"])
    print(solref, solimp, "sink mm %.3f" % (-1000 * d.xpos[rid][2]))
