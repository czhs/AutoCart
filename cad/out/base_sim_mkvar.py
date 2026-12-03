"""Build the base rev H MJCF variant for dyn.py (DYN_ROBOT): cc+elbow180+soft+nocblk(+basket4)+lowcrd."""
import os, sys
SIM = os.path.expanduser("~/autocart/proj/sim")
sys.path.insert(0, os.path.join(SIM, "reports", "dynamics_study")); sys.path.insert(0, os.path.join(SIM, "harness"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import re
import dyn
from elev_lc import lowcrd                     # = cad/out/base_sim_elev_lowcrd.py; CRADLE_FLOOR_Z env (mm) sets the cradle (rev H2)
out = os.path.expanduser(os.environ.get("BASE_VARIANTS", "~/autocart/runs/base_h/variants"))
os.makedirs(out, exist_ok=True)
for name in ("cc+elbow180+soft+nocblk", "cc+elbow180+soft+nocblk+basket4"):
    s = open(os.path.join(SIM, "model", "autocart.xml")).read()
    s = s.replace('meshdir="meshes"', f'meshdir="{os.path.join(SIM, "model", "meshes")}"')
    for a, b in dyn.FIXBLK:
        s = s.replace(a, b)
    s = s.replace('pos="0.01143 0.206348 0.060211" mass="0.5885"', 'pos="0.011429 0.206347 0.060211" mass="0.5885"')
    for opt in name.split("+"):
        if opt == "nocblk":
            s, n = re.subn(r'\s*<geom name="cblk_b"[^>]*/>', "", s); assert n == 1
        else:
            s = dyn._opt(s, opt)
    s = lowcrd(s)
    p = os.path.join(out, name + "+lowcrd.xml")
    open(p, "w").write(s); print(p)
