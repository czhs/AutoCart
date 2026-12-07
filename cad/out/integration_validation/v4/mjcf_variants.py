"""Write the two harness variants of the generated sim/model/autocart.xml (the scenario harness does not command the elbow):
  autocart_shelf.xml  : elbow held at 0 (forearm out to the shelf), arm hard range capped at the firmware cap 0.209 + 3 mm
  autocart_travel.xml : elbow held STOWED (180 deg, forearm over the basket) - every drive / terrain / e-stop / people scenario
Usage: python mjcf_variants.py <sim/model/autocart.xml> <out_dir>
"""
import os, re, sys

src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
s = open(src).read()
s = s.replace('meshdir="meshes"', 'meshdir="%s"' % os.path.join(os.path.dirname(os.path.abspath(src)), "meshes"))
sh = re.sub(r'(<position name="elbow_act"[^>]*ctrlrange=")[^"]*"', r'\g<1>0 0"', s)
sh = re.sub(r'(<joint name="arm_joint" type="slide" axis="0 -1 0" range=")[^"]*"', r'\g<1>-0.003 0.212"', sh)
open(os.path.join(out, "autocart_shelf.xml"), "w").write(sh)
tr = s.replace('<body name="forearm_link" pos="0 0 0">', '<body name="forearm_link" pos="0 0 0" quat="0 0 0 1">')
tr = re.sub(r'(<joint name="elbow_joint" type="hinge" axis="0 0 -1" range=")[^"]*"', r'\g<1>-3.14159 0"', tr)
tr = re.sub(r'(<position name="elbow_act"[^>]*ctrlrange=")[^"]*"', r'\g<1>0 0"', tr)
assert tr.count('quat="0 0 0 1"') == 1
open(os.path.join(out, "autocart_travel.xml"), "w").write(tr)
print("ok")
