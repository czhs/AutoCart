#!/bin/bash
R=~/autocart/runs/dynamics/r2; V=$R/v
while pgrep -f "r2/batch3.sh" >/dev/null; do sleep 10; done
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
for v in base+soft cc+gap13+battaft90+elbow0+soft cc+gap13+battaft90+elbow0+basket4+soft; do
  python reports/dynamics_study/dyn.py variant --variant "$v" --out "$V/$v.xml" >/dev/null
  out=$R/tausweep/$v; rm -rf $out; mkdir -p $out; echo "== $(date +%T) $v tausweep"
  DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets tausweep --out $out 2>&1 | grep -E "errors|Error"
done
echo "SWEEP DONE $(date +%T)"
