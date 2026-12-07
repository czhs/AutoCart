#!/bin/bash
R=~/autocart/runs/dynamics/r2; V=$R/v
while pgrep -f "r2/batch[34].sh" >/dev/null; do sleep 10; done
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
mv $R/self $R/self_stale_force 2>/dev/null
for v in base+soft cc+soft cc+gap13+battaft90+elbow0+soft cc+gap13+battaft90+elbow0+basket4+soft; do
  out=$R/self/$v; mkdir -p $out; echo "== $(date +%T) $v self"
  DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets self --out $out 2>&1 | grep -E "errors|Error"
done
echo "SELF DONE $(date +%T)"
