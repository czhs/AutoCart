#!/bin/bash
while pgrep -f "r2/batch.sh" >/dev/null; do sleep 10; done
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
R=~/autocart/runs/dynamics/r2; V=$R/v
mv $R/self $R/self_unstable_gains
for v in base cc cc+gap13+battaft90+elbow0 cc+gap13+battaft90+elbow0+basket4; do
  [ -f $V/$v.xml ] || python reports/dynamics_study/dyn.py variant --variant "$v" --out "$V/$v.xml" >/dev/null
  echo "== $(date +%T) $v self"; mkdir -p $R/self/$v
  DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets self --out $R/self/$v 2>&1 | grep -E "errors|Error"
done
echo "SELF DONE $(date +%T)"
