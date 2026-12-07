#!/bin/bash
# rev2 final batch: every variant on compliant tyres ('soft'), world-fixed pushes, stable snag/board gains
R=~/autocart/runs/dynamics/r2; V=$R/v
pkill -f "r2/batch2.sh"
while pgrep -f "r2/batch.sh" >/dev/null; do
  if grep -q "basket4+soft terrain" $R/batch.log; then pkill -f "r2/batch.sh"; sleep 1; pkill -f "dyn.py run --sets terrain2"; fi
  sleep 5
done
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
mk() { python reports/dynamics_study/dyn.py variant --variant "$1" --out "$V/$1.xml" >/dev/null; }
run() { v=$1; sets=$2; out=$R/$3/$v; rm -rf $out; mkdir -p $out; mk "$v"; echo "== $(date +%T) $v $sets"; DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets $sets --out $out 2>&1 | grep -E "errors|Error" ; }
REC=cc+gap13+battaft90+elbow0
run cc+gap13+battaft90+basket4+soft terrain2,terrain2_stock,demand terrain
mv $R/var $R/var_rigid_robotframe_push 2>/dev/null; mv $R/self $R/self_rigid_unstable 2>/dev/null
for v in base cc $REC $REC+basket4; do run $v+soft self self; done
for v in base base+basket2 base+basket4 base+elbow0 base+elbow180 cc cc+basket2 cc+basket4 cc+elbow0 cc+elbow180 cc+elbow0+basket4 cc+gap13+battaft90 $REC $REC+basket4; do run $v+soft var var; done
for v in $REC $REC+basket4; do run $v+soft brake,push full; done
echo "ALL DONE $(date +%T)"
