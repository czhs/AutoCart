#!/bin/bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
R=~/autocart/runs/dynamics/r2; V=$R/v; mkdir -p $V
mk() { python reports/dynamics_study/dyn.py variant --variant "$1" --out "$V/$1.xml" >/dev/null; }
run() { v=$1; sets=$2; out=$R/$3/$v; mkdir -p $out; mk "$v"; echo "== $(date +%T) $v $sets"; DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets $sets --out $out 2>&1 | grep -E "errors|Error" ; }
REC=cc+gap13+battaft90+elbow0
for v in base cc cc+gap13+battaft90+elbow0; do run $v self self; done
for v in base base+basket2 base+basket4 base+elbow0 base+elbow180 cc cc+basket2 cc+basket4 cc+elbow0 cc+elbow180 cc+elbow0+basket4 cc+gap13+battaft90 $REC $REC+basket4; do run $v var var; done
for v in base+soft cc+gap13+battaft90+soft cc+gap13+battaft90+basket4+soft; do run $v terrain2,terrain2_stock,demand terrain; done
for v in $REC $REC+basket4; do run $v brake,push full; done
echo "ALL DONE $(date +%T)"
