#!/bin/bash
# final: recommended config = corner casters only (cc), stock front gap and battery; ELBOW forearm at 0 deg; soft tyres
R=~/autocart/runs/dynamics/r2; V=$R/v
pkill -f "r2/batch[345].sh"; sleep 1; pkill -f "dyn.py run"; sleep 3
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
mk() { python reports/dynamics_study/dyn.py variant --variant "$1" --out "$V/$1.xml" >/dev/null; }
run() { v=$1; sets=$2; out=$R/$3/$v; rm -rf $out; mkdir -p $out; mk "$v"; echo "== $(date +%T) $v $sets"; DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py run --sets $sets --out $out 2>&1 | grep -E "errors|Error" ; }
rm -rf $R/full; mv $R/self $R/self_stale_force 2>/dev/null
for v in base+soft cc+soft cc+elbow0+soft cc+elbow0+basket4+soft; do run $v self self; done
for v in cc+elbow0+soft cc+elbow0+basket4+soft; do run $v terrain2,terrain2_stock,demand terrain; done
for v in base+soft cc+elbow0+soft cc+elbow0+basket4+soft; do run $v tausweep tausweep; done
for v in cc+elbow0+soft cc+elbow0+basket4+soft; do run $v brake,push full; done
echo "ALL DONE $(date +%T)"
