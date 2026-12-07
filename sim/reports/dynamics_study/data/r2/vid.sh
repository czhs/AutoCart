#!/bin/bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd ~/autocart/proj/sim && export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
R=~/autocart/runs/dynamics/r2; V=$R/v
vid() { v=$1; names=$2; out=$R/video/$v; mkdir -p $out; DYN_ROBOT=$V/$v.xml nice -n 10 python reports/dynamics_study/dyn.py video --names $names --workers 4 --out $out 2>&1 | grep -E "errors"; }
vid base+basket4+soft psh_step_high_reach_180 &
vid cc+elbow0+basket4+soft psh_step_high_reach_180,ter_elev_enter_yaw30_v0.25_tau1.74 &
wait
vid cc+elbow0+soft self_snag_high_reach_v+0.10_none,self_snag_high_reach_v+0.10_tilt,self_board_down_z0.90_r0.339_none,self_board_down_z0.90_r0.339_tilt &
vid base+soft self_snag_high_reach_v+0.10_none,ter_threshold13_yaw0_v0.25_tau1.74 &
wait
echo VDONE
