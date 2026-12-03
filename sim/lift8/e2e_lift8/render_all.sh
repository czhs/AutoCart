#!/bin/bash
source ~/autocart/mech/env.sh
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
cd ~/autocart/lift8
P="nice -n 10 python drop.py"
$P --pose out080 --mu 0.15 --brake 0 --t 2.0 --vid_speed 0.25 --video vid/nb_shelf.mp4 --label "TR8x8 NO BRAKE - cut at the high-shelf grasp (0.25x)" > vid/nb_shelf.json &
$P --pose stow096 --mu 0.15 --brake 0 --t 1.4 --vid_speed 0.25 --video vid/nb_stow.mp4 --label "TR8x8 NO BRAKE - cut stowed at the top (0.25x)" > vid/nb_stow.json &
$P --pose out080 --mu 0.10 --brake 1 --t 12 --vid_speed 1.0 --video vid/b_shelf.mp4 --label "TR8x8 + COIL-SHORT BRAKE - cut at the grasp (1x)" > vid/b_shelf.json &
$P --pose stow096 --mu 0.10 --brake 1 --t 405 --dt 0.001 --vid_speed 20 --video vid/b_stow.mp4 --label "TR8x8 + COIL-SHORT BRAKE - stowed, top to bottom (20x)" > vid/b_stow.json &
wait
cd vid
printf "file nb_shelf.mp4\nfile nb_stow.mp4\n" > l1.txt; ffmpeg -loglevel error -y -f concat -safe 0 -i l1.txt -c copy lift8_powercut_nobrake.mp4
printf "file b_shelf.mp4\nfile b_stow.mp4\n" > l2.txt; ffmpeg -loglevel error -y -f concat -safe 0 -i l2.txt -c copy lift8_powercut_brake.mp4
cp ~/autocart/lift8/e2e_out/nom48/so100_order.mp4 lift8_order_48mms.mp4
ls -la
