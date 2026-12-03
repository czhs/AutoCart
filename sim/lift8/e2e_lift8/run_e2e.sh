#!/bin/bash
source ~/autocart/mech/env.sh
export ROS_DOMAIN_ID=61
export E2E_SO100_OVERLAY=$HOME/autocart/so100/overlay_gap12
export E2E_SO100_MJCF=$HOME/autocart/proj/sim/model/autocart_so100.xml
export E2E_LIFT_LEAD_MM=8 E2E_LIFT_BRAKE=1
cd ~/autocart/lift8/e2e
python3 e2e_run.py so100_order --out ~/autocart/lift8/e2e_out/nom48 --map $HOME/autocart/proj/sim/reports/e2e_data/map/store --robot so100 --dock-assist --limits $HOME/autocart/lift8/e2e/limits_lift8.yaml --web-port 8261 --timeout 1200
