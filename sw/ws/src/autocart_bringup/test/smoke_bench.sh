#!/bin/bash
# End-to-end bench smoke test, ASSERTING: fake_esp32 + bridge + scan_stub + slam(mapping) + nav2 + perception.
# Runs the whole launch N times (default 10: a 1-in-2 lifecycle race was seen once) and per run checks
#   all six Nav2 lifecycle nodes active, /scan_filtered has NaN sectors, goal (1.0, 0.6) SUCCEEDED with 0 recoveries
#   in < 12 s, final xy/yaw inside the goal tolerance, and no ERROR line from controller_server / bt_navigator.
# /cmd_vel_nav, /cmd_vel_smoothed and /cmd_vel are recorded (min/max/creep stats) to show which stage zeroes the
# command. Exit 0 only if every run passes. Results: $OUT/run_<i>/{launch.log,result.json}, $OUT/summary.txt
source ~/miniconda3/etc/profile.d/conda.sh && conda activate autocart
cd "${WS:-$HOME/autocart/runs/navperc/ws}" && source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1 RCUTILS_COLORIZED_OUTPUT=0
OUT=${OUT:-$HOME/autocart/runs/navperc/smoke}; N=${N:-10}
rm -rf "$OUT"; mkdir -p "$OUT"
CHECK="$(ros2 pkg prefix autocart_bringup)/lib/autocart_bringup/stack_check.py"
killall_domain() {
  for p in $(pgrep -u "$USER"); do
    [ "$p" = "$$" ] && continue
    { tr "\0" "\n" < /proc/$p/environ; } 2>/dev/null | grep -qE "^ROS_DOMAIN_ID=${ROS_DOMAIN_ID}$" && kill -9 "$p" 2>/dev/null
  done
}
pass=0
for i in $(seq 1 "$N"); do
  R="$OUT/run_$i"; mkdir -p "$R"
  rm -f /tmp/autocart_esp32_fake
  nice -n 10 ros2 launch autocart_bringup demo.launch.py sim:=true stub:=true > "$R/launch.log" 2>&1 &
  LP=$!
  nice -n 10 python3 "$CHECK" smoke --x 1.0 --y 0.6 --timeout 90 --out "$R/result.json" > "$R/check.log" 2>&1
  rc=$?
  kill -INT $LP; sleep 5; kill -9 $LP 2>/dev/null; killall_domain; sleep 2
  errs=$(grep -E "^\[(controller_server|bt_navigator|planner_server|collision_monitor)[^]]*\] \[ERROR\]" "$R/launch.log" | wc -l)
  verdict=PASS
  [ $rc -ne 0 ] && verdict=FAIL
  [ "$errs" -ne 0 ] && verdict="FAIL(nav ERROR lines: $errs)"
  [ "$verdict" = PASS ] && pass=$((pass + 1))
  line=$(python3 - "$R/result.json" <<'PY'
import json, sys
try:
    r = json.load(open(sys.argv[1]))
except Exception as e:  # noqa: BLE001
    print('no result: %s' % e); sys.exit()
bad = [k for k, v in r['checks'].items() if not v]
c = r.get('cmd', {}).get('/cmd_vel', {})
print('t=%ss rec=%s err_xy=%s err_yaw=%s nan=%s cmd_vel vx_max=%s creep=%s failed=%s' % (
    r.get('nav_time_s'), r.get('recoveries'), r.get('err_xy'), r.get('err_yaw'), r.get('scan_filtered_nan'),
    c.get('vx_max'), c.get('n_creep_lt_0.05'), bad))
PY
)
  echo "run $i: $verdict  $line" | tee -a "$OUT/summary.txt"
done
echo "PASSED $pass / $N" | tee -a "$OUT/summary.txt"
[ "$pass" -eq "$N" ]
