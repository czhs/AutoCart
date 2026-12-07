#!/bin/bash
# Bench integration, END_EFFECTOR so100: real bridge + fake_esp32 + so100_driver (fake bus, an item in the jaws off the
# rest) + the mission node in navigation:=bench. One full pick: LOOK -> chain (lift, reach, descend, close, verify,
# lift-out, retract, drop into the basket, stow) over the real ROS interfaces (/so100/follow_path, /so100/enable,
# /so100/status, /autocart/move_joints). Then an order that breaks the item rule must be refused with 400.
#   test/bench_so100.sh [OUT_DIR]          (needs the workspace sourced)
set -u
OUT=${1:-/tmp/autocart_so100_bench}
mkdir -p "$OUT"
PORT=$((18000 + RANDOM % 1000))
LINK=/tmp/autocart_esp32_so100_$$
BASE=http://127.0.0.1:$PORT
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null; done; sleep 2;
            for p in "${pids[@]}"; do kill -9 -- -$p 2>/dev/null; done; rm -f "$LINK"; }
trap cleanup EXIT
setsid ros2 run autocart_hw_bridge fake_esp32 --link "$LINK" --c10 > "$OUT/fake_esp32.log" 2>&1 &
pids+=($!)
# elec rev C10: head_pan_joint from the head_driver (simulated bus), not the ESP32
setsid ros2 run autocart_so100 head_driver --ros-args -p fake:=true > "$OUT/head.log" 2>&1 &
pids+=($!)
sleep 2
setsid ros2 launch autocart_hw_bridge bridge.launch.py port:="$LINK" > "$OUT/bridge.log" 2>&1 &
pids+=($!)
setsid ros2 run autocart_so100 so100_driver --ros-args -p fake:=true -p fake_grip_item:=0.6 \
  --params-file "$(ros2 pkg prefix autocart_so100)/share/autocart_so100/config/so100.yaml" > "$OUT/so100.log" 2>&1 &
pids+=($!)
sleep 3
cat > "$OUT/bench_params.yaml" <<'YAML'
mission:
  ros__parameters:
    end_effector: so100
    navigation: bench
    web_host: 127.0.0.1
    bench_tags: '{"3": [-0.110, -0.420, 0.320]}'
    mission:
      step_mode: false
YAML
setsid ros2 run autocart_mission mission --ros-args --params-file \
  "$(ros2 pkg prefix autocart_mission)/share/autocart_mission/config/mission.yaml" \
  --params-file "$OUT/bench_params.yaml" -p web_port:=$PORT > "$OUT/mission.log" 2>&1 &
pids+=($!)
up=0; for i in $(seq 1 40); do curl -sf $BASE/api/status > /dev/null && { up=1; break; }; sleep 0.5; done
[ $up = 1 ] || { echo "mission node did not come up"; tail -20 "$OUT/mission.log"; exit 1; }
rc=0
echo "== order 1: 0.25 kg, 80 mm deep, 55 mm along the jaws, 110 mm tall, low shelf (R5 rev 3 limit; must be picked)"
curl -s -X POST -H 'Content-Type: application/json' \
  -d '{"items":[{"shelf_id":"A","tag_id":3,"mass":0.25,"depth":0.08,"size":[0.066,0.055,0.11]}]}' $BASE/api/order; echo
done_=""
for i in $(seq 1 400); do
  done_=$(curl -sf $BASE/api/status | python3 -c 'import json,sys; s=json.load(sys.stdin); print("1" if s["state"]=="IDLE" and s["last_report"] else "")')
  [ -n "$done_" ] && break; sleep 1
done
curl -sf $BASE/api/status > "$OUT/status1.json"
python3 - "$OUT/status1.json" <<'PY' || rc=1
import json, sys
s = json.load(open(sys.argv[1])); r = s['last_report']; it = r['items'][0]
print('order1', r['outcome'], it['status'], it['reason'], 'grip_attempts', it['grip_attempts'])
for e in s['events'][-12:]:
    print('   ', e['msg'])
assert r['outcome'] == 'completed' and it['status'] == 'picked', it
assert s['so100'].get('seated'), s['so100']
PY
echo "== order 2: 0.06 kg at 120 mm deep breaks R5 rev 3 (deep row 0.05 kg) -> 400"
code=$(curl -s -o "$OUT/order2.json" -w '%{http_code}' -X POST -H 'Content-Type: application/json' \
  -d '{"items":[{"shelf_id":"A","tag_id":3,"mass":0.06,"depth":0.12,"size":[0.06,0.05,0.10]}]}' $BASE/api/order)
cat "$OUT/order2.json"; echo
[ "$code" = 400 ] || { echo "expected 400, got $code"; rc=1; }
grep -c "SO-100 chain" "$OUT/mission.log"
echo "bench_so100 rc=$rc"
exit $rc
