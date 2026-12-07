#!/usr/bin/env bash
# Bench integration: real bridge + fake_esp32 (kinematic ESP32 emulator) + mission node in navigation:=bench mode.
# The emulated gripper stops on a 50 mm object (GRIP_CONTACT). Order 1 (width 0.05) must be 'picked': VERIFY ok ->
# lift-off slip test -> RETRACT -> LOWER -> DROP on the real bridge. Order 3 (ordered width 0.03) must fail the width
# check twice -> skipped grip_failed (the retry path on the real bridge).
# Order 2 unplugs the battery (SIGUSR1; elec rev C9: no e-stop) mid-order, checks PAUSED, plugs it back, sends the operator resume and expects the
# order to finish. Every grip attempt is logged to $OUT/picks.csv.
# Usage (after colcon build, with the workspace sourced):  bash test/bench_integration.sh [outdir]
set -u
OUT=${1:-/tmp/autocart_mission_bench}
mkdir -p "$OUT"
export ROS_DOMAIN_ID=$((120 + $$ % 100))   # private domain per run: stale nodes cannot interfere
export ROS_LOCALHOST_ONLY=1
LINK=/tmp/autocart_esp32_mission_$$
PORT=${WEB_PORT:-18080}
BASE=http://127.0.0.1:$PORT
pids=()
# every child runs in its own session (setsid) so the whole process group (ros2 run/launch + node) can be stopped;
# background jobs of a non-interactive shell ignore SIGINT, so use TERM then KILL on the groups.
cleanup() { for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done; sleep 3
            for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; }
trap cleanup EXIT

# a 50 mm object between the fingers: fake_esp32 --object if it has it, else the test-only wrapper next to this script
HERE=$(cd "$(dirname "$0")" && pwd)
OBJ=(--object 0.05)
if python3 -m autocart_hw_bridge.fake_esp32 --help 2>/dev/null | grep -q -- '--object'; then
  FAKE_CMD=(python3 -m autocart_hw_bridge.fake_esp32)
else
  FAKE_CMD=(python3 "$HERE/fake_esp32_object.py")
fi
rm -f "$OUT/picks.csv"
setsid "${FAKE_CMD[@]}" --link "$LINK" --pan-servo --no-tilt "${OBJ[@]}" > "$OUT/fake_esp32.log" 2>&1 &
FAKE=$!; pids+=($FAKE)
sleep 1.5
setsid ros2 launch autocart_hw_bridge bridge.launch.py port:="$LINK" > "$OUT/bridge.log" 2>&1 &
pids+=($!)
sleep 3
# Run the elbow fallback as a WHOLE robot: the bridge's CONFIG 26 must say elbow too (the generated default is the switch
# in sw/constants.yaml); otherwise the mission's PREFLIGHT module check aborts with "module mismatch" - as it should.
if [ "$(ros2 param get /bridge config.end_effector 2>/dev/null | grep -o '[0-9.]*$')" != "1.0" ]; then
  ros2 param set /bridge config.end_effector 1.0 || { echo "could not set the bridge to the elbow module"; exit 1; }
fi
cat > "$OUT/bench_params.yaml" <<'YAML'
mission:
  ros__parameters:
    end_effector: elbow              # this bench exercises the REV5.1 elbow fallback (fake_esp32 gripper/elbow);
                                     # the SO-100 default has its own bench: test/bench_so100.sh
    navigation: bench
    web_host: 127.0.0.1
    bench_tags: '{"3": [-0.110, -0.42, 0.45], "5": [-0.110, -0.40, 0.40]}'
    mission:
      pick_log_csv: PICKS_CSV
YAML
sed -i "s#PICKS_CSV#$OUT/picks.csv#" "$OUT/bench_params.yaml"
setsid ros2 run autocart_mission mission --ros-args --params-file "$OUT/bench_params.yaml" -p web_port:=$PORT \
  > "$OUT/mission.log" 2>&1 &
MISSION=$!; pids+=($MISSION)
up=0
for i in $(seq 1 30); do curl -sf $BASE/api/status >/dev/null && { up=1; break; }; sleep 1; done
[ $up = 1 ] || { echo "mission node did not come up"; tail -20 "$OUT/mission.log"; exit 1; }

state() { curl -sf $BASE/api/status | python3 -c 'import json,sys; s=json.load(sys.stdin); print(s["state"], s["phase"], s["pause_reason"])'; }
wait_idle() {  # $1 = timeout s
  for i in $(seq 1 "$1"); do
    s=$(curl -sf $BASE/api/status | python3 -c 'import json,sys; s=json.load(sys.stdin); print(s["state"] == "IDLE" and s["last_report"] is not None and s["last_report"]["order_id"] or "")')
    [ -n "$s" ] && [ "$s" != "$2" ] && { echo "$s"; return 0; }
    sleep 1
  done
  return 1
}
rc=0
echo "== order 1 (end to end with an object: must be picked)"
curl -s -X POST -H 'Content-Type: application/json' -d '{"items":[{"shelf_id":"A","tag_id":3,"width":0.05}]}' $BASE/api/order; echo
o1=$(wait_idle 300 "") || { echo "order 1 did not finish"; rc=1; }
curl -s $BASE/api/status | python3 -c 'import json,sys; r=json.load(sys.stdin)["last_report"]; print(json.dumps(r, indent=1))' > "$OUT/report1.json"
python3 - "$OUT/report1.json" <<'EOF' || rc=1
import json, sys
r = json.load(open(sys.argv[1]))
it = r['items'][0]
print('order1', r['outcome'], it['status'], it['reason'], it['grip_attempts'])
assert r['outcome'] == 'completed', r
assert it['status'] == 'picked' and it['grip_attempts'] == 1, it
EOF
if [ -s "$OUT/picks.csv" ]; then echo "picks.csv:"; cat "$OUT/picks.csv"; else echo "no picks.csv"; rc=1; fi

echo "== order 2 (battery unplugged mid-order, plugged back, operator resume)"
curl -s -X POST -H 'Content-Type: application/json' -d '{"items":[{"shelf_id":"A","tag_id":5}]}' $BASE/api/order; echo
for i in $(seq 1 60); do s=$(state); case "$s" in *LIFT*|*REACH*|*LOOK*) break;; esac; sleep 0.5; done
echo "before e-stop: $s"
kill -USR1 $FAKE; sleep 3
s=$(state); echo "after e-stop: $s"
case "$s" in PAUSED*) ;; *) echo "expected PAUSED"; rc=1;; esac
kill -USR1 $FAKE; sleep 2
curl -s -X POST -H 'Content-Type: application/json' -d '{}' $BASE/api/resume; echo
o2=$(wait_idle 300 "$o1") || { echo "order 2 did not finish"; rc=1; }
curl -s $BASE/api/status > "$OUT/status2.json"
python3 - "$OUT/status2.json" <<'EOF' || rc=1
import json, sys
s = json.load(open(sys.argv[1]))
r = s['last_report']
it = r['items'][0]
print('order2', r['outcome'], it['status'], it['reason'], 'interruptions', it['interruptions'])
for e in s['events']:
    print('  ', e['t'], e['level'], e['msg'])
assert r['outcome'] == 'completed', r
assert it['interruptions'] >= 1, it
assert it['status'] == 'picked', it
EOF
echo "== order 3 (wrong ordered width: grip check must fail twice -> grip_failed)"
curl -s -X POST -H 'Content-Type: application/json' -d '{"items":[{"shelf_id":"A","tag_id":3,"width":0.03}]}' $BASE/api/order; echo
o3=$(wait_idle 300 "$o2") || { echo "order 3 did not finish"; rc=1; }
curl -s $BASE/api/status | python3 -c 'import json,sys; r=json.load(sys.stdin)["last_report"]; print(json.dumps(r, indent=1))' > "$OUT/report3.json"
python3 - "$OUT/report3.json" <<'EOF' || rc=1
import json, sys
r = json.load(open(sys.argv[1]))
it = r['items'][0]
print('order3', r['outcome'], it['status'], it['reason'], it['grip_attempts'], it['detail'])
assert r['outcome'] == 'completed', r
assert it['status'] == 'skipped' and it['reason'] == 'grip_failed' and it['grip_attempts'] == 2, it
assert 'width_mismatch' in it['detail'], it
EOF
echo "picks.csv (all orders):"; cat "$OUT/picks.csv"
echo "bench_integration rc=$rc"
exit $rc
