#!/usr/bin/env bash
# Switch the end-effector module in ONE action that cannot be left half done (CONTRACT 10):
#   sw/tools/switch_module.sh so100|elbow [--no-build]
# 1. sets `end_effector:` in sw/constants.yaml   2. regenerates every consumer (mission.yaml, bridge.yaml CONFIG 26,
# end_effector.yaml, so100 constants) and verifies with --check   3. colcon build (symlink-free, the 6 affected packages)
# 4. prints what to restart. The launch files have NO end_effector override: the generated file is the only switch, and
# the mission aborts at PREFLIGHT with "module mismatch" if it and the bridge (CONFIG 26) ever disagree.
# The mechanical swap itself is a kit swap (~30-45 min + TCP check, cad/out/arm_so100_report.json assembly step 9).
set -euo pipefail
ee="${1:-}"
case "$ee" in so100|elbow) ;; *) echo "usage: $0 so100|elbow [--no-build]"; exit 2;; esac
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SW="$(dirname "$HERE")"
C="$SW/constants.yaml"
old=$(sed -n 's/^end_effector:[[:space:]]*\([a-z0-9]*\).*/\1/p' "$C")
[ -n "$old" ] || { echo "no top-level end_effector: line in $C"; exit 1; }
python3 - "$C" "$ee" <<'PY'
import re, sys
p, ee = sys.argv[1], sys.argv[2]
t = open(p).read()
t2, n = re.subn(r'(?m)^end_effector:[ \t]*[a-z0-9]+', 'end_effector: ' + ee, t)
assert n == 1, 'expected exactly one top-level end_effector line'
open(p, 'w').write(t2)
PY
python3 "$HERE/gen_constants.py"
python3 "$HERE/gen_constants.py" --check
echo "end_effector: $old -> $ee (sw/constants.yaml + generated consumers)"
if [ "${2:-}" != "--no-build" ]; then
  if command -v colcon > /dev/null; then
    (cd "$SW/ws" && colcon build --packages-select autocart_interfaces autocart_description autocart_hw_bridge \
       autocart_so100 autocart_mission autocart_bringup)
  else
    echo "colcon not found (ROS not sourced): rebuild the workspace before launching"; exit 1
  fi
fi
cat <<MSG
NEXT: restart bridge + so100 driver + mission (robot.launch.py and mission.launch.py), then run
  sw/ws/src/autocart_mission/test/bench_so100.sh (so100) or bench_integration.sh (elbow) before any order.
Firmware: CONFIG 26 = $ee is sent by the bridge; the firmware refuses ARM (detail 7) if it differs from the fitted module.
Wrist camera (optional, constants.yaml wrist_camera): $(sed -n 's/^wrist_camera: *//p' "$SW/ws/src/autocart_description/config/end_effector.yaml")
  so100 -> USB hub port 2 'WRIST' (J18); elbow -> hub port 1 'ARM' (J17). Missing camera = picks unaffected.
MSG
