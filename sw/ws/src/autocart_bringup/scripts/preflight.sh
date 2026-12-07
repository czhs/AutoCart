#!/bin/bash
# AutoCart pre-flight (real robot). Run BEFORE the demo, with the robot on blocks or in a clear spot:
#   1) the three udev symlinks exist        2) then start demo.launch.py in another terminal and press Enter
#   3) stack_check.py preflight: Nav2 lifecycle active, map->base_footprint TF, /scan ~10 Hz, /odom (= bridge STATE)
#      >= 40 Hz, head camera_info CALIBRATED (D != 0)
# Manual items it cannot check are printed at the end (tick them off).
fail=0
for d in /dev/autocart_esp32 /dev/autocart_lidar /dev/autocart_cam; do
  if [ -e "$d" ]; then echo "ok   $d -> $(readlink -f $d)"; else echo "FAIL $d missing (udev/99-autocart.rules, labelled port?)"; fail=1; fi
done
[ -e /dev/autocart_wristcam ] && echo "ok   /dev/autocart_wristcam (wrist camera, optional)" || \
  echo "note /dev/autocart_wristcam missing: wrist view off, picks unaffected (head-camera tag + R7 sag offset; USB hub port 2 / J18?)"
EE=$(sed -n 's/^end_effector: *//p' "$(ros2 pkg prefix autocart_description 2>/dev/null)/share/autocart_description/config/end_effector.yaml" 2>/dev/null)
if [ "${EE:-so100}" = "so100" ]; then
  if [ -e /dev/autocart_so100 ]; then echo "ok   /dev/autocart_so100 -> $(readlink -f /dev/autocart_so100) (END_EFFECTOR so100)"
  else echo "FAIL /dev/autocart_so100 missing (END_EFFECTOR so100: Waveshare adapter on the ARM port?)"; fail=1; fi
fi
# elec rev C10: head pan bus (hub port 3 'HEAD'); missing = the head stays put, the demo runs on (not a FAIL)
if [ -e /dev/autocart_head ]; then
  echo "ok   /dev/autocart_head -> $(readlink -f /dev/autocart_head) (head pan STS3215 ID 7, 7.0 V)"
  [ "$(readlink -f /dev/autocart_head)" = "$(readlink -f /dev/autocart_so100 2>/dev/null)" ] && \
    { echo "FAIL /dev/autocart_head and /dev/autocart_so100 are the same tty (udev: key both on the hub port path)"; fail=1; }
else echo "note /dev/autocart_head missing: head pan fixed where it is (Waveshare head adapter on hub port 3 'HEAD'?)"; fi
[ $fail -ne 0 ] && { echo "PREFLIGHT FAILED (devices)"; exit 1; }
if [ "$1" != "--no-wait" ]; then read -r -p "Start 'ros2 launch autocart_bringup demo.launch.py map:=<venue map>' now, then press Enter "; fi
python3 "$(dirname "$0")/stack_check.py" preflight --camera --timeout 90 || fail=1
cat <<'TXT'
Manual checklist:
  [ ] shelf/table fronts skirted floor -> >= 250 mm (cardboard/foamcore, flush with the front face): the lidar plane
      (185 mm) passes under the 350 mm shelf board, so un-skirted shelves are INVISIBLE to the costmap
  [ ] shelf tags 80-100 mm, flat, on every bay; targets.yaml slot offsets measured
  [ ] robot butted into the L-jig at the dock mark (map_start_at_dock) or 2D Pose Estimate given in RViz
  [ ] arm stowed (reach 0) and lift <= 0.45 m before any nav goal
  [ ] E-STOP RECOVERY label on the robot (elec rev C8): the lift and the SO-100 hold through the e-stop. Release ->
      Resume; if the page asks, torque the arm off (/so100/enable false), seat it on its rest, Resume again
  [ ] on blocks: a 0.3 -> 0 m/s step (release the joystick deadman at full speed) ramps down, no jerk
      (firmware wheel_accel <= 0.8 m/s^2 is the ONLY tip-over decel guarantee on stop / teleop paths)
  [ ] e-stop on the mast cuts the wheels and the stage (lift + SO-100 stay powered and hold: unplug J1 when done)
TXT
[ $fail -eq 0 ] && echo "PREFLIGHT OK" || { echo "PREFLIGHT FAILED"; exit 1; }
