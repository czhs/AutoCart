# autocart_so100

SO-ARM100 end-effector module (END_EFFECTOR = `so100`, the default in `sw/constants.yaml`; the REV5.1 elbow module is the
fallback, same switch). Design: `cad/so100/B_final/so100_on_stage.md`. Interfaces: `sw/CONTRACT.md` section 10.

| Module | What |
|---|---|
| `sts.py` | minimal Feetech STS3215 protocol (ping, read, write, sync read/write) over pyserial + `FakeBus` |
| `calib.py`, `calibrate.py` | `so100_calib.json` (raw <-> URDF rad) and the `so100_calibrate` CLI (day-0 scan, jig A/B) |
| `kinematics.py` | vendor-URDF FK, mount on the stage, TCP, IK (numpy DLS), gravity torques (port of `so100_kin` / `robot_b`) |
| `chains.py` | the verified pick -> basket chain generated for the measured item, inside the verified envelope |
| `driver.py`, `driver_node.py` | `so100_driver`: gate, snap-free enable, paths, R1/R3/R4 hard limits, watchdogs |
| `head_driver.py`, `head_driver_node.py`, `head_calibrate.py` | elec rev C10 `head_driver`: head_pan_joint = STS3215 7.4 V, ID 7, on its OWN bus `/dev/autocart_head` (second Waveshare adapter, 7.0 V, hub port 3 'HEAD'); `/head/pan_cmd` (Float64 rad) in, `/joint_states` + `/head/status` out (CONTRACT 15) |

```
ros2 launch autocart_so100 so100.launch.py              # real arm, /dev/autocart_so100 (robot.launch.py starts it)
ros2 launch autocart_so100 so100.launch.py fake:=true   # simulated bus (sim.launch.py starts it)
ros2 service call /so100/enable std_srvs/srv/SetBool "{data: true}"
ros2 launch autocart_so100 head.launch.py [fake:=true]  # head pan (robot.launch.py / sim.launch.py start it)
head_calibrate [center --yes]                          # head_driver stopped: read / make the present pose pan 0
```

Head (rev C10): parameters are generated from `sw/constants.yaml` `pan:` into `config/head.yaml`. Torque on at the present
position when the servo answers inside `supply_V` (6.0-7.6 V); outside it the head relaxes and `/head/status` carries the
fault (`overvolt` stays true once it has seen > 7.6 V: the 7.4 V servo must never be on the 12 V rail). Head bus lost:
the last position stays on `/joint_states`, pan goals fail fast in the bridge and the mission goes on with the head
where it is. Callers keep using `/autocart/move_joints` with `head_pan_joint`.

## Day 0 (driver stopped, bench supply 7.0 V first, then the pack)

1. `so100_calibrate scan`: IDs 1-6 answer; `Max_Voltage_Limit` >= 12 V class (else section 5.5: not usable);
   protective-torque registers 34/35/36 (gate G2), voltage limits vs the pack (G3).
2. `lerobot-calibrate` once (own env, driver stopped), then the jig: seat the arm on the rest -> `so100_calibrate record A`;
   set pose B (`so100_calibrate pose-b` prints it) -> `record B`; `so100_calibrate solve --out ~/so100_calib.json`
   (every joint within 2 deg) and copy it to `config/so100_calib.json` (or `calib:=` at launch). Redo after every
   `lerobot-calibrate`. `so100_calibrate check`: TCP within 5 mm of a ruler.
3. `so100_calibrate write-limits --yes`: shoulder_pan `Max_Torque_Limit` 35 % in EEPROM (R4).

## Motion

The mission (`autocart_mission/so100_mission.py`) only ever runs chains from `chains.ChainBuilder.build()`. The builder
uses the B_final algorithm (`paths_b.py`) and acceptance (IK < 1 mm / 2 deg, < 0.25 rad between 10 mm samples, positive
wrist-roll family), checks R1 on every sample at build time, and rejects anything outside `chains.ENVELOPE` (depth
50-150 mm, docking shift -10..+5 (R8 rev 3), lateral +-15, item d 25-60 mm and width w 25-60 mm (w = the JAW axis: the jaws close along CAD Y, close-out CR-SO100-SIM1; the descend aims the TCP 12 mm to CAD -Y = open-gap centre), height + R7 loaded sag <= 120,
sag 0-20, drop x 150-290). Chains leave from the stow CONTACT pose (spec `SO100_STOW_Q_RAD` 0, 0.10, 0, 0.96, 0) and end
at the commanded stow (`SO100_STOW_CMD_Q_RAD`, 0.01 rad into the pad); both come from `sw/constants.yaml` through the
generated `constants_gen.py` (also the calibration pose A, the driver seated check and the mission).
`tools/verify_chains_cad.py` replays every runtime chain of a 276-case grid over that envelope through the B_final
collision model patched to the as-built module by `cad/src/arm_so100.py` (rest post + pad, carrier, deck, nose), and
checks every IN3a / U3 move against the real pad (`rest_departure`): result in `test/verify_chains_cad.json` (rev 3: 268
built chains all pass, min link 5.5 / item 18.7 / item-self 8.3 / stage-shelf 13.0 mm; 8 front-of-envelope +15 mm
lateral cases with 60 mm items are refused by the builder - wrist limit - which the mission avoids by nudging the item to
5 mm on the -Y side). `tools/export_verified.py` refreshes `config/verified_chains.json` from
`cad/so100/B_final/paths_results.json` (stow from the spec).

## Driver behaviour to know on the bench

- R3 load watchdog starts in `load_trip_action: warn` (Present_Load is drive duty, evaluated only below 0.2 rad/s). Day 1:
  `ros2 topic echo /so100/status` (or bag it) over 10 empty + 10 loaded chains, read `load_over_max_pct`, set
  `load_trip_pct` in `sw/constants.yaml`, then `load_trip_action: freeze`.
- A freeze (people HOLD, cancel, gate close, `/so100/stop`, OVERLOAD) never relaxes a grip.
- The gripper holds an item at 25 % Torque_Limit (50 % for the close itself).
- A calibration whose pose A is not the current stow contact pose is refused (re-run the jig after the rev 3 rest pad).

Tests: `python3 -m pytest test/` (no ROS, no hardware).
