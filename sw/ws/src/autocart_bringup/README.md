# autocart_bringup (ROS 2 Humble)

| Launch | What |
|---|---|
| `robot.launch.py` | description + lidar/webcam (`hardware_sensors`, respawn 2 s) + bridge + `scan_mask` -> `/scan_filtered` |
| `sim.launch.py` | description + simulator (`autocart_sim_bridge/launch/sim_world.launch.py` when it exists) + bridge on `/tmp/autocart_esp32_sim`; `stub:=true` or no simulator -> fake_esp32 + `scan_stub` bench |
| `slam.launch.py` | slam_toolbox `mode:=mapping` (default) or `mode:=localization map:=<posegraph, no ext>`; one `config/slam.yaml` |
| `nav.launch.py` | Nav2: RPP (no reversing) -> velocity_smoother -> collision_monitor -> `/cmd_vel`; BTs without BackUp and Spin |
| `teleop.launch.py` | joystick (deadman) / keyboard -> `/teleop/cmd_vel` |
| `demo.launch.py` | robot or sim + slam + nav + perception (`sim:=true`, `stub:=true`, `map:=`, `cliff_guard:=`); prints `AUTOCART STACK READY` |

Configs: `config/nav2.yaml` (convex 6-point footprint incl. basket, 0.30 cruise / 0.35 cap, accel 0.5 / decel 0.8,
goal tolerance 0.10 m / 0.15 rad, min approach 0.10 m/s, plain 2D obstacle layer on `/scan_filtered`), `slam.yaml`,
`scan_mask.yaml` (quoted "nan"), `camera.yaml` + `head_camera_info.yaml` (C270 portrait, **placeholder: tag poses are
disabled until calibrated**), `lidar.yaml`. Tools: `scripts/stack_check.py` (ready / preflight / smoke),
`scripts/preflight.sh`, `udev/99-autocart.rules` (by-path template).

## Bench test (gpu-4090 or any Humble box)

`N=10 bash test/smoke_bench.sh` - fake_esp32 + scan_stub + slam + nav2 + perception, 1.2 m goal next to an obstacle,
10 full launches; ASSERTS per run: 6 Nav2 lifecycle nodes active, NaN sectors in `/scan_filtered`, SUCCEEDED, 0
recoveries, < 12 s, final pose inside tolerance, no Nav2 ERROR lines; records `/cmd_vel_nav`, `/cmd_vel_smoothed`,
`/cmd_vel`. Last results: `test/smoke_bench_results/`.

## Demo set-up checklist (venue)

1. **Skirt every shelf and table front** from the floor to >= 250 mm (cardboard / foamcore, taped flush with the front
   face). The lidar plane is 185 mm; the lowest shelf board is 350 mm. Without skirts the costmap and collision_monitor
   see only the shelf legs and will let the basket, mast and head into the shelf. Skirts also give slam_toolbox long
   straight aisle features.
2. **Shelf tags**: one 80-100 mm 36h11 tag per bay on a flat card hanging from the board's front edge; item positions
   are `kind: slot` offsets in `autocart_perception/config/targets.yaml` (no item tags).
3. **Map the venue the night before** (`demo.launch.py`, drive with teleop, then
   `ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/store'}"`
   and `ros2 run nav2_map_server map_saver_cli -f $HOME/maps/store`). Copy both the pose graph and the pgm/yaml into
   `maps/`. Never reuse a map from another room.
4. **Start pose**: the dock mark gets a printed L-jig (or use a wall corner); butt the base rails against it before
   `demo.launch.py map:=$HOME/maps/store` (`map_start_at_dock`). Fallback: RViz *2D Pose Estimate* (practise it).
5. Run `scripts/preflight.sh` (devices, rates, calibration, manual items).
6. **Driving rules** (mission): nav goals only with the arm stowed and lift <= 0.45 m; for shelf goals send an aisle
   pre-pose 0.8-1.0 m before the parking pose with the same heading (no in-place rotation within 450 mm of a shelf);
   leave a bay by driving FORWARD (the robot never reverses).
