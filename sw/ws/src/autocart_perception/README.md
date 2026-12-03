# autocart_perception

| Node | In | Out |
|---|---|---|
| `tag_targets` | `/head_camera/image_raw` + `camera_info`, `/joint_states` (head pan) | `/perception/targets` (JSON), `/perception/target_poses`, TF `base_footprint -> tag36h11:<id>` for shelf tags AND item slots |
| `tof_align` | `/gripper/tof/depth` (VL53L5CX 8x8) | `/perception/grasp_align` (PoseStamped in `gripper_tcp`), `/perception/grasp_align_info` |
| `cliff_guard` | `/cliff/range`, `/autocart/status` | on a CONFIRMED cliff (>= 0.5 s, not STALE): cancels Nav2 goals once, `/perception/cliff` |
| `speed_governor` | `/joint_states` (lift, arm), optional `/perception/people` | `/speed_limit` (only while a limit is active) |
| `scan_stub` | TF odom->laser | fake `/scan` (bench only) |

tag_targets rules: shelf tags only (80-100 mm), item slots = offsets from the shelf tag; position only (orientation
from the map / parking pose); refuses to publish while camera_info is the D = 0 placeholder (`require_calibration`,
false in sim); stamped TF or nothing; pan still >= 0.3 s; 5-frame median/outlier filter.

Tag table: `config/targets.yaml`. Params: `config/perception.yaml`. Parked (not installed): `parked/`.
Tests: `PYTHONPATH=. python -m pytest test` (14 pass, incl. an 80 mm tag rendered at the demo geometry).
