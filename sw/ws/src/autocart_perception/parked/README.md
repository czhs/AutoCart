# Parked (not installed, not launched)

Cut from the demo build under the simplicity directive (guide review 2026-11-21). They import helpers that were
removed from `core.py` (`person_ray_point`, `depth_to_points`; recover them from git history / the pre-revision
copy) and will not run as-is. Bring one back only if the demo needs it:

- `yolo_hook_node.py`  YOLO people detector on the webcam -> `/perception/people` (speed_governor still accepts it)
- `depth_points_node.py`  depth image -> PointCloud2 for a voxel layer (no depth source exists on the robot)
- `mono_rectify_node.py`  rectifier for the apriltag_ros backend (the in-process OpenCV detector needs none)
