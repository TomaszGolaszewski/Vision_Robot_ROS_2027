# Changelog

## [0.1.16] - 2026-12-30

### Changed

- Added the `fixed_orientation` parameter to keep the initial marker orientation while updating only its position (temporarily enabled for testing).
- Increased the linear speed limit from `0.03` to `0.1 m/s` (`params.yaml`, `servo.yaml`), leaving the angular limit unchanged.
- Updated `robot_controller` to apply acceleration limits to both speed and direction changes, preventing sudden reversals.
- Updated `robot_controller` to brake within acceleration limits and hold the last pose when the target is lost or leaves the workspace. Robot errors still stop commands immediately.
- Increased the `robot_controller` command rate from 50 to 250 Hz (`rate_hz`).

## [0.1.15] - 2026-12-30

### Fixed

- Fixed lost camera frames (about half, with gaps up to 4 s): `detect_marker.launch.py` now sets a DDS shared memory segment large enough for the images (`config/fastdds.xml`).

### Changed

- Temporarily changed the default marker size to 50 mm (`marker_side_m`).
- Stronger smoothing of the marker orientation (`kalman_rot_noise` 0.001 -> 1e-5)

## [0.1.14] - 2026-12-30

### Fixed

- Fixed the robot reaching only 57 % of the speed limit and falling up to 65 mm behind on long moves: the MoveIt Servo speed caps in `servo.yaml` now compensate for its smoothing filter. The `robot_controller` limits are unchanged, but the robot now really moves at up to 0.03 m/s.

## [0.1.13] - 2026-12-30

### Fixed

- Fixed very slow motion on the real robot: MoveIt Servo now sends joint trajectories to `joint_trajectory_controller` (`robot.launch.py`, `servo.yaml`, `mock_home`) instead of steps from the delayed measured joints to `forward_position_controller`.

## [0.1.12] - 2026-12-29

### Changed

- Replaced the placeholder workspace box with the measured one (`params.yaml`, `robot_controller`).

### Added

- Added the `measure_workspace` tool: workspace box from limits jogged on the pendant, read from the controller web server.

### Fixed

- Fixed `mock_home`: pendant J3 is now converted to the ROS joint (J3 + J2), so the mock starts where the real robot would.

## [0.1.11] - 2026-12-29

### Changed

- Replaced the placeholder camera mount with the first (provisional) hand-eye result; `fake_tcp` default adjusted to it.

### Added

- Added the `calibrate_hand_eye` tool: camera mount from ChArUco views and joint angles read from the controller web server.
- Added the `camera_mount` launch argument (`"x y z roll pitch yaw"`) to `detect_marker.launch.py` and `follow_marker.launch.py`.

## [0.1.10] - 2026-11-30

### Changed

- Changed the default `robot_ip` in `robot.launch.py` to `192.168.11.101`.
- Increased the MoveIt Servo `publish_period` to 500 Hz (`0.002 s`) to match the controller rate.
- Reduced speed limits for initial real-robot tests to `0.03 m/s` and `0.15 rad/s` (`params.yaml`, `servo.yaml`).

### Added

- Added the `max_linear_accel` (`0.2 m/s²`) and `max_angular_accel` (`1.0 rad/s²`) parameters to `robot_controller` for acceleration-limited motion.

## [0.1.9] - 2026-11-30

### Added

- Added `config/camera_calibration_webcam.yaml`.

## [0.1.8] - 2026-11-27

### Added

- Added the `fixed_camera` argument (`"x y z roll pitch yaw"`) to `detect_marker.launch.py` and `follow_marker.launch.py` to set the camera pose in `base_link` when running with `mock_robot:=true`.

## [0.1.7] - 2026-11-27

### Added

- Added the `mock_home` node and `robot.launch.py` argument (`"J1 .. J6"` in degrees) to set the initial mock robot joint pose when `use_mock:=true`.

## [0.1.6] - 2026-11-26

### Added

- Added a blue outline of the Kalman-filtered marker pose to `image_debug`.
- Added the `workpiece_position_raw` topic for the unfiltered marker pose and Kalman filter tuning.
- Added the `fake_tcp` launch argument (`"x y z roll pitch yaw"`) for use with `fake_robot:=true`.
- Added the `fake_robot` argument to `follow_marker.launch.py`.
- Added `robot.launch.py` with the FANUC ROS 2 driver (`forward_position_controller`, mock or real) and MoveIt Servo.
- Added robot status checks to `robot_controller`; command transmission stops on driver disconnect, alarm, e-stop, teach mode, or unavailable motion.
- Added the `mock_robot` argument to `follow_marker.launch.py` (`require_robot_status:=false`).

### Changed

- Moved the Kalman filter from `trajectory_generator` to `workpiece_position_detector`; `workpiece_position` is now filtered and predicted through short detection dropouts.
- Moved the `kalman_*` and `lost_timeout_s` parameters to `workpiece_position_detector`.
- Renamed the tool frame from `tool0` to `fanuc_flange`.
- Changed `robot_controller` to publish Servo targets as the `flange` pose.

## [0.1.5] - 2026-11-24

### Added
 
- Added the `camera` launch argument to select one of the two USB cameras (`201016` or `200917`).
 
### Changed
 
- Renamed `config/camera_calibration.yaml` to `config/camera_calibration_201016.yaml`.
- Updated launch files to load `config/camera_calibration_<camera>.yaml` automatically.

## [0.1.4] - 2026-11-23

### Added

- Added the `calibrate_camera` script for camera calibration using a ChArUco board.
- Added `config/camera_calibration.yaml` with USB camera intrinsics.
- Added the `camera_calibration_file` parameter to `workpiece_position_detector`.

## [0.1.3] - 2026-11-23

### Added

- Added automatic USB camera selection in `detect_marker.launch.py`.
- Added camera startup to `follow_marker.launch.py`.
- Added `aruco_dictionary` and `marker_id` parameters to `workpiece_position_detector`.
- Added `docs/calibration_procedure.md` with stage 2 calibration instructions.

### Changed

- Replaced QR code-based workpiece detection with ArUco marker detection.
- Renamed `qr_side_m` to `marker_side_m` and updated its default value.
- Renamed `detect_qr.launch.py` to `detect_marker.launch.py`.
- Renamed `follow_qr.launch.py` to `follow_marker.launch.py`.

## [0.1.2] - 2026-11-22

### Added

- Added the `image_debug` topic to `workpiece_position_detector`.
- Added frame rate and detection rate overlays to the debug image.
- Added the `show_image` parameter to display the debug image in a window.

## [0.1.1] - 2026-11-22

### Added

- Added QR pose detection in `workpiece_position_detector`.
- Added the `trajectory_generator` node.
- Added the `robot_controller` node.
- Added safety checks to `robot_controller`.
- Added launch and parameter files.
- Added offline unit tests.

### Changed

- Changed the `workpiece_position` and `robot_position` topics to use `geometry_msgs/PoseStamped`.

## [0.1.0] - 2026-11-12

### Added
- Initialized the project repository.
- Prepared the initial project file structure.
