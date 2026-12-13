# Go2 onboard navigation verification

All 24 offline tests passed on Windows Python 3.12 and Ubuntu 22.04 WSL Python 3.10. Git shows only new files under `go2_fastlivo2_nav/` on `ApheliosAlune9527/feat-go2-fast-livo2`. The line-ending check covered the Linux scripts, Dockerfile, and Python, YAML, JSON and XML files.

## Offline test command and output

Run from the worktree root with NumPy and PyYAML available. NumPy was installed in the Windows Python user site for this run.

```powershell
python -m unittest discover -s go2_fastlivo2_nav/ros2_ws/src/go2_fastlivo2_nav_ros/test -v
```

```text
test_max_points_cap_on_big_endian_xyzi (test_go2_fastlivo2_nav.CloudTests.test_max_points_cap_on_big_endian_xyzi) ... ok
test_organized_cloud_padding_and_invalid_layout (test_go2_fastlivo2_nav.CloudTests.test_organized_cloud_padding_and_invalid_layout) ... ok
test_voxel_downsampling_keeps_exact_color_and_padding (test_go2_fastlivo2_nav.CloudTests.test_voxel_downsampling_keeps_exact_color_and_padding) ... ok
test_mapping_and_camera_calibration (test_go2_fastlivo2_nav.ConfigTests.test_mapping_and_camera_calibration) ... ok
test_mid360s_sdk_and_driver_configuration (test_go2_fastlivo2_nav.ConfigTests.test_mid360s_sdk_and_driver_configuration) ... ok
test_navigation_costmaps_and_velocity_contract (test_go2_fastlivo2_nav.ConfigTests.test_navigation_costmaps_and_velocity_contract) ... ok
test_python_sources_parse_and_compile (test_go2_fastlivo2_nav.ConfigTests.test_python_sources_parse_and_compile) ... ok
test_required_source_files_use_lf (test_go2_fastlivo2_nav.ConfigTests.test_required_source_files_use_lf) ... ok
test_sport_config_and_cyclonedds_profiles (test_go2_fastlivo2_nav.ConfigTests.test_sport_config_and_cyclonedds_profiles) ... ok
test_frozen_livox_transform_and_quaternion_round_trip (test_go2_fastlivo2_nav.GeometryTests.test_frozen_livox_transform_and_quaternion_round_trip) ... ok
test_odom_covariance_propagates_angular_uncertainty_to_base_position (test_go2_fastlivo2_nav.GeometryTests.test_odom_covariance_propagates_angular_uncertainty_to_base_position) ... ok
test_odom_pose_and_lever_arm_twist (test_go2_fastlivo2_nav.GeometryTests.test_odom_pose_and_lever_arm_twist) ... ok
test_projection_one_meter_along_livox_x (test_go2_fastlivo2_nav.GeometryTests.test_projection_one_meter_along_livox_x) ... ok
test_standing_height_with_upstream_imu_origin (test_go2_fastlivo2_nav.GeometryTests.test_standing_height_with_upstream_imu_origin) ... ok
test_standing_pose_with_lidar_at_odometry_origin (test_go2_fastlivo2_nav.GeometryTests.test_standing_pose_with_lidar_at_odometry_origin) ... ok
test_static_tree_has_unique_children_and_exact_calibration (test_go2_fastlivo2_nav.GeometryTests.test_static_tree_has_unique_children_and_exact_calibration) ... ok
test_activation_clamp_and_watchdog (test_go2_fastlivo2_nav.SafetyTests.test_activation_clamp_and_watchdog) ... ok
test_estop_latches_disarm_until_clear_and_explicit_rearm (test_go2_fastlivo2_nav.SafetyTests.test_estop_latches_disarm_until_clear_and_explicit_rearm) ... ok
test_invalid_command_disarms_and_stops (test_go2_fastlivo2_nav.SafetyTests.test_invalid_command_disarms_and_stops) ... ok
test_bridge_fails_closed_on_worker_crash (test_go2_fastlivo2_nav.WorkerTests.test_bridge_fails_closed_on_worker_crash) ... ok
test_bridge_fails_closed_on_worker_timeout (test_go2_fastlivo2_nav.WorkerTests.test_bridge_fails_closed_on_worker_timeout) ... ok
test_subprocess_protocol_cleans_cyclonedds_uri_and_stops_on_eof (test_go2_fastlivo2_nav.WorkerTests.test_subprocess_protocol_cleans_cyclonedds_uri_and_stops_on_eof) ... ok
test_worker_stand_down_shutdown_and_signal_cleanup (test_go2_fastlivo2_nav.WorkerTests.test_worker_stand_down_shutdown_and_signal_cleanup) ... ok
test_worker_stops_stale_motion_even_without_bridge_watchdog (test_go2_fastlivo2_nav.WorkerTests.test_worker_stops_stale_motion_even_without_bridge_watchdog) ... ok

----------------------------------------------------------------------
Ran 24 tests in 1.283s

OK
```

WSL also reported `Ran 24 tests in 2.112s` and `OK`. The Linux run exercised the worker’s SIGINT and SIGTERM handling in addition to EOF and explicit shutdown.

## ROS and build checks

- Built Livox-SDK2, `livox_ros_driver2`, `vikit_common`, `vikit_ros`, `fast_livo` and the custom package from the selected sources in an x86-64 Humble workspace. Built the private CycloneDDS fallback there and imported the installed Unitree `SportClient` with system NumPy and OpenCV.
- In `all` mode, the parameter blackboard started before FAST-LIVO2 and Nav2 started after the mapper. A temporary config directory override reached the blackboard. The real mapper subscribed to the expected LiDAR, IMU and image topics and honored the launch-level PCD toggle.
- In `mapping` mode with physical sensors disabled, the mapper started and wrote `lidar_poses.txt` through the PCD directory symlink. In `nav_only` mode, all seven Nav2 nodes reached `active` with synthetic TF and the mock bridge. Humble recovery commands reached the velocity smoother input `/cmd_vel_nav`.
- Published synthetic odometry and clouds through the Humble graph. Verified the four static TF edges, the `map`-frame odometry and path, exact packed RGB bytes on the throttled cloud, and mock bridge rearm, E-stop and status.
- Verified the ARM64/v8 base-image manifest, Bash syntax, and Docker wrapper argument forwarding for `--proxy` and `--no-cache`. Tested both standard and symlink installs of the ROS package on Humble. The initial WSL smoke attempt produced two temporary root logs, `tf.log` and `frames.log`, which were removed before the final Git check.

## Assumptions and findings

- The frozen chain puts a level `base_link` at **0.4050974 m** for the pinned FAST-LIVO2 initial IMU position of zero. With the LiDAR origin at `camera_init`, the same chain yields **0.3593 m** and level roll and pitch. The implementation uses the specified static TF and pose chain. The physical floor reference needs to be checked on the robot before using the Nav2 obstacle heights as heights above the floor. [Pinned FAST-LIVO2 state initialization](https://github.com/U-AMC/FAST-LIVO2-ROS2/blob/a09599a288c56b832114d7ad9e898248a4111d9e/include/common_lib.h)
- The frozen optical extrinsics project the point one meter along Livox +X to approximately `(347.191, 593.046)` with positive optical depth. It lies below the 640 × 480 color image. The pinned odometry publisher supplies pose with a default zero twist. The adapter also handles nonzero twist and covariance when supplied. [Pinned FAST-LIVO2 odometry publisher](https://github.com/U-AMC/FAST-LIVO2-ROS2/blob/a09599a288c56b832114d7ad9e898248a4111d9e/src/LIVMapper.cpp)
- The pinned vikit ROS parameter client timed out at its 100 ms DDS discovery window in the unicast WSL smoke test. The Docker build applies a one-hunk patch to the pinned checkout that allows up to 3 s for service discovery and response. [Pinned vikit parameter client](https://github.com/U-AMC/rpg_vikit_rational_polynomial/blob/6f213c7fe6be1aff1fc79c7bd6103e3e9bc4a02d/vikit_ros/include/vikit/params_helper.h)
- The bridge defaults to `mock` and starts disarmed. With `sport_adapter:=unitree`, it requires a successful `/go2_nav/rearm` call before accepting velocity commands and requires explicit rearm after an E-stop clear.
- The Orin Docker build, live MID-360S and D435i streams, map export from live points, and physical motion remain unverified. The Docker recipe expects the Orin host network to expose `eth10` and the container to receive access to the RealSense devices.

## New files

Paths are relative to `go2_fastlivo2_nav/`.

```text
.dockerignore
.gitattributes
VERIFICATION.md
config/MID360s_go2.json
config/cyclonedds_easytier.xml
config/cyclonedds_hotspot.xml
config/cyclonedds_wired.xml
config/go2_camera_d435i_640x480.yaml
config/go2_fastlivo2_mid360.yaml
config/go2_nav2_params.yaml
config/go2_sport_bridge.yaml
docker/Dockerfile
docker/build_docker.sh
docker/entrypoint.sh
docker/vikit_ros_parameter_wait.patch
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/__init__.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/go2_sport_bridge_node.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/launch_config.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/odom_adapter_node.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/sport_sdk_worker.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/tf_math.py
ros2_ws/src/go2_fastlivo2_nav_ros/go2_fastlivo2_nav_ros/viz_cloud_throttler_node.py
ros2_ws/src/go2_fastlivo2_nav_ros/launch/01_sensors.launch.py
ros2_ws/src/go2_fastlivo2_nav_ros/launch/02_fast_livo2.launch.py
ros2_ws/src/go2_fastlivo2_nav_ros/launch/03_nav2_bridge.launch.py
ros2_ws/src/go2_fastlivo2_nav_ros/launch/go2_demo_all.launch.py
ros2_ws/src/go2_fastlivo2_nav_ros/package.xml
ros2_ws/src/go2_fastlivo2_nav_ros/resource/go2_fastlivo2_nav_ros
ros2_ws/src/go2_fastlivo2_nav_ros/setup.cfg
ros2_ws/src/go2_fastlivo2_nav_ros/setup.py
ros2_ws/src/go2_fastlivo2_nav_ros/test/test_go2_fastlivo2_nav.py
```

