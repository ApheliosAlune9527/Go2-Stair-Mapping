"""Offline geometry, binary message, safety, and configuration checks."""

import ast
import json
import math
import os
from pathlib import Path
import py_compile
import signal
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from textwrap import dedent
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import yaml

PACKAGE_DIR = Path(__file__).resolve().parents[1]
PROJECT_DIR = PACKAGE_DIR.parents[2]
CONFIG_DIR = PROJECT_DIR / "config"
sys.path.insert(0, str(PACKAGE_DIR))

from go2_fastlivo2_nav_ros import tf_math as tf
from go2_fastlivo2_nav_ros.go2_sport_bridge_node import (
    Go2SafetyController,
    MockSportAdapter,
    SubprocessSportAdapter,
)
from go2_fastlivo2_nav_ros.odom_adapter_node import (
    transform_odometry_covariances,
    transform_odometry_pose_and_twist,
)
from go2_fastlivo2_nav_ros.viz_cloud_throttler_node import packed_cloud_data, voxel_downsample_xyzrgb

WORKER = PACKAGE_DIR / "go2_fastlivo2_nav_ros" / "sport_sdk_worker.py"
ZERO = (0.0, 0.0, 0.0)


class GeometryTests(unittest.TestCase):
    def test_frozen_livox_transform_and_quaternion_round_trip(self):
        self.assertEqual(tf.BASE_TO_LIVOX_TRANSLATION, (0.2512, 0.0350, 0.1347))
        self.assertEqual(tf.BASE_TO_LIVOX_QUATERNION, (-0.011491, 0.115074, 0.036558, 0.992617))
        np.testing.assert_allclose(tf.compose_transforms(tf.T_BL, tf.T_LIVOX_BASE), np.eye(4), atol=1e-14)
        for quaternion in (tf.BASE_TO_LIVOX_QUATERNION, (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0)):
            with self.subTest(quaternion=quaternion):
                rotation = tf.quaternion_to_rotation_matrix(quaternion)
                np.testing.assert_allclose(
                    tf.quaternion_to_rotation_matrix(tf.rotation_matrix_to_quaternion(rotation)),
                    rotation, atol=1e-14,
                )

    def test_standing_pose_with_lidar_at_odometry_origin(self):
        rotation_init_imu = tf.T_BL[:3, :3]
        # Place the LiDAR at camera_init's origin in this standing fixture.
        imu_position = -rotation_init_imu @ np.asarray(tf.IMU_FROM_LIVOX_TRANSLATION)
        position, orientation, _, _ = transform_odometry_pose_and_twist(
            imu_position, tf.BASE_TO_LIVOX_QUATERNION, ZERO, ZERO,
        )
        self.assertAlmostEqual(position[2], tf.STANDING_BASE_HEIGHT_M, delta=0.0005)
        base_rotation = tf.quaternion_to_rotation_matrix(orientation)
        roll = math.degrees(math.atan2(base_rotation[2, 1], base_rotation[2, 2]))
        pitch = math.degrees(math.asin(-base_rotation[2, 0]))
        self.assertAlmostEqual(roll, 0.0, delta=0.1)
        self.assertAlmostEqual(pitch, 0.0, delta=0.1)

    def test_standing_height_with_upstream_imu_origin(self):
        # Upstream initializes the IMU position at zero, shifting the floor by about 46 mm.
        position, _, _, _ = transform_odometry_pose_and_twist(ZERO, tf.BASE_TO_LIVOX_QUATERNION, ZERO, ZERO)
        self.assertAlmostEqual(position[2], 0.4050974, places=7)

    def test_projection_one_meter_along_livox_x(self):
        rotation = np.asarray(tf.RCL)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.0, delta=1e-5)
        x, y, z = rotation @ [1.0, 0.0, 0.0] + tf.PCL
        self.assertGreater(z, 0.0)
        u = 605.697 * x / z + 329.417
        v = 605.279 * y / z + 246.998
        self.assertAlmostEqual(u, 347.191, places=3)
        self.assertAlmostEqual(v, 593.046, places=3)
        self.assertGreaterEqual(v, 480)

    def test_static_tree_has_unique_children_and_exact_calibration(self):
        args = {
            child: dict(zip(argv[::2], argv[1::2]))
            for child, argv in tf.static_tf_arguments()
        }
        self.assertEqual(
            {child: values["--frame-id"] for child, values in args.items()},
            {"camera_init": "map", "livox_frame": "aft_mapped", "base_link": "livox_frame",
             "camera_link": "livox_frame"},
        )
        for child, transform in (
            ("camera_init", tf.T_MAP_CAMERA_INIT), ("livox_frame", tf.T_AFT_MAPPED_LIVOX),
            ("base_link", tf.T_LIVOX_BASE), ("camera_link", tf.T_LIVOX_CAMERA_LINK),
        ):
            fields = args[child]
            xyz = [float(fields[f"--{axis}"]) for axis in "xyz"]
            xyzw = [float(fields[f"--q{axis}"]) for axis in "xyzw"]
            np.testing.assert_allclose(tf.make_transform(xyz, xyzw), transform, atol=1e-14)

    def test_odom_pose_and_lever_arm_twist(self):
        yaw_quat = (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
        linear, angular = (1.0, 2.0, 3.0), (0.2, -0.1, 0.6)
        p, q, v, w = transform_odometry_pose_and_twist((2.0, 3.0, 4.0), yaw_quat, linear, angular)
        rotation_world_imu = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        lever_arm = tf.T_AFT_MAPPED_BASE[:3, 3]
        rotation_base_imu = tf.T_BL[:3, :3]
        np.testing.assert_allclose(p, [2.0, 3.0, 4.494] + rotation_world_imu @ lever_arm, atol=1e-14)
        np.testing.assert_allclose(
            tf.quaternion_to_rotation_matrix(q), rotation_world_imu @ rotation_base_imu.T, atol=1e-14,
        )
        np.testing.assert_allclose(v, rotation_base_imu @ (linear + np.cross(angular, lever_arm)), atol=1e-14)
        np.testing.assert_allclose(w, rotation_base_imu @ angular, atol=1e-14)
        with self.assertRaises(ValueError):
            transform_odometry_pose_and_twist(ZERO, (0.0, 0.0, 0.0, 0.0), ZERO, ZERO)

    def test_odom_covariance_propagates_angular_uncertainty_to_base_position(self):
        covariance = np.zeros((6, 6))
        covariance[5, 5] = 1.0
        pose, twist = transform_odometry_covariances(tf.IDENTITY_QUATERNION, covariance, covariance)
        pose, twist = np.reshape(pose, (6, 6)), np.reshape(twist, (6, 6))
        axis = np.array([0.0, 0.0, 1.0])
        shift = np.cross(axis, tf.T_AFT_MAPPED_BASE[:3, 3])
        base_shift = tf.T_BL[:3, :3] @ shift
        base_axis = tf.T_BL[:3, :3] @ axis
        np.testing.assert_allclose(pose, np.outer(np.r_[shift, axis], np.r_[shift, axis]), atol=1e-14)
        np.testing.assert_allclose(twist, np.outer(np.r_[base_shift, base_axis], np.r_[base_shift, base_axis]),
                                   atol=1e-14)


class CloudTests(unittest.TestCase):
    xyz = [SimpleNamespace(name=axis, datatype=7, offset=index * 4, count=1)
           for index, axis in enumerate("xyz")]

    def test_voxel_downsampling_keeps_exact_color_and_padding(self):
        fields = [SimpleNamespace(name="rgb", datatype=7, offset=12, count=1), *self.xyz]
        first = struct.pack("<fffII", 0.01, 0.02, 0.03, 0x7FCA8133, 0xCAFE)
        duplicate = struct.pack("<fffII", 0.02, 0.03, 0.04, 0x00FF8800, 0xABCD)
        negative = struct.pack("<fffII", -0.01, 0.02, 0.03, 0x00012345, 0x1357)
        invalid = struct.pack("<fffII", math.nan, 0.02, 0.03, 0x00000010, 0x2468)
        output = voxel_downsample_xyzrgb(first + duplicate + negative + invalid, fields, 20, 0.05, 4000)
        self.assertEqual(output, first + negative)

    def test_max_points_cap_on_big_endian_xyzi(self):
        fields = [vars(field) for field in self.xyz]
        fields.append({"name": "intensity", "datatype": 7, "offset": 12})
        rows = [struct.pack(">ffff", index * 0.125, 0.0, 0.0, index + 0.5) for index in range(5000)]
        output = voxel_downsample_xyzrgb(b"".join(rows), fields, 16, 0.05, 4000, is_bigendian=True)
        self.assertEqual(len(output), 4000 * 16)
        self.assertEqual(output, b"".join(rows[index * 5000 // 4000] for index in range(4000)))

    def test_organized_cloud_padding_and_invalid_layout(self):
        self.assertEqual(packed_cloud_data(b"abcd..efgh..", 1, 2, 4, 6), b"abcdefgh")
        with self.assertRaises(ValueError):
            packed_cloud_data(b"abcd", 1, 2, 4, 6)
        with self.assertRaises(ValueError):
            voxel_downsample_xyzrgb(b"abc", self.xyz, 12, 0.05, 10)
        self.assertEqual(voxel_downsample_xyzrgb(b"", self.xyz, 12, 0.05, 10), b"")

    def test_throttler_ignores_empty_clouds_without_consuming_slot(self):
        from go2_fastlivo2_nav_ros.viz_cloud_throttler_node import VizCloudThrottlerNode

        node = object.__new__(VizCloudThrottlerNode)
        node._voxel_size = 0.05
        node._max_points = 4000
        node._period = 0.4
        node._next_publish = 0.0
        warnings = []
        node.get_logger = lambda: SimpleNamespace(warning=lambda msg, **_kw: warnings.append(msg))
        published = []
        node._publisher = SimpleNamespace(publish=published.append)
        empty = SimpleNamespace(width=0, height=1, point_step=0, row_step=0, fields=[], data=b"", is_bigendian=False)
        node._on_cloud(empty)
        self.assertEqual(warnings, [])
        self.assertEqual(published, [])
        self.assertEqual(node._next_publish, 0.0)

    def test_voxel_downsampling_filters_min_range(self):
        origin = struct.pack("<fff", 0.0, 0.0, 0.0)
        too_close = struct.pack("<fff", 0.30, 0.10, 0.0)
        far = struct.pack("<fff", 1.50, 0.0, 0.20)
        output = voxel_downsample_xyzrgb(origin + too_close + far, self.xyz, 12, 0.05, 100, min_range_m=0.45)
        self.assertEqual(output, far)


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.adapter = MockSportAdapter()
        self.controller = Go2SafetyController(self.adapter, clock=lambda: self.now)

    def test_activation_clamp_and_watchdog(self):
        self.assertFalse(self.controller.command_velocity(1.0, 1.0, 1.0))
        self.assertEqual(self.adapter.calls, [])
        self.assertTrue(self.controller.activate())
        self.assertTrue(self.controller.command_velocity(2.0, -2.0, 2.0))
        self.now = 0.349
        self.assertFalse(self.controller.watchdog())
        self.now = 0.35
        self.assertTrue(self.controller.watchdog())
        self.assertFalse(self.controller.watchdog())
        self.assertEqual(self.adapter.calls, [
            ("StopMove",), ("BalanceStand",), ("Move", 0.25, -0.15, 0.45), ("StopMove",),
        ])
        self.assertTrue(self.controller.armed)
        self.assertTrue(self.controller.command_velocity(0.1, 0.0, 0.0))

    def test_estop_latches_disarm_until_clear_and_explicit_rearm(self):
        self.controller.activate()
        self.assertTrue(self.controller.set_estop(True))
        self.assertFalse(self.controller.armed)
        self.assertFalse(self.controller.activate())
        self.assertFalse(self.controller.command_velocity(0.2, 0.0, 0.0))
        self.assertTrue(self.controller.set_estop(False))
        self.assertFalse(self.controller.command_velocity(0.2, 0.0, 0.0))
        self.assertTrue(self.controller.activate())
        self.assertTrue(self.controller.command_velocity(0.2, 0.0, 0.0))
        self.assertTrue(self.controller.shutdown())
        self.assertEqual(self.adapter.calls[-2:], [("Move", 0.2, 0.0, 0.0), ("StopMove",)])

    def test_invalid_command_disarms_and_stops(self):
        self.controller.activate()
        self.assertFalse(self.controller.command_velocity(math.nan, 0.0, 0.0))
        self.assertFalse(self.controller.armed)
        self.assertEqual(self.adapter.calls[-1], ("StopMove",))
        self.assertIn("finite", self.controller.last_error)


class WorkerTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.log = self.root / "sdk_calls.jsonl"
        files = {
            "unitree_sdk2py/__init__.py": """
                import json
                import os

                def record(name, *values):
                    with open(os.environ["SDK_TEST_CALLS"], "a", encoding="utf-8") as log:
                        print(json.dumps([name, *values]), file=log)

                record("import", "CYCLONEDDS_URI" in os.environ)
            """,
            "unitree_sdk2py/core/__init__.py": "",
            "unitree_sdk2py/core/channel.py": """
                import os
                from unitree_sdk2py import record

                def ChannelFactoryInitialize(domain, interface):
                    record("initialize", domain, interface)
                    if os.environ.get("SDK_TEST_DEBUG"):
                        print("SDK debug message")
            """,
            "unitree_sdk2py/go2/__init__.py": "",
            "unitree_sdk2py/go2/sport/__init__.py": "",
            "unitree_sdk2py/go2/sport/sport_client.py": """
                import os
                import time
                from unitree_sdk2py import record

                class SportClient:
                    def Init(self):
                        record("init")

                    def SetTimeout(self, timeout):
                        record("timeout", timeout)

                    def StopMove(self):
                        record("StopMove")
                        return 0

                    def BalanceStand(self):
                        record("BalanceStand")
                        return 0

                    def Move(self, vx, vy, vyaw):
                        record("Move", vx, vy, vyaw)
                        time.sleep(float(os.environ["SDK_TEST_MOVE_DELAY"]))
                        return 0

                    def StandDown(self):
                        record("StandDown")
                        return 0
            """,
        }
        for filename, contents in files.items():
            path = self.root / filename
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(dedent(contents), encoding="utf-8")
        env = patch.dict(os.environ, {
            "CYCLONEDDS_URI": "file:///this-ros-mesh-profile-must-be-stripped.xml",
            "GO2_SPORT_PYTHON": sys.executable,
            "PYTHONPATH": str(self.root),
            "SDK_TEST_CALLS": str(self.log),
            "SDK_TEST_MOVE_DELAY": "0.0",
        })
        env.start()
        self.addCleanup(env.stop)

    def calls(self):
        return [json.loads(line) for line in self.log.read_text(encoding="utf-8").splitlines()]

    def adapter(self, **kwargs):
        adapter = SubprocessSportAdapter(**kwargs)
        self.addCleanup(adapter.close)
        self.assertTrue(adapter.healthy, adapter.error)
        return adapter

    def test_subprocess_protocol_cleans_cyclonedds_uri_and_stops_on_eof(self):
        commands = [{"command": "activate"}, {"command": "move", "vx": 9, "vy": -9, "vyaw": 9}]
        result = subprocess.run(
            [sys.executable, "-u", str(WORKER)],
            input="".join(json.dumps(command) + "\n" for command in commands),
            env={**os.environ, "SDK_TEST_DEBUG": "1"},
            text=True, capture_output=True, check=True, timeout=5,
        )
        self.assertEqual([json.loads(line) for line in result.stdout.splitlines()], [
            {"status": "ready", "ok": True}, {"command": "activate", "ok": True}, {"command": "move", "ok": True},
        ])
        self.assertIn("SDK debug message", result.stderr)
        self.assertEqual(self.calls(), [
            ["import", False], ["initialize", 0, "eth10"], ["timeout", 0.1], ["init"],
            ["StopMove"], ["BalanceStand"], ["Move", 0.25, -0.15, 0.45], ["StopMove"],
        ])

    def test_worker_stops_stale_motion_even_without_bridge_watchdog(self):
        adapter = self.adapter()
        adapter.activate()
        adapter.Move(0.2, 0.0, 0.0)
        deadline = time.monotonic() + 2.0
        while len(self.calls()) < 8 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(self.calls()[-2:], [["Move", 0.2, 0.0, 0.0], ["StopMove"]])

    def test_worker_stand_down_shutdown_and_signal_cleanup(self):
        adapter = self.adapter()
        adapter.activate()
        adapter.StandDown()
        adapter.close()
        self.assertEqual(self.calls()[-3:], [["StopMove"], ["StandDown"], ["StopMove"]])
        if os.name == "posix":
            for signum in (signal.SIGINT, signal.SIGTERM):
                with self.subTest(signal=signum):
                    adapter = self.adapter()
                    adapter.activate()
                    adapter.Move(0.2, 0.0, 0.0)
                    adapter._process.send_signal(signum)
                    adapter._process.wait(timeout=3)
                    self.assertEqual(self.calls()[-2:], [["Move", 0.2, 0.0, 0.0], ["StopMove"]])

    def test_bridge_fails_closed_on_worker_crash(self):
        adapter = self.adapter()
        controller = Go2SafetyController(adapter)
        self.assertTrue(controller.activate())
        adapter._process.kill()
        adapter._process.wait(timeout=3)
        self.assertTrue(controller.watchdog())
        self.assertFalse(controller.armed)
        self.assertFalse(controller.command_velocity(0.1, 0.0, 0.0))
        self.assertFalse(controller.activate())
        self.assertIn("SDK worker exited", controller.last_error)
        self.assertFalse(any(call[0] == "Move" for call in self.calls()))

    def test_bridge_fails_closed_on_worker_timeout(self):
        with patch.dict(os.environ, {"SDK_TEST_MOVE_DELAY": "1.0"}):
            adapter = self.adapter()
        controller = Go2SafetyController(adapter)
        self.assertTrue(controller.activate())
        self.assertFalse(controller.command_velocity(0.2, 0.0, 0.0))
        self.assertFalse(controller.armed)
        self.assertFalse(adapter.healthy)
        self.assertIn("timed out", controller.last_error)


class ConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parsers = {".json": json.loads, ".xml": ET.fromstring, ".yaml": yaml.safe_load}
        cls.config = {
            path.name: parsers[path.suffix](path.read_text(encoding="utf-8"))
            for path in CONFIG_DIR.iterdir() if path.suffix in parsers
        }

    def test_mid360s_sdk_and_driver_configuration(self):
        config = self.config["MID360s_go2.json"]
        self.assertEqual(config["lidar_summary_info"]["lidar_type"], 8)
        host = config["Mid360s"]["host_net_info"]
        for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
            self.assertEqual(host[key], "192.168.123.18")
        lidar, = config["lidar_configs"]
        self.assertEqual(lidar["ip"], "192.168.123.20")
        self.assertEqual(lidar["extrinsic_parameter"], dict.fromkeys(("roll", "pitch", "yaw", "x", "y", "z"), 0))

    def test_mapping_and_camera_calibration(self):
        fast_livo = self.config["go2_fastlivo2_mid360.yaml"]["/**"]["ros__parameters"]
        self.assertEqual(fast_livo["preprocess"], {
            "lidar_type": 8, "scan_line": 4, "blind": 0.45, "point_filter_num": 2, "filter_size_surf": 0.1,
        })
        self.assertEqual(fast_livo["uav"], {"gravity_align_en": True, "imu_rate_odom": False})
        self.assertEqual(fast_livo["extrin_calib"]["Rcl"], np.asarray(tf.RCL).ravel().tolist())
        self.assertEqual(fast_livo["extrin_calib"]["Pcl"], list(tf.PCL))
        self.assertEqual(fast_livo["extrin_calib"]["extrinsic_T"], list(tf.IMU_FROM_LIVOX_TRANSLATION))
        self.assertEqual(fast_livo["extrin_calib"]["extrinsic_R"], np.eye(3).ravel().tolist())
        self.assertEqual(fast_livo["time_offset"]["img_time_offset"], 0.0147)
        self.assertEqual(fast_livo["time_offset"]["imu_time_offset"], 0.0)
        self.assertEqual(fast_livo["rolling_shutter"], {
            "enable": True, "tr_readout": 0.011, "anchor_factor": 0.5, "td_estimate_enable": True,
        })
        self.assertEqual(fast_livo["pcd_save"], {
            "pcd_save_en": True, "type": 0, "colmap_output_en": False, "filter_size_pcd": 0.05, "interval": -1,
        })
        camera = self.config["go2_camera_d435i_640x480.yaml"]["/parameter_blackboard"]["ros__parameters"]
        self.assertEqual(camera, {
            "cam_model": "Pinhole", "cam_width": 640, "cam_height": 480, "scale": 1.0,
            "cam_fx": 605.697, "cam_fy": 605.279, "cam_cx": 329.417, "cam_cy": 246.998,
            "cam_d0": 0.0, "cam_d1": 0.0, "cam_d2": 0.0, "cam_d3": 0.0,
        })
        for key, topic in (
            ("img_topic", "/camera/color/image_raw"), ("lid_topic", "/livox/lidar"), ("imu_topic", "/livox/imu"),
        ):
            self.assertEqual(fast_livo["common"][key], topic)

    def test_navigation_costmaps_and_velocity_contract(self):
        nav2 = self.config["go2_nav2_params.yaml"]
        for name, node in nav2.items():
            self.assertIs(node.get("ros__parameters", node.get(name, {}).get("ros__parameters"))["use_sim_time"], False)
        self.assertEqual(nav2["bt_navigator"]["ros__parameters"]["global_frame"], "map")
        self.assertEqual(nav2["bt_navigator"]["ros__parameters"]["odom_topic"], "/odom")
        controller = nav2["controller_server"]["ros__parameters"]
        plan = controller["FollowPath"]
        self.assertEqual((plan["max_vel_x"], plan["max_vel_y"], plan["max_vel_theta"]), (0.25, 0.12, 0.45))
        self.assertEqual((plan["max_speed_xy"], plan["min_vel_y"]), (0.25, -0.12))
        self.assertIn("ObstacleFootprint", plan["critics"])
        self.assertNotIn("Twirling", plan["critics"])
        # Keep DWB single-step dynamic window above Go2's standstill leg-stepping deadband.
        ctrl_hz = controller["controller_frequency"]
        self.assertGreaterEqual(plan["acc_lim_x"] / ctrl_hz, 0.10)
        self.assertGreaterEqual(plan["acc_lim_theta"] / ctrl_hz, 0.15)
        self.assertEqual(nav2["planner_server"]["ros__parameters"]["GridBased"]["plugin"],
                         "nav2_smac_planner/SmacPlanner2D")
        self.assertEqual(nav2["velocity_smoother"]["ros__parameters"]["max_velocity"], [0.25, 0.15, 0.45])
        for scope, size, update, publish, resolution, obstacle_range, raytrace_range, infl_r in (
            ("local_costmap", 6, 5.0, 2.0, 0.05, 5.0, 5.5, 0.34),
            ("global_costmap", 20, 1.5, 1.0, 0.10, 7.0, 7.5, 0.42),
        ):
            with self.subTest(costmap=scope):
                params = nav2[scope][scope]["ros__parameters"]
                self.assertEqual((params["global_frame"], params["robot_base_frame"]), ("map", "base_link"))
                self.assertTrue(params["rolling_window"])
                self.assertEqual((params["width"], params["height"]), (size, size))
                self.assertEqual((params["update_frequency"], params["publish_frequency"]), (update, publish))
                self.assertEqual(params["resolution"], resolution)
                self.assertEqual(ast.literal_eval(params["footprint"]), [list(point) for point in tf.FOOTPRINT])
                self.assertEqual(params["inflation_layer"]["inflation_radius"], infl_r)
                livox = params["obstacle_layer"]["livox"]
                self.assertEqual((livox["topic"], livox["data_type"]), ("/livox/lidar", "PointCloud2"))
                self.assertEqual((livox["min_obstacle_height"], livox["max_obstacle_height"]), (0.24, 1.50))
                self.assertEqual((livox["obstacle_min_range"], livox["obstacle_max_range"]), (0.50, obstacle_range))
                self.assertEqual(livox["raytrace_max_range"], raytrace_range)

    def test_sport_config_and_cyclonedds_profiles(self):
        sport = self.config["go2_sport_bridge.yaml"]["/go2_sport_bridge"]["ros__parameters"]
        self.assertEqual(
            (sport["max_vx_mps"], sport["max_vy_mps"], sport["max_vyaw_rps"], sport["cmd_timeout_s"]),
            (0.25, 0.15, 0.45, 0.35),
        )
        self.assertEqual((sport["adapter"], sport["control_rate_hz"], sport["network_interface"], sport["sdk_domain_id"]),
                         ("mock", 20.0, "eth10", 0))
        self.assertEqual((sport["cmd_vel_topic"], sport["estop_topic"], sport["rearm_service"]),
                         ("/cmd_vel", "/go2_nav/estop", "/go2_nav/rearm"))
        ns = {"dds": "https://cdds.io/config"}
        mesh = self.config["cyclonedds_easytier.xml"].find("dds:Domain", ns)
        interface = mesh.find("dds:General/dds:Interfaces/dds:NetworkInterface", ns)
        self.assertEqual(interface.attrib, {"address": "10.144.144.0", "multicast": "false"})
        for key, value in (("AllowMulticast", "false"), ("MaxMessageSize", "1200B"), ("FragmentSize", "1100B")):
            self.assertEqual(mesh.findtext(f"dds:General/dds:{key}", namespaces=ns), value)
        self.assertEqual(
            {peer.get("Address") for peer in mesh.findall(".//dds:Peer", ns)},
            {"10.144.144.1", "10.144.144.2", "10.144.144.3", "10.144.144.5"},
        )
        hotspot = self.config["cyclonedds_hotspot.xml"]
        self.assertEqual(hotspot.findtext(".//dds:AllowMulticast", namespaces=ns), "true")
        wired = self.config["cyclonedds_wired.xml"]
        self.assertEqual(wired.find(".//dds:NetworkInterface", ns).get("address"), "192.168.123.0")
        self.assertEqual({peer.get("Address") for peer in wired.findall(".//dds:Peer", ns)},
                         {"192.168.123.18", "192.168.123.99"})

    def test_python_sources_parse_and_compile(self):
        self.assertEqual(len(list((PACKAGE_DIR / "launch").glob("*.launch.py"))), 4)
        with TemporaryDirectory() as temp:
            for index, path in enumerate(PROJECT_DIR.rglob("*.py")):
                with self.subTest(path=path.name):
                    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
                    py_compile.compile(str(path), cfile=str(Path(temp) / f"{index}.pyc"), doraise=True)

    def test_high_rate_launch_nodes_avoid_ssh_screen_backpressure(self):
        for name in ("01_sensors.launch.py", "02_fast_livo2.launch.py"):
            source = (PACKAGE_DIR / "launch" / name).read_text(encoding="utf-8")
            self.assertNotIn('output="screen"', source)
            self.assertNotIn("output='screen'", source)
            self.assertIn('output="log"', source)
        nav_source = (PACKAGE_DIR / "launch" / "03_nav2_bridge.launch.py").read_text(encoding="utf-8")
        self.assertIn('"log_level": "warn"', nav_source)

    def test_laptop_status_script_bypasses_ros2_daemon(self):
        script = (PROJECT_DIR / "scripts" / "laptop_02_control.sh").read_text(encoding="utf-8")
        self.assertIn("ros2 topic echo --no-daemon --once /go2_nav/bridge_status", script)
        self.assertIn("ros2 topic info --no-daemon --spin-time 2", script)
        self.assertIn("/viz/livox_360", script)
        self.assertIn("Unknown topic", script)
        self.assertNotIn("${count:-0}", script)

    def test_required_source_files_use_lf(self):
        extensions = {".sh", ".py", ".yaml", ".json", ".xml"}
        for path in PROJECT_DIR.rglob("*"):
            if path.is_file() and (path.name == "Dockerfile" or path.suffix in extensions):
                with self.subTest(path=path.name):
                    data = path.read_bytes()
                    self.assertNotIn(b"\r", data)
                    self.assertTrue(data.endswith(b"\n"))


if __name__ == "__main__":
    unittest.main()
