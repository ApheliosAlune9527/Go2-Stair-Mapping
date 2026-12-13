from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from go2_fastlivo2_nav_ros.launch_config import config_dir_argument, config_file
from go2_fastlivo2_nav_ros.tf_math import static_tf_arguments


def generate_launch_description():
    launch_sensors = LaunchConfiguration("launch_sensors")
    lidar = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        condition=IfCondition(launch_sensors),
        parameters=[{
            "xfer_format": 0,
            "multi_topic": 0,
            "data_src": 0,
            "publish_freq": 10.0,
            "output_data_type": 0,
            "frame_id": "livox_frame",
            "user_config_path": ParameterValue(config_file("MID360s_go2.json"), value_type=str),
        }],
    )
    camera = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="",
        name="camera",
        output="screen",
        condition=IfCondition(launch_sensors),
        parameters=[{
            "camera_name": "camera",
            "enable_color": True,
            # Humble packages span both RealSense profile parameter names.
            "rgb_camera.profile": "640x480x15",
            "rgb_camera.color_profile": "640x480x15",
            "color_qos": "DEFAULT",
            "enable_depth": False,
            "enable_infra": False,
            "enable_infra1": False,
            "enable_infra2": False,
            "enable_gyro": False,
            "enable_accel": False,
            "pointcloud.enable": False,
            "align_depth.enable": False,
            "publish_tf": True,
        }],
    )
    static_tf = [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"static_tf_{child}",
            arguments=arguments,
            output="screen",
        )
        for child, arguments in static_tf_arguments()
    ]
    return LaunchDescription([
        config_dir_argument(),
        DeclareLaunchArgument("launch_sensors", default_value="true", choices=["true", "false"]),
        *static_tf,
        lidar,
        camera,
    ])
