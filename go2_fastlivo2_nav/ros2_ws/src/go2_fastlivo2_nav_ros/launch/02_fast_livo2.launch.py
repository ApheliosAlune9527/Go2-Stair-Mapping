from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from go2_fastlivo2_nav_ros.launch_config import config_dir_argument, config_file


def schedule_mapper(context):
    parameters = [config_file("go2_fastlivo2_mid360.yaml").perform(context)]
    pcd_save = LaunchConfiguration("enable_pcd_save").perform(context)
    if pcd_save != "config":
        parameters.append({"pcd_save.pcd_save_en": pcd_save == "true"})
    mapper = Node(
        package="fast_livo",
        executable="fastlivo_mapping",
        name="laserMapping",
        parameters=parameters,
        sigterm_timeout="30",
        output="screen",
    )
    # Resolve the period while the include's launch scope is still active.
    delay = float(LaunchConfiguration("mapper_start_delay_s").perform(context))
    return [TimerAction(period=delay, actions=[mapper])]


def generate_launch_description():
    blackboard = Node(
        package="demo_nodes_cpp",
        executable="parameter_blackboard",
        name="parameter_blackboard",
        parameters=[config_file("go2_camera_d435i_640x480.yaml")],
        output="screen",
    )
    odom_adapter = Node(
        package="go2_fastlivo2_nav_ros",
        executable="odom_adapter",
        output="screen",
    )
    cloud_throttler = Node(
        package="go2_fastlivo2_nav_ros",
        executable="viz_cloud_throttler",
        output="screen",
        parameters=[{
            "voxel_size": ParameterValue(LaunchConfiguration("viz_voxel_size"), value_type=float),
            "max_rate_hz": ParameterValue(LaunchConfiguration("viz_max_rate_hz"), value_type=float),
            "max_points": ParameterValue(LaunchConfiguration("viz_max_points"), value_type=int),
        }],
    )
    livox_360_throttler = Node(
        package="go2_fastlivo2_nav_ros",
        executable="viz_cloud_throttler",
        name="viz_livox_360_throttler",
        output="screen",
        parameters=[{
            "input_topic": "/livox/lidar",
            "output_topic": "/viz/livox_360",
            "voxel_size": 0.04,
            "max_rate_hz": 12.0,
            "max_points": 4500,
            "min_range_m": 0.45,
        }],
    )
    return LaunchDescription([
        config_dir_argument(),
        DeclareLaunchArgument(
            "enable_pcd_save", default_value="config", choices=["config", "true", "false"],
            description="Override pcd_save.pcd_save_en or use the YAML value",
        ),
        DeclareLaunchArgument("viz_voxel_size", default_value="0.03"),
        DeclareLaunchArgument("viz_max_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("viz_max_points", default_value="8000"),
        DeclareLaunchArgument("mapper_start_delay_s", default_value="1.0"),
        blackboard,
        odom_adapter,
        cloud_throttler,
        livox_360_throttler,
        OpaqueFunction(function=schedule_mapper),
    ])
