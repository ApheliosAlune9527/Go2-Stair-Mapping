from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from go2_fastlivo2_nav_ros.launch_config import config_dir_argument


def launch_stages(context):
    mode = LaunchConfiguration("mode").perform(context)
    share = get_package_share_directory("go2_fastlivo2_nav_ros")

    def stage(filename, arguments):
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", filename])),
            launch_arguments={"config_dir": LaunchConfiguration("config_dir"), **arguments}.items(),
        )])

    if mode == "nav_only":
        return [stage("03_nav2_bridge.launch.py", {"sport_adapter": LaunchConfiguration("sport_adapter")})]

    mapper_start_delay = 2.0
    actions = [
        stage("01_sensors.launch.py", {"launch_sensors": LaunchConfiguration("launch_sensors")}),
        stage("02_fast_livo2.launch.py", {
            "enable_pcd_save": LaunchConfiguration("enable_pcd_save"),
            "viz_voxel_size": LaunchConfiguration("viz_voxel_size"),
            "viz_max_rate_hz": LaunchConfiguration("viz_max_rate_hz"),
            "viz_max_points": LaunchConfiguration("viz_max_points"),
            "mapper_start_delay_s": str(mapper_start_delay),
        }),
    ]
    if mode == "all":
        actions.append(TimerAction(
            period=mapper_start_delay + 5.0,
            actions=[stage("03_nav2_bridge.launch.py", {"sport_adapter": LaunchConfiguration("sport_adapter")})],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="all", choices=["mapping", "all", "nav_only"]),
        DeclareLaunchArgument("sport_adapter", default_value="mock", choices=["mock", "unitree"]),
        config_dir_argument(),
        DeclareLaunchArgument("launch_sensors", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_pcd_save", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("viz_voxel_size", default_value="0.03"),
        DeclareLaunchArgument("viz_max_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("viz_max_points", default_value="8000"),
        OpaqueFunction(function=launch_stages),
    ])
