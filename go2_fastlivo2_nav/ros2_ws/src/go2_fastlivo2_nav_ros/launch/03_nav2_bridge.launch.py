from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap

from go2_fastlivo2_nav_ros.launch_config import config_dir_argument, config_file


def generate_launch_description():
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py",
        ])),
        launch_arguments={
            "use_sim_time": "false",
            "autostart": "true",
            # Humble's navigation_launch.py uses this value in a PythonExpression.
            "use_composition": "False",
            "log_level": "warn",
            "params_file": config_file("go2_nav2_params.yaml"),
        }.items(),
    )
    bridge = Node(
        package="go2_fastlivo2_nav_ros",
        executable="go2_sport_bridge",
        name="go2_sport_bridge",
        parameters=[config_file("go2_sport_bridge.yaml"), {"adapter": LaunchConfiguration("sport_adapter")}],
        output="screen",
    )
    return LaunchDescription([
        config_dir_argument(),
        DeclareLaunchArgument("sport_adapter", default_value="mock", choices=["mock", "unitree"]),
        # Route Humble recovery commands through the same velocity smoother as FollowPath.
        GroupAction([SetRemap(src="behavior_server:cmd_vel", dst="cmd_vel_nav"), navigation]),
        bridge,
    ])
