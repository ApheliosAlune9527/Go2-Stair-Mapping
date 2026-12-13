"""Shared configuration paths for the four launch entry points."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def config_dir_argument():
    mounted = Path("/workspace/go2_fastlivo2_nav/config")
    share = Path(get_package_share_directory("go2_fastlivo2_nav_ros"))
    packaged = share / "config"
    manifest = share / "package.xml"
    if not (packaged / "MID360s_go2.json").is_file() and manifest.is_symlink():
        # A native colcon symlink install links the package manifest to the source tree.
        packaged = manifest.resolve().parent.parents[2] / "config"
    return DeclareLaunchArgument(
        "config_dir",
        default_value=str(mounted if mounted.is_dir() else packaged),
        description="Directory containing the Go2 sensor, mapping and navigation configs",
    )


def config_file(name):
    return PathJoinSubstitution([LaunchConfiguration("config_dir"), name])
