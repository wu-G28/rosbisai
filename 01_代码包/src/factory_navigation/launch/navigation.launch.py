from pathlib import Path
from shutil import copy2

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


ASCII_MAP_DIR = Path("/tmp/c15_factory_rescue_nav_map")
ASCII_MAP_YAML = ASCII_MAP_DIR / "factory_map.yaml"


def _prepare_ascii_map(_context):
    source_maps = Path(get_package_share_directory("factory_navigation")) / "maps"
    ASCII_MAP_DIR.mkdir(parents=True, exist_ok=True)
    copy2(source_maps / "factory_map.yaml", ASCII_MAP_YAML)
    copy2(source_maps / "factory_map.pgm", ASCII_MAP_DIR / "factory_map.pgm")
    return []


def generate_launch_description():
    nav2_launch = PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"])
    params = PathJoinSubstitution([FindPackageShare("factory_navigation"), "config", "nav2_params.yaml"])
    map_to_odom_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_odom_static_tf",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        output="screen",
    )
    static_map = Node(
        package="factory_navigation",
        executable="static_map_publisher.py",
        name="factory_static_map_publisher",
        parameters=[{"map_yaml": str(ASCII_MAP_YAML), "use_sim_time": True}],
        output="screen",
    )
    return LaunchDescription([
        OpaqueFunction(function=_prepare_ascii_map),
        map_to_odom_tf,
        static_map,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                "use_sim_time": "true",
                "params_file": params,
                "map": str(ASCII_MAP_YAML),
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        )
    ])
