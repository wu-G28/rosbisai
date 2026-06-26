from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(package_name, *relative, condition=None, launch_arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package_name), *relative])),
        condition=condition,
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    core_marker_mode = LaunchConfiguration("core_marker_mode")
    require_core_entry_status = LaunchConfiguration("require_core_entry_status")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = PathJoinSubstitution([FindPackageShare("factory_description"), "rviz", "competition.rviz"])
    sim = _include(
        "factory_gazebo",
        "launch",
        "gazebo_world.launch.py",
        launch_arguments={
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "spawn_yaw": spawn_yaw,
        },
    )
    mapping = _include(
        "factory_navigation",
        "launch",
        "mapping.launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
    )
    navigation = _include(
        "factory_navigation",
        "launch",
        "navigation.launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' in ['navigation', 'mission-demo']"])),
    )
    vision = _include(
        "factory_vision",
        "launch",
        "vision.launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mission-demo'"])),
        launch_arguments={
            "core_marker_mode": core_marker_mode,
            "require_core_entry_status": require_core_entry_status,
        },
    )
    mission = _include(
        "factory_mission",
        "launch",
        "mission.launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mission-demo'"])),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="mission-demo", description="sim-only, mapping, navigation, or mission-demo"),
        DeclareLaunchArgument("core_marker_mode", default_value="apriltag", description="apriltag, config, or both"),
        DeclareLaunchArgument("require_core_entry_status", default_value="true", description="Only count core AprilTags after CORE ENTRY PASS."),
        DeclareLaunchArgument("use_rviz", default_value="true", description="Open RViz with the competition display layout."),
        DeclareLaunchArgument("spawn_x", default_value="-0.95"),
        DeclareLaunchArgument("spawn_y", default_value="-1.18"),
        DeclareLaunchArgument("spawn_z", default_value="0.01"),
        DeclareLaunchArgument("spawn_yaw", default_value="1.5708"),
        sim,
        mapping,
        navigation,
        vision,
        mission,
        rviz,
    ])
