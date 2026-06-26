from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    core_marker_mode = LaunchConfiguration("core_marker_mode")
    require_core_entry_status = LaunchConfiguration("require_core_entry_status")
    apriltag_config = PathJoinSubstitution([
        FindPackageShare("factory_vision"),
        "config",
        "apriltag_tags_36h11.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            "core_marker_mode",
            default_value="apriltag",
            description="apriltag, config, or both for core-zone marker source",
        ),
        DeclareLaunchArgument(
            "require_core_entry_status",
            default_value="true",
            description="Only count core AprilTags after CORE ENTRY PASS.",
        ),
        Node(package="factory_vision", executable="primary_detector_node", output="screen"),
        Node(
            package="apriltag_ros",
            executable="apriltag_node",
            name="apriltag",
            namespace="apriltag",
            output="screen",
            parameters=[apriltag_config],
            remappings=[
                ("/apriltag/image_rect", "/camera/color/image_raw"),
                ("/apriltag/camera_info", "/camera/color/camera_info"),
            ],
            condition=IfCondition(PythonExpression(["'", core_marker_mode, "' in ['apriltag', 'both']"])),
        ),
        Node(
            package="factory_vision",
            executable="apriltag_marker_node",
            output="screen",
            parameters=[{"require_core_entry_status": ParameterValue(require_core_entry_status, value_type=bool)}],
            condition=IfCondition(PythonExpression(["'", core_marker_mode, "' in ['apriltag', 'both']"])),
        ),
        Node(
            package="factory_vision",
            executable="core_marker_demo_node",
            output="screen",
            condition=IfCondition(PythonExpression(["'", core_marker_mode, "' in ['config', 'both']"])),
        ),
    ])
