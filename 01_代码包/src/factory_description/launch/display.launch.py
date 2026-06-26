from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    robot_description = Command([
        "xacro '",
        PathJoinSubstitution([FindPackageShare("factory_description"), "urdf", "rescue_robot.urdf.xacro"]),
        "'",
    ])
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"use_sim_time": True, "robot_description": robot_description}],
            output="screen",
        )
    ])
