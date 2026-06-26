from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="factory_mission", executable="mission_manager_node", output="screen"),
        Node(package="factory_mission", executable="result_logger_node", output="screen"),
    ])

