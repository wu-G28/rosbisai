from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    factory_gazebo_share = Path(get_package_share_directory("factory_gazebo"))
    gazebo_world = str(factory_gazebo_share / "worlds" / "factory_rescue.world")
    gazebo_models = str(factory_gazebo_share / "models")
    factory_description_share = Path(get_package_share_directory("factory_description"))
    robot_xacro = str(factory_description_share / "urdf" / "rescue_robot.urdf.xacro")
    robot_sdf = str(factory_description_share / "sdf" / "rescue_robot_gazebo.sdf")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    gui = LaunchConfiguration("gui")
    robot_description = ParameterValue(
        Command([
            "xacro '",
            robot_xacro,
            "'",
        ]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("spawn_x", default_value="-0.95"),
        DeclareLaunchArgument("spawn_y", default_value="-1.18"),
        DeclareLaunchArgument("spawn_z", default_value="0.01"),
        DeclareLaunchArgument("spawn_yaw", default_value="1.5708"),
        DeclareLaunchArgument("gui", default_value="true"),
        SetEnvironmentVariable(
            "GAZEBO_MODEL_PATH",
            [gazebo_models, ":", EnvironmentVariable("GAZEBO_MODEL_PATH", default_value="")],
        ),
        ExecuteProcess(
            cmd=[
                "gzserver",
                "--verbose",
                gazebo_world,
                "-s",
                "libgazebo_ros_init.so",
                "-s",
                "libgazebo_ros_factory.so",
                "-s",
                "libgazebo_ros_force_system.so",
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=["gzclient"],
            output="screen",
            condition=IfCondition(gui),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"use_sim_time": True, "robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-file",
                robot_sdf,
                "-entity",
                "c15_rescue_robot",
                "-x",
                spawn_x,
                "-y",
                spawn_y,
                "-z",
                spawn_z,
                "-Y",
                spawn_yaw,
            ],
            output="screen",
        ),
        Node(
            package="factory_vision",
            executable="sensor_topic_relay_node",
            output="screen",
        ),
    ])
