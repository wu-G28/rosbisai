#!/usr/bin/env python3
"""
在 Gazebo 中生成救援无人车
使用方法:
    ros2 launch competition_vehicle spawn_vehicle.launch.py

参数:
    x, y, yaw: 初始位姿 (default: 0, -7.5, 0)
    robot_name: 机器人名称 (default: rescue_vehicle)
"""

import os
import tempfile
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_competition_vehicle = get_package_share_directory('competition_vehicle')

    # ===================== 用 xacro Python API 解析 URDF =====================
    urdf_xacro_path = os.path.join(
        pkg_competition_vehicle, 'urdf', 'rescue_vehicle.urdf.xacro'
    )
    xacro_doc = xacro.parse(open(urdf_xacro_path))
    xacro.process_doc(xacro_doc)
    robot_description_str = xacro_doc.toxml()

    # 写入临时文件供 spawn_entity 使用
    urdf_temp = tempfile.NamedTemporaryFile(
        mode='w', suffix='.urdf', delete=False, prefix='rescue_vehicle_'
    )
    urdf_temp.write(robot_description_str)
    urdf_temp.close()

    # ===================== 声明参数 =====================
    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='初始X坐标')
    y_arg = DeclareLaunchArgument('y', default_value='-7.5', description='初始Y坐标')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='初始偏航角')
    robot_name_arg = DeclareLaunchArgument(
        'robot_name', default_value='rescue_vehicle', description='机器人名称'
    )

    # ===================== Robot State Publisher =====================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_str,
            'use_sim_time': True,
        }]
    )

    # ===================== Joint State Publisher =====================
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'rate': 50,
        }]
    )

    # ===================== 在 Gazebo 中生成机器人 =====================
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_rescue_vehicle',
        output='screen',
        arguments=[
            '-entity', LaunchConfiguration('robot_name'),
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-Y', LaunchConfiguration('yaw'),
            '-file', urdf_temp.name,
            '-timeout', '60.0',
        ]
    )

    return LaunchDescription([
        x_arg, y_arg, yaw_arg, robot_name_arg,
        robot_state_publisher,
        joint_state_publisher,
        TimerAction(period=1.0, actions=[spawn_robot]),
    ])
