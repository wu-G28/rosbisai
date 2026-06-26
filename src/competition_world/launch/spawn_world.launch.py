#!/usr/bin/env python3
"""
启动 Gazebo 工厂仿真世界
使用方法:
    ros2 launch competition_world spawn_world.launch.py

可选参数:
    world_file: 世界文件路径（默认使用 factory.world）
    paused:     是否以暂停状态启动 (default: false)
    gui:        是否显示 GUI (default: true)
    verbose:    详细输出 (default: false)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # 获取包路径
    pkg_competition_world = get_package_share_directory('competition_world')

    # ===================== 声明启动参数 =====================
    world_file_arg = DeclareLaunchArgument(
        'world_file',
        default_value=os.path.join(pkg_competition_world, 'worlds', 'factory.world'),
        description='Gazebo world file path'
    )

    paused_arg = DeclareLaunchArgument(
        'paused',
        default_value='false',
        description='Start Gazebo in paused state'
    )

    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Show Gazebo GUI'
    )

    verbose_arg = DeclareLaunchArgument(
        'verbose',
        default_value='false',
        description='Verbose output'
    )

    # ===================== Gazebo 模型路径 =====================
    # 将自定义模型目录加入 GAZEBO_MODEL_PATH
    custom_model_path = os.path.join(pkg_competition_world, 'models')
    gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            custom_model_path,
            ':${GAZEBO_MODEL_PATH}'
        ]
    )

    # ===================== 启动 Gazebo =====================
    start_gazebo = ExecuteProcess(
        cmd=[
            'gazebo',
            '--verbose',
            '-s', 'libgazebo_ros_factory.so',
            LaunchConfiguration('world_file')
        ],
        output='screen',
        condition=None
    )

    # 使用 ros_gz_sim 的替代方案（兼容性）
    # 如果使用 Gazebo Classic:
    start_gazebo_classic = ExecuteProcess(
        cmd=['gazebo', '--verbose',
             LaunchConfiguration('world_file'),
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )

    return LaunchDescription([
        world_file_arg,
        paused_arg,
        gui_arg,
        verbose_arg,
        gazebo_model_path,
        start_gazebo_classic,
    ])
