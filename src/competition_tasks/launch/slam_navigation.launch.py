#!/usr/bin/env python3
"""
SLAM 建图与导航启动文件
启动 SLAM Toolbox 进行在线建图，生成2D占用栅格地图

使用方法:
    ros2 launch competition_tasks slam_navigation.launch.py

生成的地图保存:
    ros2 run nav2_map_server map_saver_cli -f ~/competition_map
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    pkg_competition_tasks = get_package_share_directory('competition_tasks')

    # ===================== 参数 =====================
    slam_arg = DeclareLaunchArgument('slam', default_value='true')
    nav2_arg = DeclareLaunchArgument('nav2', default_value='false')

    # ===================== SLAM Toolbox =====================
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(pkg_competition_tasks, 'config', 'slam_params.yaml'),
            {'use_sim_time': True}
        ],
        condition=IfCondition(LaunchConfiguration('slam'))
    )

    return LaunchDescription([
        slam_arg,
        nav2_arg,
        slam_toolbox,
        LogInfo(msg='🗺️  SLAM 建图已启动 - 使用 slam_toolbox'),
        LogInfo(msg='💡 保存地图: ros2 run nav2_map_server map_saver_cli -f ~/competition_map'),
    ])
