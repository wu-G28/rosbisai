#!/usr/bin/env python3
"""
科目一：一键启动文件
启动 Gazebo 世界、车辆模型、任务节点和 RViz

使用方法:
    ros2 launch competition_tasks competition_bringup.launch.py
"""

import os
import tempfile
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction,
    SetEnvironmentVariable, ExecuteProcess
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition


def _package_exists(pkg_name):
    try:
        get_package_share_directory(pkg_name)
        return True
    except Exception:
        return False


def generate_launch_description():
    pkg_competition_world = get_package_share_directory('competition_world')
    pkg_competition_vehicle = get_package_share_directory('competition_vehicle')
    pkg_competition_tasks = get_package_share_directory('competition_tasks')

    has_slam_toolbox = _package_exists('slam_toolbox')
    has_rviz2 = _package_exists('rviz2')

    if not has_slam_toolbox:
        print('[WARN] slam_toolbox 未安装! SLAM不可用.')
    if not has_rviz2:
        print('[WARN] rviz2 未安装! 可视化不可用.')

    # ===== 解析 URDF =====
    urdf_xacro_path = os.path.join(
        pkg_competition_vehicle, 'urdf', 'rescue_vehicle.urdf.xacro'
    )
    xacro_doc = xacro.parse(open(urdf_xacro_path))
    xacro.process_doc(xacro_doc)
    robot_description_str = xacro_doc.toxml()

    urdf_temp = tempfile.NamedTemporaryFile(
        mode='w', suffix='.urdf', delete=False, prefix='rescue_vehicle_'
    )
    urdf_temp.write(robot_description_str)
    urdf_temp.close()

    print(f'[INFO] URDF 已写入: {urdf_temp.name}')

    # ===== 参数 =====
    world_file_arg = DeclareLaunchArgument(
        'world_file',
        default_value=os.path.join(pkg_competition_world, 'worlds', 'factory.world'),
    )
    x_arg = DeclareLaunchArgument('x', default_value='2.5')
    y_arg = DeclareLaunchArgument('y', default_value='0.5')
    z_arg = DeclareLaunchArgument('z', default_value='0.03')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='3.1416')
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value='rescue_vehicle')
    slam_arg = DeclareLaunchArgument('slam', default_value='true')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    tasks_arg = DeclareLaunchArgument('tasks', default_value='true')

    # ===== Gazebo 模型路径 =====
    gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            os.path.join(pkg_competition_world, 'models'),
            ':${GAZEBO_MODEL_PATH}'
        ]
    )

    actions = [
        world_file_arg, x_arg, y_arg, z_arg, yaw_arg, robot_name_arg,
        slam_arg, rviz_arg, tasks_arg, gazebo_model_path,
    ]

    # 1. Gazebo
    start_gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose',
             LaunchConfiguration('world_file'),
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so',
             '-s', 'libgazebo_ros_force_system.so'],
        output='screen'
    )
    actions.append(start_gzserver)
    start_gzclient = ExecuteProcess(cmd=['gzclient'], output='screen')
    actions.append(start_gzclient)

    # 2. Robot State Publisher
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description_str, 'use_sim_time': True}]
    ))

    # 3. Joint State Publisher
    actions.append(Node(
        package='joint_state_publisher', executable='joint_state_publisher',
        name='joint_state_publisher', output='screen',
        parameters=[{'use_sim_time': True, 'rate': 50}]
    ))

    # 4. Spawn 车辆 (延迟2秒)
    actions.append(TimerAction(period=2.0, actions=[Node(
        package='gazebo_ros', executable='spawn_entity.py',
        name='spawn_rescue_vehicle', output='screen',
        arguments=[
            '-entity', LaunchConfiguration('robot_name'),
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
            '-file', urdf_temp.name,
            '-timeout', '60.0',
        ]
    )]))

    # 5. SLAM Toolbox (可选, 延迟4秒)
    if has_slam_toolbox:
        actions.append(TimerAction(period=4.0, actions=[Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[
                os.path.join(pkg_competition_tasks, 'config', 'slam_params.yaml'),
                {'use_sim_time': True}
            ],
            condition=IfCondition(LaunchConfiguration('slam'))
        )]))

    # 6. RViz2 (可选, 延迟5秒)
    if has_rviz2:
        rviz_config = os.path.join(pkg_competition_vehicle, 'config', 'vehicle_display.rviz')
        actions.append(TimerAction(period=5.0, actions=[Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))
        )]))

    # 7. 任务节点 (延迟6秒)
    delay6 = TimerAction(period=6.0, actions=[
        # 走廊灾害识别
        Node(
            package='competition_tasks', executable='hazard_recognizer',
            name='hazard_recognizer', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('tasks'))
        ),
        # AprilTag 检测
        Node(
            package='competition_tasks', executable='april_tag_detector',
            name='april_tag_detector', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('tasks'))
        ),
        # 核心区识别
        Node(
            package='competition_tasks', executable='core_area_recognizer',
            name='core_area_recognizer', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('tasks'))
        ),
        # LiDAR靠墙巡线主控(全自动)
        Node(
            package='competition_tasks', executable='wall_follower',
            name='wall_follower', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('tasks'))
        ),
        # Gazebo→RViz位姿同步桥接
        Node(
            package='competition_tasks', executable='gazebo_pose_bridge',
            name='gazebo_pose_bridge', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('tasks'))
        ),
    ])
    actions.append(delay6)

    return LaunchDescription(actions)
