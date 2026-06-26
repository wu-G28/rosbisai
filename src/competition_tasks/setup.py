#!/usr/bin/env python3
"""
competition_tasks 包安装配置
"""

from setuptools import setup
from glob import glob
import os

package_name = 'competition_tasks'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', 'ament_index', 'resource_index', 'packages'),
         ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('lib', package_name), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Competition Team',
    maintainer_email='team@competition.com',
    description='科目一：事故勘探与处理 - 任务节点',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'number_recognizer = competition_tasks.number_recognizer:main',
            'april_tag_detector = competition_tasks.april_tag_detector:main',
            'obstacle_pusher = competition_tasks.obstacle_pusher:main',
            'steering_test = competition_tasks.steering_test:main',
            'hazard_recognizer = competition_tasks.hazard_recognizer:main',
            'mission_controller = competition_tasks.mission_controller:main',
            'core_area_recognizer = competition_tasks.core_area_recognizer:main',
            'position_monitor = competition_tasks.position_monitor:main',
            'wall_follower = competition_tasks.wall_follower:main',
            'gazebo_pose_bridge = competition_tasks.gazebo_pose_bridge:main',
        ],
    },
)
