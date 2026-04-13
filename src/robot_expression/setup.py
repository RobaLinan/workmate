#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 机器人表情系统 - 安装配置
"""

from setuptools import setup

package_name = 'robot_expression'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['expression.launch.py']),
    ],
    install_requires=['setuptools', 'pygame'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS2 Robot Expression System with Pygame',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'expression_node = robot_expression.ros_node:main',
        ],
    },
)
