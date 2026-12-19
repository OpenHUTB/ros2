#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS 2 Humble 启动文件：启动地形可通行性神经网络仿真节点。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    sim_rate_arg = DeclareLaunchArgument(
        "sim_rate", default_value="20.0", description="仿真控制频率 Hz")
    sim_rate = ParameterValue(LaunchConfiguration("sim_rate"), value_type=float)

    terrain_node = Node(
        package="uav_depth_terrain_passability_nn",
        executable="terrain_node",
        name="uav_depth_terrain_passability_nn",
        output="screen",
        parameters=[{"sim_rate": sim_rate}],
    )

    return LaunchDescription([sim_rate_arg, terrain_node])
