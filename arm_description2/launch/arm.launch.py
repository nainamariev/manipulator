#!/usr/bin/env python3
"""Start ros2_control for the physical Koch arm (no Gazebo)."""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def generate_launch_description():
    # chnage port to /dev/ttyUSB as per arm connection
    # chain1_port = '/dev/u2d2_12v_follower'
    # chain2_port = '/dev/u2d2_5v_follower'
    chain1_port = '/dev/ttyUSB0'
    chain2_port = '/dev/ttyUSB1'

    
    package_share = get_package_share_directory('arm_description2')
    rviz_config = os.path.join(
            package_share, 'rviz', 'display_rviz.rviz'
        )
    xacro_path = os.path.join(package_share, 'urdf', 'koch_arm.xacro')
    controllers_path = os.path.join(package_share, 'params', 'ros2_controllers.yaml')
    initial_positions_path = os.path.join(
        package_share, 'params', 'initial_positions.yaml'
    )

    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            'with_ros2_control': 'true',
            'initial_positions_file': initial_positions_path,
            'chain1_port': chain1_port,
            'chain2_port': chain2_port,
        },
    ).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
        remappings=[('robot_description', '/robot_description')],
        output='screen',
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_path],
        remappings=[('~/robot_description', '/robot_description')],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_trajectory_controller',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )
    

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription([
        LogInfo(msg=f'Real Koch arm: chain1={chain1_port} chain2={chain2_port}'),
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster,
        arm_controller,
        rviz
    ])
