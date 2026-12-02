#!/usr/bin/env python3
"""Start ros2_control for the physical Koch arm (no Gazebo)."""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder



def generate_launch_description():
    # chnage port to /dev/ttyUSB as per arm connection
    # chain1_port = '/dev/u2d2_12v_follower'
    # chain2_port = '/dev/u2d2_5v_follower'
    chain1_port = '/dev/ttyUSB0'
    chain2_port = '/dev/ttyUSB1'

    
    package_share = get_package_share_directory('arm_description2')
    moveit_cfg_pkg = get_package_share_directory("dynamixel_moveit")

    rviz_config = os.path.join(
            package_share, 'rviz', 'display_rviz.rviz'
        )
    xacro_path = os.path.join(package_share, 'urdf', 'koch_arm.xacro')
    controllers_path = os.path.join(moveit_cfg_pkg, 'config', 'ros2_controllers.yaml')
    srdf_path = os.path.join(moveit_cfg_pkg, 'config', 'koch_arm.srdf')
    kinematics_path = os.path.join(moveit_cfg_pkg, 'config', 'kinematics.yaml')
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
    parameters=[
        {'robot_description': robot_description},
        controllers_path,
    ],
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

    gripper_controller = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gripper_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
        )
    
    moveit_config = (
            MoveItConfigsBuilder("koch_arm", package_name="dynamixel_moveit")
            .robot_description(
                file_path="config/koch_arm.xacro",
                    mappings={
                                'with_ros2_control': 'true',
                                'initial_positions_file': initial_positions_path,
                                'chain1_port': chain1_port,
                                'chain2_port': chain2_port,
                            }
            )
            .robot_description_semantic(file_path="config/koch_arm.srdf",)
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .robot_description_kinematics(file_path="config/kinematics.yaml")
            .planning_pipelines(pipelines=["ompl"])
            .planning_scene_monitor(
                publish_robot_description=True,
                publish_robot_description_semantic=True,
                publish_planning_scene=True,
            )
            .to_moveit_configs()
        )
    config_dict = moveit_config.to_dict()
    config_dict.update({"use_sim_time": False})
    
    move_group_node = Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[config_dict],
            arguments=["--ros-args", "--log-level", "info"],
        )
    

    rviz_cfg = os.path.join(moveit_cfg_pkg, "config", "moveit.rviz")
    rviz = Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_cfg],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
                {"use_sim_time": False},
            ]
            )
    pick_place=Node(
            package='arm_description2',
            executable='pick_place_server',
            parameters=[
                config_dict,
                {'use_sim_time': False},   # only if running in simulation
            ],
            output='screen',
        )

    return LaunchDescription([
        LogInfo(msg=f'Real Koch arm: chain1={chain1_port} chain2={chain2_port}'),
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster,
        arm_controller,
        gripper_controller,
        move_group_node,
        rviz,
        pick_place
    ])
