
#!/usr/bin/python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    package_share = get_package_share_directory('controller_arm')
    urdf_file = os.path.join(package_share, 'urdf', 'robot_model_6_dof.urdf.xacro')
    config_file = os.path.join(package_share, 'config', 'r6bot_controller.yaml')
    rviz_file = os.path.join(package_share, 'config', 'robot_6_dof.rviz')


    # Mock hardware instead of the Gazebo plugin, since there is no simulator here
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str,
    )
    gazebo=IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('gazebo_ros'), 
                    'launch', 
                    'gazebo.launch.py'
                )
            ))
    spawn=Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', '6dof',
                '-x', '0',
                '-y', '0',
                '-z', '0.0'
            ],
            output='screen'
        )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, config_file],
        output='both',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        # parameters=[config_file],
        arguments=['joint_state_broadcaster'],
    )

    traj_spawner = Node(
        package='controller_manager',
        # parameters=[config_file],
        executable='spawner',
        arguments=['joint_trajectory_controller'],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=['-d', rviz_file]
    )

    joint_state_publisher_gui_node = Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            parameters=[{'robot_description': Command(['xacro ', urdf_file])}],
    )

    return LaunchDescription([
        gazebo,
        spawn,
        robot_state_publisher,
        # control_node,
        jsb_spawner,
        # start the trajectory controller only after the broadcaster is up
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner,
                                           on_exit=[traj_spawner])),
        rviz,
        # joint_state_publisher_gui_node
    ])












