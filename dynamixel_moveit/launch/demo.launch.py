import os
import re

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    ld = LaunchDescription()

    # --- share dirs ---
    moveit_cfg_pkg = get_package_share_directory("dynamixel_moveit")
    gazebo_pkg = get_package_share_directory("gazebo_ros")

    # --- args ---
    ld.add_action(DeclareLaunchArgument("with_rviz", default_value="true"))
    ld.add_action(DeclareLaunchArgument("x", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("y", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("z", default_value="1.0"))

    # --- MoveIt config ---
    moveit_config = (
        MoveItConfigsBuilder("koch_arm", package_name="dynamixel_moveit")
        .robot_description(
            file_path="config/koch_arm.urdf.xacro",
            mappings={
                "initial_positions_file": os.path.join(
                    moveit_cfg_pkg, "config", "initial_positions.yaml"
                ),
            },
        )
        .robot_description_semantic(file_path="config/koch_arm.srdf")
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

    # Strip XML comments (they break gazebo_ros2_control's argument parser)
    moveit_config.robot_description["robot_description"] = re.sub(
        r"<!--.*?-->",
        "",
        moveit_config.robot_description["robot_description"],
        flags=re.DOTALL,
    )

    # --- Gazebo ---
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, "launch", "gazebo.launch.py")
        )
    )
    ld.add_action(gazebo)

    # --- Robot State Publisher ---
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
        output="screen",
    )
    ld.add_action(robot_state_publisher)

    # --- Spawn robot in Gazebo ---
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "6dof",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", LaunchConfiguration("z"),
        ],
        output="screen",
    )
    ld.add_action(TimerAction(period=5.0, actions=[spawn]))

    # --- Controller spawners ---
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=['/home/naina-si3521/arm_ws/src/dynamixel_moveit/config/ros2_controllers.yaml'],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        output="both",
    )
    jsb_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
        "joint_state_broadcaster",
        "--controller-manager",
        "/controller_manager",
    ],
)
    
    traj_spawner = Node(
        package='controller_manager',
        # parameters=[config_file],
        executable='spawner',
        arguments=['hardware_arm_controller'],
    )

    gripper_controller = Node(
            package='controller_manager',
            # parameters=[config_file],
            executable='spawner',
            arguments=['gripper_controller'],
        )
    # ld.add_action(ros2_control_node)
    ld.add_action(jsb_spawner)
    ld.add_action(traj_spawner)
    ld.add_action(gripper_controller)
    # --- Move Group ---
    config_dict = moveit_config.to_dict()
    config_dict.update({"use_sim_time": True})

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[config_dict],
        arguments=["--ros-args", "--log-level", "info"],
    )
    ld.add_action(move_group_node)

    # --- RViz ---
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
            {"use_sim_time": True},
        ],
        condition=IfCondition(LaunchConfiguration("with_rviz")),
    )
    ld.add_action(rviz)

    return ld