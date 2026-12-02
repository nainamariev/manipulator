import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg = get_package_share_directory("arm_moveit")

    # ---------------------------------------------------------
    # Launch arguments
    # ---------------------------------------------------------
    args = [
        DeclareLaunchArgument("with_rviz", default_value="true"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("baud", default_value="1000000"),
        DeclareLaunchArgument("profile_velocity", default_value="50"),
        DeclareLaunchArgument("profile_acceleration", default_value="20"),
        DeclareLaunchArgument(
            "driver_script",
            default_value=os.path.expanduser(
                "~/arm_ws/src/arm_moveit/src/dxl_driver.py"
            ),
        ),
    ]

    # ---------------------------------------------------------
    # MoveIt config (same files as the Gazebo launch)
    # ---------------------------------------------------------
    moveit_config = (
        MoveItConfigsBuilder("koch_arm", package_name="arm_moveit")
        .robot_description(
            file_path="config/koch_arm.urdf.xacro",
            mappings={
                "initial_positions_file": os.path.join(
                    pkg, "config", "initial_positions.yaml"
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

    # Real hardware: wall clock, not simulation time
    use_sim_time = {"use_sim_time": False}

    # ---------------------------------------------------------
    # Robot state publisher (TF from /joint_states)
    # ---------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, use_sim_time],
    )

    # ---------------------------------------------------------
    # Dynamixel driver: publishes /joint_states and serves
    #   /arm_controller/follow_joint_trajectory
    #   /gripper_controller/follow_joint_trajectory
    # ---------------------------------------------------------
    dxl_driver = ExecuteProcess(
        cmd=[
            "python3", LaunchConfiguration("driver_script"),
            "--ros-args",
            "-p", ["port:=", LaunchConfiguration("port")],
            "-p", ["baud:=", LaunchConfiguration("baud")],
            "-p", ["profile_velocity:=", LaunchConfiguration("profile_velocity")],
            "-p", ["profile_acceleration:=", LaunchConfiguration("profile_acceleration")],
        ],
        output="screen",
    )

    # ---------------------------------------------------------
    # Move group
    # ---------------------------------------------------------
    move_group_params = moveit_config.to_dict()
    move_group_params.update(use_sim_time)

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    # ---------------------------------------------------------
    # RViz
    # ---------------------------------------------------------
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(pkg, "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            use_sim_time,
        ],
        condition=IfCondition(LaunchConfiguration("with_rviz")),
    )

    # ---------------------------------------------------------
    # Launch order: driver first (so /joint_states exists), then MoveIt
    # ---------------------------------------------------------
    return LaunchDescription(
        args
        + [
            robot_state_publisher,
            dxl_driver,
            TimerAction(period=2.0, actions=[move_group]),
            TimerAction(period=3.0, actions=[rviz]),
        ]
    )