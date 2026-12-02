controller for arm in src

LAUNCH
ros2 launch controller_arm robot_6_dof.launch.py 
SEND COMMAND TO CONTROLLER
ros2 topic pub --once /joint_trajectory_controller/commands std_msgs/msg/Float64MultiArray "{data: [4.3, 5.2, 0.0, 1.0, 1.0, 6.0]}"
CHECK POSITION
ros2 topic echo /joint_states --field position


in joint_trajectory_controller there is topic and action command internally
in ours there is only topic command 

when changing controller:
1. launch field
2. urdf
3. controller.yaml
