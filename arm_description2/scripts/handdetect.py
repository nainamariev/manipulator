# #!/usr/bin/env python3

# import sys
# import termios
# import tty

# import rclpy
# from rclpy.node import Node
# from rclpy.action import ActionClient
# from control_msgs.action import FollowJointTrajectory
# from trajectory_msgs.msg import JointTrajectoryPoint


# JOINTS = [
#     'Revolute1', 'Revolute2', 'Revolute3',
#     'Revolute4', 'Revolute5', 'Revolute6'
# ]

# # Initial joint positions, in radians
# HOME = [0.0, 0.0, -0.535, 0.0, 0.0, 0.0]

# # Small changes for keyboard jogging
# STEP = 0.15


# def get_key():
#     """Read one keyboard key without pressing Enter."""
#     settings = termios.tcgetattr(sys.stdin)
#     try:
#         tty.setraw(sys.stdin.fileno())
#         key = sys.stdin.read(1)
#     finally:
#         termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
#     return key


# class KeyboardArmControl(Node):

#     def __init__(self):
#         super().__init__('keyboard_arm_control')

#         self.client = ActionClient(
#             self,
#             FollowJointTrajectory,
#             '/joint_trajectory_controller/follow_joint_trajectory'
#         )

#         self.positions = HOME.copy()
#         self.get_logger().info('Waiting for trajectory controller...')
#         if not self.client.wait_for_server(timeout_sec=10.0):
#             self.get_logger().error('Trajectory action server not available')
#             raise RuntimeError('Controller action server unavailable')

#     def move(self, positions, duration=2):
#         goal = FollowJointTrajectory.Goal()
#         goal.trajectory.joint_names = JOINTS

#         point = JointTrajectoryPoint()
#         point.positions = positions
#         point.time_from_start.sec = duration

#         goal.trajectory.points = [point]

#         self.get_logger().info(f'Sending positions: {positions}')
#         send_future = self.client.send_goal_async(
#             goal, feedback_callback=self.feedback
#         )
#         rclpy.spin_until_future_complete(self, send_future)

#         goal_handle = send_future.result()
#         if goal_handle is None or not goal_handle.accepted:
#             self.get_logger().error('Trajectory goal rejected')
#             return False

#         result_future = goal_handle.get_result_async()
#         rclpy.spin_until_future_complete(self, result_future)

#         result = result_future.result()
#         if result is not None and result.result.error_code == 0:
#             self.positions = positions.copy()
#             self.get_logger().info('Movement completed')
#             return True

#         self.get_logger().error('Trajectory failed')
#         return False

#     def feedback(self, feedback_msg):
#         feedback = feedback_msg.feedback
#         self.get_logger().info(
#             f'Trajectory desired time: '
#             f'{feedback.desired.time_from_start.sec}s'
#         )

#     def pick_and_place(self):
#         # Example joint-space sequence. Adapt these poses to your setup.
#         poses = [
#             ('Approach', HOME),
#             ('Pick', [0.0, -0.2, -0.7, 0.0, 0.0, 0.0]),
#             ('Lift',  [0.0, -0.1, -0.5, 0.0, 0.0, 0.0]),
#             ('Place', [0.4, -0.2, -0.7, 0.0, 0.0, 0.0]),
#             ('Return home', HOME),
#         ]

#         for name, pose in poses:
#             self.get_logger().info(f'Action: {name}')
#             if not self.move(pose, duration=3):
#                 self.get_logger().error('Sequence stopped')
#                 return

#         self.get_logger().info(
#             'Joint sequence finished. Gripper control is not included.'
#         )


# def main():
#     rclpy.init()
#     node = None

#     try:
#         node = KeyboardArmControl()
#         print("""
# Koch arm keyboard control
# -------------------------
# 1 / 2 : Joint 1 + / -
# 3 / 4 : Joint 2 + / -
# 5 / 6 : Joint 3 + / -
# 7 / 8 : Joint 4 + / -
# 9 / 0 : Joint 5 + / -
# - / = : Joint 6 + / -
# h     : Go home
# p     : Example pick-and-place sequence
# x     : Exit
# """)

#         while rclpy.ok():
#             key = get_key()

#             if key == 'x':
#                 break
#             elif key == 'p':
#                 node.pick_and_place()
#             elif key == 'h':
#                 node.move(HOME)
#             elif key in '1234567890-=':
#                 index = {
#                     '1': (0, 1), '2': (0, -1),
#                     '3': (1, 1), '4': (1, -1),
#                     '5': (2, 1), '6': (2, -1),
#                     '7': (3, 1), '8': (3, -1),
#                     '9': (4, 1), '0': (4, -1),
#                     '-': (5, 1), '=': (5, -1),
#                 }[key]

#                 joint, direction = index
#                 target = node.positions.copy()
#                 target[joint] += direction * STEP
#                 node.move(target)

#     except (KeyboardInterrupt, RuntimeError):
#         pass
#     finally:
#         if node is not None:
#             node.destroy_node()
#         if rclpy.ok():
#             rclpy.shutdown()


# if __name__ == '__main__':
#     main()






















# =============================================================================
# =============================================================================
# =============================================================================
# =============================================================================


