#!/usr/bin/env python3


"""
Keyboard control for the Koch arm.

Sends FollowJointTrajectory action goals to joint_trajectory_controller.
Targets start from the CURRENT joint positions, so nothing jumps to zero.

Keys
  1-6        select joint (Revolute1..Revolute6)
  w / UP     increase selected joint by one step
  s / DOWN   decrease selected joint by one step
  [ / ]      smaller / larger step
  o / c      open / close gripper (Revolute6)
  r          re-sync targets to current joint positions
  p          print current and target positions
  h          help
  x or q     quit
"""
import math
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["Revolute1", "Revolute2", "Revolute3", "Revolute4", "Revolute5", "Revolute6"]

# Software limits (rad). Tighten these to the real range of your arm.
LIMITS = {
    "Revolute1": (-3.14, 3.14),
    "Revolute2": (-1.57, 1.57),
    "Revolute3": (-1.57, 1.206),
    "Revolute4": (-1.57, 1.57),
    "Revolute5": (-3.14, 3.14),
    "Revolute6": (0.0, 1.5708),
}

HELP = __doc__


class KeyboardArm(Node):
    def __init__(self):
        super().__init__("keyboard_arm_control")
        self.declare_parameter(
            "action_name", "/joint_trajectory_controller/follow_joint_trajectory"
        )
        self.declare_parameter("step", 0.05)           # rad per key press
        self.declare_parameter("max_speed", 0.4)       # rad/s, limits motion speed
        self.declare_parameter("min_time", 0.5)        # s, shortest move
        self.declare_parameter("gripper_open", 1.5708)
        self.declare_parameter("gripper_close", 0.0)

        self.step = float(self.get_parameter("step").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.min_time = float(self.get_parameter("min_time").value)
        self.g_open = float(self.get_parameter("gripper_open").value)
        self.g_close = float(self.get_parameter("gripper_close").value)

        self.current = {}
        self.target = {}
        self.selected = 0
        self.lock = threading.Lock()

        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.client = ActionClient(
            self, FollowJointTrajectory, self.get_parameter("action_name").value
        )

    # ---------------- state ----------------
    def on_state(self, msg):
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                if n in JOINTS:
                    self.current[n] = p

    def have_state(self):
        with self.lock:
            return all(j in self.current for j in JOINTS)

    def sync_targets(self):
        with self.lock:
            self.target = {j: self.current[j] for j in JOINTS}

    # ---------------- commands ----------------
    def clamp(self, joint, value):
        lo, hi = LIMITS[joint]
        return min(max(value, lo), hi)

    def move_selected(self, direction):
        joint = JOINTS[self.selected]
        with self.lock:
            old = self.target[joint]
            self.target[joint] = self.clamp(joint, old + direction * self.step)
        self.send()

    def set_gripper(self, value):
        joint = "Revolute6"
        with self.lock:
            self.target[joint] = self.clamp(joint, value)
        self.send()

    def send(self):
        with self.lock:
            target = dict(self.target)
            current = dict(self.current)

        biggest = max(abs(target[j] - current[j]) for j in JOINTS)
        duration = max(self.min_time, biggest / self.max_speed)

        point = JointTrajectoryPoint()
        point.positions = [target[j] for j in JOINTS]
        point.time_from_start = Duration(
            sec=int(duration), nanosec=int((duration % 1.0) * 1e9)
        )

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [point]

        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(self.on_goal_response)

    def on_goal_response(self, fut):
        handle = fut.result()
        if not handle.accepted:
            print("\r\n[!] Goal rejected by controller\r")
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        code = fut.result().result.error_code
        if code != 0:
            print(f"\r\n[!] Trajectory failed, error_code={code}\r")

    # ---------------- display ----------------
    def status(self):
        joint = JOINTS[self.selected]
        with self.lock:
            tgt = self.target.get(joint, float("nan"))
        return (
            f"\r[{self.selected + 1}] {joint}  target={tgt:+.3f} rad "
            f"({math.degrees(tgt):+.1f} deg)  step={self.step:.3f}   "
        )

    def print_positions(self):
        with self.lock:
            lines = [
                f"  {j}: current={self.current.get(j, float('nan')):+.3f}  "
                f"target={self.target.get(j, float('nan')):+.3f}"
                for j in JOINTS
            ]
        print("\r\n" + "\r\n".join(lines) + "\r")


def read_key(timeout=0.1):
    if not select.select([sys.stdin], [], [], timeout)[0]:
        return None
    ch = sys.stdin.read(1)
    if ch == "\x1b":  # arrow keys: ESC [ A/B
        if select.select([sys.stdin], [], [], 0.01)[0]:
            seq = sys.stdin.read(2)
            return {"[A": "w", "[B": "s"}.get(seq)
        return None
    return ch


def main():
    rclpy.init()
    node = KeyboardArm()

    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    print("Waiting for /joint_states ...")
    while not node.have_state():
        time.sleep(0.1)
    print("Waiting for action server ...")
    if not node.client.wait_for_server(timeout_sec=10.0):
        print("Action server not found. Check: ros2 action list")
        rclpy.shutdown()
        return

    node.sync_targets()
    print(HELP.replace("\n", "\r\n"))

    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print(node.status(), end="", flush=True)
        while rclpy.ok():
            key = read_key()
            if key is None:
                continue
            if key in ("x", "q", "\x03"):
                break
            elif key in "123456" and key != "":
                node.selected = int(key) - 1
            elif key == "w":
                node.move_selected(+1)
            elif key == "s":
                node.move_selected(-1)
            elif key == "[":
                node.step = max(0.005, node.step / 2.0)
            elif key == "]":
                node.step = min(0.5, node.step * 2.0)
            elif key == "o":
                node.set_gripper(node.g_open)
            elif key == "c":
                node.set_gripper(node.g_close)
            elif key == "r":
                node.sync_targets()
            elif key == "p":
                node.print_positions()
            elif key == "h":
                print("\r\n" + HELP.replace("\n", "\r\n"))
            print(node.status(), end="", flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print("\nbye")
        rclpy.shutdown()


if __name__ == "__main__":
    main()