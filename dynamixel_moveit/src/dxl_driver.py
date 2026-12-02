#!/usr/bin/env python3
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from dynamixel_sdk import (
    PortHandler, PacketHandler, GroupSyncWrite, GroupSyncRead,
    COMM_SUCCESS, DXL_LOBYTE, DXL_HIBYTE, DXL_LOWORD, DXL_HIWORD,
)

# X-series control table
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_PROFILE_ACCEL = 108
ADDR_PROFILE_VEL = 112
ADDR_GOAL_POS = 116
ADDR_PRESENT_POS = 132

TICKS_PER_REV = 4096.0

# name -> id, offset (ticks at 0 rad), dir (+1/-1), limits in rad
JOINTS = {
    "Revolute1": dict(id=1, offset=2048, dir=1, lo=-3.14, hi=3.14),
    "Revolute2": dict(id=2, offset=2048, dir=1, lo=-3.14, hi=3.14),
    "Revolute3": dict(id=3, offset=2048, dir=1, lo=-3.14, hi=3.14),
    "Revolute4": dict(id=4, offset=2048, dir=1, lo=-3.14, hi=3.14),
    "Revolute5": dict(id=5, offset=2048, dir=1, lo=-3.14, hi=3.14),
    "Revolute6": dict(id=6, offset=2048, dir=1, lo=0.0, hi=1.5708),
}


def rad_to_tick(name, rad):
    j = JOINTS[name]
    rad = min(max(rad, j["lo"]), j["hi"])
    return int(round(j["offset"] + j["dir"] * rad * TICKS_PER_REV / (2 * math.pi)))


def tick_to_rad(name, tick):
    j = JOINTS[name]
    return j["dir"] * (tick - j["offset"]) * 2 * math.pi / TICKS_PER_REV


class DxlDriver(Node):
    def __init__(self):
        super().__init__("dxl_driver")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 1000000)
        self.declare_parameter("profile_velocity", 50)      # raw units, low = slow/safe
        self.declare_parameter("profile_acceleration", 20)
        self.declare_parameter("rate", 50.0)

        self.lock = threading.Lock()
        self.cb_group = ReentrantCallbackGroup()

        self.port = PortHandler(self.get_parameter("port").value)
        self.packet = PacketHandler(2.0)
        if not self.port.openPort():
            raise RuntimeError("Failed to open port")
        if not self.port.setBaudRate(self.get_parameter("baud").value):
            raise RuntimeError("Failed to set baud rate")

        self.ids = {n: c["id"] for n, c in JOINTS.items()}
        self.sync_read = GroupSyncRead(self.port, self.packet, ADDR_PRESENT_POS, 4)
        for dxl_id in self.ids.values():
            self.sync_read.addParam(dxl_id)

        self.setup_motors()

        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(1.0 / self.get_parameter("rate").value, self.publish_state)

        self.arm_server = self.make_server("arm_controller",
                                           ["Revolute1", "Revolute2", "Revolute3", "Revolute4", "Revolute5"])
        self.grip_server = self.make_server("gripper_controller", ["Revolute6"])
        self.get_logger().info("Dynamixel driver ready")

    # ---------- low level ----------
    def write1(self, dxl_id, addr, val):
        r, e = self.packet.write1ByteTxRx(self.port, dxl_id, addr, val)
        if r != COMM_SUCCESS:
            self.get_logger().error(f"ID {dxl_id}: {self.packet.getTxRxResult(r)}")

    def write4(self, dxl_id, addr, val):
        r, e = self.packet.write4ByteTxRx(self.port, dxl_id, addr, val)
        if r != COMM_SUCCESS:
            self.get_logger().error(f"ID {dxl_id}: {self.packet.getTxRxResult(r)}")

    def setup_motors(self):
        pv = self.get_parameter("profile_velocity").value
        pa = self.get_parameter("profile_acceleration").value
        with self.lock:
            # read current positions first so torque-on does not make the arm jump
            current = self.read_raw()
            for name, dxl_id in self.ids.items():
                self.write1(dxl_id, ADDR_TORQUE_ENABLE, 0)
                self.write1(dxl_id, ADDR_OPERATING_MODE, 3)          # position control
                self.write4(dxl_id, ADDR_PROFILE_ACCEL, pa)
                self.write4(dxl_id, ADDR_PROFILE_VEL, pv)
                if current and name in current:
                    self.write4(dxl_id, ADDR_GOAL_POS, current[name])
                self.write1(dxl_id, ADDR_TORQUE_ENABLE, 1)

    def read_raw(self):
        """Return {name: tick} or None. Caller holds the lock."""
        if self.sync_read.txRxPacket() != COMM_SUCCESS:
            return None
        out = {}
        for name, dxl_id in self.ids.items():
            if not self.sync_read.isAvailable(dxl_id, ADDR_PRESENT_POS, 4):
                return None
            v = self.sync_read.getData(dxl_id, ADDR_PRESENT_POS, 4)
            if v > 2**31:
                v -= 2**32
            out[name] = v
        return out

    def read_positions(self):
        with self.lock:
            raw = self.read_raw()
        if raw is None:
            return None
        return {n: tick_to_rad(n, t) for n, t in raw.items()}

    def write_positions(self, targets):
        """targets: {joint_name: rad}"""
        sw = GroupSyncWrite(self.port, self.packet, ADDR_GOAL_POS, 4)
        for name, rad in targets.items():
            v = rad_to_tick(name, rad)
            data = [DXL_LOBYTE(DXL_LOWORD(v)), DXL_HIBYTE(DXL_LOWORD(v)),
                    DXL_LOBYTE(DXL_HIWORD(v)), DXL_HIBYTE(DXL_HIWORD(v))]
            sw.addParam(self.ids[name], data)
        with self.lock:
            sw.txPacket()
        sw.clearParam()

    # ---------- joint states ----------
    def publish_state(self):
        pos = self.read_positions()
        if pos is None:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(pos.keys())
        msg.position = list(pos.values())
        self.js_pub.publish(msg)

    # ---------- action servers ----------
    def make_server(self, ctrl_name, joint_names):
        return ActionServer(
            self, FollowJointTrajectory, f"/{ctrl_name}/follow_joint_trajectory",
            execute_callback=lambda gh: self.execute(gh, joint_names),
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=self.cb_group)

    @staticmethod
    def sample(points, t):
        """points: list of (time, [pos...]) sorted by time."""
        if t <= points[0][0]:
            return points[0][1]
        for (t0, p0), (t1, p1) in zip(points, points[1:]):
            if t <= t1:
                a = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
                return [x + a * (y - x) for x, y in zip(p0, p1)]
        return points[-1][1]

    def execute(self, goal_handle, allowed):
        traj = goal_handle.request.trajectory
        names = list(traj.joint_names)
        result = FollowJointTrajectory.Result()

        if set(names) != set(allowed) or not traj.points:
            self.get_logger().error(f"Joint mismatch: got {names}, expected {allowed}")
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            return result

        start = self.read_positions()
        if start is None:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            return result

        pts = [(0.0, [start[n] for n in names])]
        for p in traj.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            if t > pts[-1][0]:
                pts.append((t, list(p.positions)))
        total = pts[-1][0]

        dt = 1.0 / 50.0
        t0 = time.time()
        while True:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return FollowJointTrajectory.Result()
            t = time.time() - t0
            pos = self.sample(pts, min(t, total))
            self.write_positions(dict(zip(names, pos)))
            if t >= total:
                break
            time.sleep(dt)

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    def shutdown(self):
        with self.lock:
            for dxl_id in self.ids.values():
                self.write1(dxl_id, ADDR_TORQUE_ENABLE, 0)
        self.port.closePort()


def main():
    rclpy.init()
    node = DxlDriver()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()