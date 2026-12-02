#!/usr/bin/env python3
"""Hand-gesture teleoperation for the Koch arm (5 DOF + gripper).

Webcam -> MediaPipe Hand Landmarker (Tasks API) -> gesture/pose logic ->
trajectory_msgs/JointTrajectory -> /joint_trajectory_controller/joint_trajectory

Design (why it works this way)
------------------------------
* The hand POSE (which fingers are extended) selects WHICH joints you control.
* Hand MOTION relative to where the hand was when the pose started is a
  joystick-style RATE command (small deadzone in the middle). Rate control is
  much safer on real hardware than mapping hand position directly to joint
  angle: if tracking glitches, the arm just stops drifting instead of jumping.
* The pinch gripper is the only absolute mapping (pinch distance -> opening),
  and it is speed-limited.
* Targets start from the real /joint_states, are clamped to the URDF limits
  (with a margin) and may never run more than MAX_LEAD ahead of the real arm.
* Control starts DISABLED. Press 'e' in the video window to enable.

The 6 actions
-------------
  OPEN PALM  (4 fingers up)         move left/right -> Revolute1 (base)
                                    move up/down    -> Revolute2 (shoulder)
                                    move closer/far -> Revolute3 (elbow)
  PEACE SIGN (index + middle up)    move up/down    -> Revolute4 (wrist pitch)
                                    tilt hand       -> Revolute5 (wrist roll)
  POINT + THUMB (only index up)     thumb-index distance -> Revolute6 (gripper)
                                    (pinch = close, spread = open)
  FIST / no hand / anything else    HOLD (arm stays where it is)

Keys (click the video window first): e = enable/disable, h = go home,
q or Esc = quit.
"""

import math
import os
import time
import urllib.request
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import mediapipe as mp
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# --------------------------------------------------------------------------
# Robot description
# --------------------------------------------------------------------------
JOINTS = ["Revolute1", "Revolute2", "Revolute3",
          "Revolute4", "Revolute5", "Revolute6"]

# Limits copied from koch_arm.xacro, shrunk by MARGIN so we never command the
# very end of a joint's travel.
URDF_LIMITS = [(-3.142, 3.142), (-1.5708, 1.5708), (-1.5708, 1.206),
               (-1.5708, 1.5708), (-3.142, 3.142), (0.0, 1.5708)]
MARGIN = 0.07
LIMITS = [(lo + MARGIN, hi - MARGIN) for lo, hi in URDF_LIMITS]

# Gripper joint values. ASSUMPTION: 0 = closed, larger = open. If your gripper
# is the other way round, swap these two numbers.
GRIP_CLOSED = 0.10
GRIP_OPEN = 1.20

# --------------------------------------------------------------------------
# Tuning (change these while testing)
# --------------------------------------------------------------------------
CONFIRM_FRAMES = 6        # frames a pose must be held before the mode switches
DEAD_X = 0.06             # deadzone, fraction of image width
DEAD_Y = 0.06             # deadzone, fraction of image height
DEAD_DEPTH = 0.12         # deadzone for closer/farther (log of size ratio)
DEAD_ROLL = 0.25          # deadzone for wrist tilt, radians (~14 deg)
GAIN_POS = 5.0            # rad/s per unit of displacement beyond the deadzone
GAIN_DEPTH = 3.0
GAIN_ROLL = 2.0
MAX_VEL = [1.0, 0.8, 0.8, 1.0, 1.2, 2.0]   # rad/s cap per joint
GRIP_SPEED = 2.0          # rad/s cap for the gripper
MAX_LEAD = 0.35           # rad: target may not run further than this ahead of the real arm
HOME_SPEED = 0.4          # rad/s while homing
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, GRIP_CLOSED]   # CHECK this pose is safe for your arm
PINCH_CLOSED = 0.25       # thumb-index distance / hand size when pinched
PINCH_OPEN = 1.00         # ... when spread wide
SMOOTH_ALPHA = 0.5        # 0..1, higher = less smoothing
PUBLISH_HZ = 20.0
HORIZON_S = 0.15          # time_from_start of every trajectory point

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
DEFAULT_MODEL = "~/.cache/hand_teleop/hand_landmarker.task"

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]

# (tip, pip) landmark indices for index, middle, ring, pinky
FINGERS = [(8, 6), (12, 10), (16, 14), (20, 18)]


# --------------------------------------------------------------------------
# Small math helpers
# --------------------------------------------------------------------------
# if a joint is allowed to move between -1.5 and 1.5 radians, a command of 2.0 becomes 1.5.
def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))

# Keeps an angle within [−π,π].
def wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))

# Calculates the 2D distance between two points.
def dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])

# Converts hand movement into a joystick-like velocity command.
# It performs three operations:
# Ignores small movements inside the deadzone.
# Scales larger movements using gain.
# Limits the result to -vmax through +vmax.
def axis(v: float, dead: float, gain: float, vmax: float) -> float:
    """Joystick curve: zero inside the deadzone, linear outside, capped."""
    if abs(v) <= dead:
        return 0.0
    return clamp(math.copysign(abs(v) - dead, v) * gain, -vmax, vmax)


# --------------------------------------------------------------------------
# Hand features
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Features:
    cx: float      # palm centre x, fraction of width (0 = left of image)
    cy: float      # palm centre y, fraction of height (0 = top of image)
    size: float    # wrist -> middle-finger knuckle length / image height
    roll: float    # radians; 0 = fingers straight up, + = tilted right in image
    pinch: float   # thumb-tip to index-tip distance / hand size
    pose: str      # ARM, WRIST, GRIPPER, HOLD or UNKNOWN

# tip is the fingertip landmark.
# pip is the finger's middle-joint landmark (the proximal interphalangeal joint).
def finger_extended(pts, tip: int, pip: int) -> bool:
    # An extended finger's tip is clearly farther from the wrist than its
    # middle joint; a curled finger's tip folds back towards the palm.
    return dist(pts[0], pts[tip]) > 1.1 * dist(pts[0], pts[pip])


def classify(pts) -> str:
    ext = tuple(finger_extended(pts, t, p) for t, p in FINGERS)
    if all(ext):
        return "ARM"
    if ext == (True, True, False, False):
        return "WRIST"
    if ext == (True, False, False, False):
        return "GRIPPER"
    if not any(ext):
        return "HOLD"
    return "UNKNOWN"


def extract(landmarks, w: int, h: int) -> Tuple[Features, list]:
    """landmarks: 21 normalised MediaPipe landmarks (objects with .x and .y)."""
    pts = [(p.x * w, p.y * h) for p in landmarks]
    palm = [pts[i] for i in (0, 5, 9, 13, 17)]
    cx = sum(p[0] for p in palm) / len(palm) / w
    cy = sum(p[1] for p in palm) / len(palm) / h
    size = dist(pts[0], pts[9])
    dx = pts[9][0] - pts[0][0]
    dy = pts[9][1] - pts[0][1]
    roll = math.atan2(dx, -dy)
    pinch = dist(pts[4], pts[8]) / max(size, 1e-6)
    return Features(cx, cy, max(size / h, 1e-6), roll, pinch, classify(pts)), pts


class Smoother:
#  alpha determines how quickly measurements respond to changes.

# self.s stores the previous smoothed measurements.

# Initially, self.s = None because no previous measurement exists.
    """Exponential smoothing of the continuous features (pose is not smoothed)."""

    def __init__(self, alpha: float):
        self.alpha = alpha
        self.s: Optional[Features] = None

    def __call__(self, f: Optional[Features]) -> Optional[Features]:
        # smoothed = previous + alpha * (current - previous)
        if f is None:
            self.s = None
            return None
        if self.s is None:
            self.s = f
            return f
        a, s = self.alpha, self.s
        self.s = Features(
            cx=s.cx + a * (f.cx - s.cx),
            cy=s.cy + a * (f.cy - s.cy),
            size=s.size + a * (f.size - s.size),
            roll=wrap(s.roll + a * wrap(f.roll - s.roll)),
            pinch=s.pinch + a * (f.pinch - s.pinch),
            pose=f.pose)
        return self.s


# --------------------------------------------------------------------------
# Gesture -> joint targets (no ROS in here, so it is easy to test)
# --------------------------------------------------------------------------
class GestureController:
    def __init__(self, signs: List[float]):
#         self.cand stores the candidate gesture.

#       self.cand_n counts how many consecutive frames that gesture has been detected.

        self.signs = list(signs)
        self.target = [0.0] * 6
        self.lo = [l for l, _ in LIMITS]
        self.hi = [h for _, h in LIMITS]
        self.mode = "NONE"
        self.cand = "NONE"
        self.cand_n = 0
        self.anchor: Optional[Features] = None
        self.enabled = False
        self.homing = False

    def sync(self, actual: List[float]) -> None:
        # Synchronizes the controller with the robot's actual joint positions
        """Start from the real arm pose; never snap if it is outside the margin."""
        self.target = list(actual)
        for i, p in enumerate(actual):
            self.lo[i] = min(LIMITS[i][0], p)
            self.hi[i] = max(LIMITS[i][1], p)
        self.homing = False

    def update(self, f: Optional[Features], actual: List[float], dt: float):
        # This is the main function that updates the target positions on each control-loop iteration.
        # It does four things:

        # Confirms gestures: A gesture must persist for CONFIRM_FRAMES before changing the active mode.

        # Sets the anchor: When a new mode is selected, it records the current hand measurements as the reference position.

        # Calculates motion: If control is enabled and the gesture is valid, it calls _velocities().

        # Updates and limits targets: It integrates the calculated velocities over dt, limits how far targets can get ahead of the actual arm, and clamps targets to the permitted joint limits.
        pose = f.pose if f is not None else "NONE"
        if pose == self.cand:
            self.cand_n += 1
        else:
            self.cand, self.cand_n = pose, 1
        if self.cand_n >= CONFIRM_FRAMES and self.cand != self.mode:
            self.mode, self.anchor = self.cand, f     # re-centre the joystick

        if self.homing:
            self._home(dt)
        elif (self.enabled and f is not None and self.anchor is not None
              and f.pose == self.mode):
            vel = self._velocities(f, dt)
            for i in range(6):
                t = self.target[i] + vel[i] * dt
                t = clamp(t, actual[i] - MAX_LEAD, actual[i] + MAX_LEAD)
                self.target[i] = clamp(t, self.lo[i], self.hi[i])
        return self.target

    def _velocities(self, f: Features, dt: float) -> List[float]:
        # Converts hand movement into velocities for individual joints.
        a, s = self.anchor, self.signs
        v = [0.0] * 6
        if self.mode == "ARM":
            v[0] = s[0] * axis(f.cx - a.cx, DEAD_X, GAIN_POS, MAX_VEL[0])
            v[1] = s[1] * axis(a.cy - f.cy, DEAD_Y, GAIN_POS, MAX_VEL[1])
            v[2] = s[2] * axis(math.log(f.size / a.size), DEAD_DEPTH,
                               GAIN_DEPTH, MAX_VEL[2])
        elif self.mode == "WRIST":
            v[3] = s[3] * axis(a.cy - f.cy, DEAD_Y, GAIN_POS, MAX_VEL[3])
            v[4] = s[4] * axis(wrap(f.roll - a.roll), DEAD_ROLL,
                               GAIN_ROLL, MAX_VEL[4])
        elif self.mode == "GRIPPER":
            k = clamp((f.pinch - PINCH_CLOSED) / (PINCH_OPEN - PINCH_CLOSED), 0, 1)
            goal = GRIP_CLOSED + k * (GRIP_OPEN - GRIP_CLOSED)
            v[5] = clamp((goal - self.target[5]) / max(dt, 1e-3),
                         -GRIP_SPEED, GRIP_SPEED)
        return v

    def _home(self, dt: float) -> None:
        done = True
        for i in range(6):
            step = clamp(HOME[i] - self.target[i], -HOME_SPEED * dt, HOME_SPEED * dt)
            self.target[i] += step
            if abs(HOME[i] - self.target[i]) > 0.01:
                done = False
        if done:
            self.homing = False


# --------------------------------------------------------------------------
# ROS node + webcam loop
# --------------------------------------------------------------------------
def ensure_model(path: str) -> str:
    path = os.path.expanduser(path)
    if os.path.isfile(path):
        return path
    os.makedirs(os.path.dirname(path), exist_ok=True)
    print(f"Downloading hand_landmarker.task to {path} ...")
    urllib.request.urlretrieve(MODEL_URL, path)
    return path


class TeleopNode(Node):
    def __init__(self):
        super().__init__("hand_gesture_teleop")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("model_path", DEFAULT_MODEL)
        self.declare_parameter("topic",
                               "/joint_trajectory_controller/joint_trajectory")
        self.declare_parameter("signs", [1.0] * 6)
        self.declare_parameter("mirror", True)

        self.signs = [float(x) for x in self.get_parameter("signs").value]
        if len(self.signs) != 6:
            raise ValueError("parameter 'signs' needs 6 values (+1.0 or -1.0)")
        self.mirror = bool(self.get_parameter("mirror").value)

        self.pub = self.create_publisher(
            JointTrajectory, self.get_parameter("topic").value, 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.actual = {}
        self.ctrl = GestureController(self.signs)
        self.smooth = Smoother(SMOOTH_ALPHA)

    # -- ROS side -----------------------------------------------------------
    def _on_js(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            if name in JOINTS:
                self.actual[name] = pos

    @property
    def ready(self) -> bool:
        return all(j in self.actual for j in JOINTS)

    def actual_list(self) -> List[float]:
        return [self.actual[j] for j in JOINTS]

    def publish(self, target: List[float]) -> None:
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in target]
        pt.time_from_start = Duration(sec=0, nanosec=int(HORIZON_S * 1e9))
        msg.points = [pt]
        self.pub.publish(msg)

    # -- main loop ----------------------------------------------------------
    def run(self) -> None:
        model = ensure_model(self.get_parameter("model_path").value)
        vision = mp.tasks.vision
        options = vision.HandLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=model),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.6,
            min_hand_presence_confidence=0.6,
            min_tracking_confidence=0.6)

        cap = cv2.VideoCapture(int(self.get_parameter("camera_index").value))
        if not cap.isOpened():
            self.get_logger().error("Cannot open the webcam (try camera_index:=1)")
            return
        self.get_logger().info(
            "Window focused? Press 'e' to enable control, 'h' to go home, 'q' to quit.")

        t0 = time.monotonic()
        last_t, last_pub, last_ts, fps = t0, 0.0, -1, 0.0

        with vision.HandLandmarker.create_from_options(options) as landmarker:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.0)
                ok, frame = cap.read()
                if not ok:
                    continue
                if self.mirror:
                    frame = cv2.flip(frame, 1)
                h, w = frame.shape[:2]

                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                now = time.monotonic()
                ts = max(int((now - t0) * 1000), last_ts + 1)
                last_ts = ts
                result = landmarker.detect_for_video(image, ts)

                feats, pts = None, None
                if result.hand_landmarks:
                    raw, pts = extract(result.hand_landmarks[0], w, h)
                    feats = self.smooth(raw)
                else:
                    self.smooth(None)

                dt = max(now - last_t, 1e-3)
                last_t = now
                fps = 0.9 * fps + 0.1 / dt

                if self.ready:
                    target = self.ctrl.update(feats, self.actual_list(), dt)
                else:
                    target = self.ctrl.target
                if (self.ctrl.enabled and self.ready
                        and now - last_pub >= 1.0 / PUBLISH_HZ):
                    self.publish(target)
                    last_pub = now

                self._draw(frame, pts, feats, fps)
                cv2.imshow("hand_gesture_teleop", frame)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("e"):
                    self._toggle_enable()
                if key == ord("h"):
                    self._go_home()

        cap.release()

    def _toggle_enable(self) -> None:
        if self.ctrl.enabled:
            self.ctrl.enabled = False
            self.get_logger().info("Control DISABLED")
        elif not self.ready:
            self.get_logger().warn("No /joint_states for all 6 joints yet")
        else:
            self.ctrl.sync(self.actual_list())
            self.ctrl.enabled = True
            self.get_logger().info("Control ENABLED")

    def _go_home(self) -> None:
        if not self.ready:
            self.get_logger().warn("No /joint_states for all 6 joints yet")
            return
        self.ctrl.sync(self.actual_list())
        self.ctrl.enabled = True
        self.ctrl.homing = True
        self.get_logger().info("Homing (HOME pose in the script)")

    # -- on-screen display --------------------------------------------------
    def _draw(self, frame, pts, f: Optional[Features], fps: float) -> None:
        h, w = frame.shape[:2]
        if pts is not None:
            for a, b in HAND_CONNECTIONS:
                cv2.line(frame, (int(pts[a][0]), int(pts[a][1])),
                         (int(pts[b][0]), int(pts[b][1])), (0, 255, 0), 2)
            for p in pts:
                cv2.circle(frame, (int(p[0]), int(p[1])), 3, (0, 0, 255), -1)
        c = self.ctrl
        if c.anchor is not None and c.mode in ("ARM", "WRIST"):
            ax, ay = c.anchor.cx * w, c.anchor.cy * h
            cv2.rectangle(frame, (int(ax - DEAD_X * w), int(ay - DEAD_Y * h)),
                          (int(ax + DEAD_X * w), int(ay + DEAD_Y * h)),
                          (255, 200, 0), 1)

        state = "ENABLED" if c.enabled else "DISABLED (press e)"
        if c.homing:
            state = "HOMING"
        lines = [
            f"control: {state}   fps {fps:4.1f}",
            f"mode: {c.mode}   seen pose: {f.pose if f else 'no hand'}",
        ]
        if f is not None:
            lines.append(f"pinch ratio {f.pinch:.2f} (closed<{PINCH_CLOSED}, open>{PINCH_OPEN})")
        if self.ready:
            lines.append("target: " + " ".join(f"{x:+.2f}" for x in c.target))
        else:
            lines.append("waiting for /joint_states ...")
        legend = [
            "PALM: L/R base, U/D shoulder, near/far elbow",
            "PEACE: U/D wrist pitch, tilt = wrist roll",
            "POINT+THUMB: pinch/spread = gripper",
            "FIST: hold    e enable  h home  q quit",
        ]
        color = (0, 255, 0) if c.enabled else (0, 165, 255)
        for i, text in enumerate(lines):
            cv2.putText(frame, text, (10, 22 + 22 * i),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
        for i, text in enumerate(legend):
            cv2.putText(frame, text, (10, h - 12 - 20 * (len(legend) - 1 - i)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


def main():
    rclpy.init()
    node = TeleopNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
