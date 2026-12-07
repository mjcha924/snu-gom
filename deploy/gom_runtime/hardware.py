"""The boundary to the real robot: read sensors, write joint targets. numpy only.

The motor bus, board and IMU are not chosen yet, so this file defines what any of them must provide (RobotIO) and how
motor units map to URDF radians (Calibration). EchoIO stands in for the robot on a PC.

What the policies were trained with (bundle spec "motors"): Dynamixel X-series in position mode at 5 V, firmware
position P gain 3200 (trained over 2400-4000), I and D gains 0, no profile velocity limit (the runtime limits target
speed itself). Hip pitch and knee: XC330-M288-T; everything else XL330-M288-T.
"""

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .sensors import Sensors, imu_to_torso

TICKS_PER_RAD = 4096 / (2 * math.pi)  # Dynamixel X-series position resolution


@dataclass
class JointCalibration:
    id: int  # motor ID on the bus
    zero_tick: float  # motor position (ticks) where the URDF joint angle is 0
    direction: int  # +1 if motor ticks increase with the URDF angle, -1 if they decrease
    min_rad: float  # measured safe travel, URDF radians
    max_rad: float

    def to_ticks(self, rad):
        rad = min(max(rad, self.min_rad), self.max_rad)
        return int(round(self.zero_tick + self.direction * rad * TICKS_PER_RAD))

    def to_rad(self, ticks):
        return (ticks - self.zero_tick) * self.direction / TICKS_PER_RAD


class Calibration:
    """Per-robot measurements, kept out of the repository's defaults (see deploy/calibration.example.json)."""

    def __init__(self, path):
        data = json.loads(Path(path).read_text())
        if data.get("measured") is not True:
            raise ValueError(f"{path}: not marked as measured (the example file holds placeholders only)")
        self.joints = {name: JointCalibration(**values) for name, values in data["joints"].items()}
        self.imu_rotation = np.array(data["imu"]["rotation_to_torso"], dtype=float)
        if not np.allclose(self.imu_rotation @ self.imu_rotation.T, np.eye(3), atol=1e-6):
            raise ValueError("imu.rotation_to_torso is not a rotation matrix")
        for name, joint in self.joints.items():
            if joint.direction not in (1, -1) or not joint.min_rad < joint.max_rad:
                raise ValueError(f"{name}: direction must be +1 or -1 and min_rad < max_rad")

    def check_covers(self, joint_names):
        missing = sorted(set(joint_names) - set(self.joints))
        if missing:
            raise ValueError(f"calibration has no entry for {missing}")


class RobotIO:
    """What the controller needs from the hardware. Implement for the chosen board, motors and IMU."""

    def read(self) -> Sensors:
        """Joint angles and speeds (URDF radians, via Calibration), torso gyro and orientation (via imu_to_torso),
        all sampled together, with the controller's monotonic time."""
        raise NotImplementedError

    def write(self, targets: dict) -> None:
        """Send every joint's goal position in one bus transaction (Dynamixel: sync write of Goal Position)."""
        raise NotImplementedError

    def hold(self) -> None:
        """Fault response: keep the motors holding their present position. Turning torque off drops the robot."""
        raise NotImplementedError


class DynamixelIO(RobotIO):
    """Placeholder until the bus hardware is chosen (U2D2 from the computer, or an OpenRB-150 in between).

    Setup it must do once: position control mode, Position P Gain = spec motors.position_p_gain, Position I and D
    Gain 0, Profile Velocity 0, Return Delay Time 0, torque on. Each step: sync read Present Position and Present
    Velocity of all joints, read the IMU, then sync write Goal Position. Measure the read-compute-write time: training
    allowed up to one 20 ms step of delay.
    """

    def __init__(self, calibration, port=None):
        self.calibration = calibration
        raise NotImplementedError("pick the motor interface first; see the class docstring for what it must do")


class EchoIO(RobotIO):
    """A stand-in robot for PC tests: every joint reaches its target at once; the torso stays where it is put."""

    def __init__(self, pose, dt=0.02, imu=None):
        self.pose = dict(pose)
        self.velocity = dict.fromkeys(pose, 0.0)
        self.dt = dt
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])
        self.gyro = np.zeros(3)
        self.imu = imu  # optional (gyro, quat) in IMU frame + rotation, to test the mounting conversion
        self.written = []

    def read(self):
        gyro, quat = self.gyro, self.quat
        if self.imu is not None:
            gyro, quat = imu_to_torso(*self.imu)
        return Sensors(dict(self.pose), dict(self.velocity), np.array(gyro), np.array(quat), time.monotonic())

    def write(self, targets):
        for name, value in targets.items():
            self.velocity[name] = (value - self.pose.get(name, value)) / self.dt
            self.pose[name] = value
        self.written.append(dict(targets))

    def hold(self):
        self.velocity = dict.fromkeys(self.pose, 0.0)
