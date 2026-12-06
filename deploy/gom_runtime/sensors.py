"""What the runtime reads each control step, and the orientation maths it needs. numpy only.

Frames as in simulation: torso (URDF root link) +X forward, +Y left, +Z up; world +Z up. Joint angles in URDF radians.
"""

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Sensors:
    joint_pos: dict  # {joint name: rad}, URDF convention (zero and sign as in the URDF)
    joint_vel: dict  # {joint name: rad/s}
    gyro: np.ndarray  # torso angular velocity in the torso frame, rad/s
    quat: np.ndarray  # torso orientation, w x y z, torso frame -> world; only tilt and changes of yaw are used
    stamp: float = 0.0  # seconds, monotonic clock of the controller computer
    extra: dict = field(default_factory=dict)

    @property
    def gravity(self):
        """Unit gravity direction in the torso frame ([0, 0, -1] when upright), as Isaac's projected_gravity_b."""
        return -rotation(self.quat)[2, :]

    @property
    def yaw(self):
        w, x, y, z = self.quat
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    @property
    def pitch(self):
        """+ = nose down (asin of the forward component of gravity), as GomEnv.torso_yaw_pitch."""
        return math.asin(min(1.0, max(-1.0, float(self.gravity[0]))))

    @property
    def roll(self):
        """+ = leaning onto the left side."""
        g = self.gravity
        return math.atan2(-g[1], -g[2])

    @property
    def tilt(self):
        """Angle between the torso up axis and world up, rad."""
        return math.acos(min(1.0, max(-1.0, -float(self.gravity[2]))))


def rotation(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quaternion(matrix):
    """Rotation matrix to w x y z (Shepperd's method: divide by the largest component)."""
    m = np.asarray(matrix, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > max(m[0, 0], m[1, 1], m[2, 2]):
        s = 2 * math.sqrt(1 + trace)
        q = [s / 4, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] >= m[1, 1] and m[0, 0] >= m[2, 2]:
        s = 2 * math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [(m[2, 1] - m[1, 2]) / s, s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] >= m[2, 2]:
        s = 2 * math.sqrt(1 - m[0, 0] + m[1, 1] - m[2, 2])
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s]
    else:
        s = 2 * math.sqrt(1 - m[0, 0] - m[1, 1] + m[2, 2])
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4]
    q = np.array(q)
    return q / np.linalg.norm(q)


def wrap(angle):
    """Into [-pi, pi), as torch.remainder(a + pi, 2 pi) - pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def imu_to_torso(gyro_imu, quat_imu, imu_rotation):
    """IMU readings to the torso frame. imu_rotation (3x3): v_torso = imu_rotation @ v_imu, from the mounting."""
    r = np.asarray(imu_rotation, dtype=float)
    return r @ np.asarray(gyro_imu, dtype=float), quaternion(rotation(quat_imu) @ r.T)
