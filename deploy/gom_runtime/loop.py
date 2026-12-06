"""The fixed-rate control loop and the slow move to the start pose. numpy only.

    io = MyRobotIO(Calibration("calibration.json"))
    controller = Controller.from_folder("deploy/bundles")
    ramp_to(io, controller.start_pose(), seconds=3.0)
    controller.start(io.read())
    run(io, controller, on_step=lambda c, t: ...)     # on_step can issue requests (walk, greet...) from a keyboard, etc.
"""

import math
import time

import numpy as np


class LoopError(RuntimeError):
    pass


def check_sensors(sensors, previous_stamp, dt, joints):
    if any(j not in sensors.joint_pos or j not in sensors.joint_vel for j in joints):
        raise LoopError("joint reading missing")
    values = list(sensors.joint_pos.values()) + list(sensors.joint_vel.values()) + list(sensors.gyro) + list(sensors.quat)
    if not np.all(np.isfinite(values)):
        raise LoopError("non-finite sensor reading")
    if abs(np.linalg.norm(sensors.quat) - 1) > 0.05:
        raise LoopError("IMU orientation is not a unit quaternion")
    if previous_stamp is not None and not 0 < sensors.stamp - previous_stamp < 3 * dt:
        raise LoopError(f"sensor time stepped by {sensors.stamp - previous_stamp:.3f} s")


def ramp_to(io, pose, seconds=3.0, dt=0.02):
    """Move from wherever the joints are to pose along a straight line in joint space (robot supported, not standing)."""
    start = io.read().joint_pos
    steps = max(1, round(seconds / dt))
    for i in range(1, steps + 1):
        s = i / steps
        s = 10 * s**3 - 15 * s**4 + 6 * s**5
        io.write({j: start[j] + (pose[j] - start[j]) * s for j in pose})
        time.sleep(dt)


def run(io, controller, seconds=None, on_step=None, max_late_steps=5):
    """Call controller.step every controller.dt until seconds have passed (None = until interrupted).

    Any error (bad sensor reading, missed deadlines, non-finite action) calls io.hold() and re-raises."""
    dt = controller.dt
    joints = list(controller.limits)
    late, stamp = 0, None
    next_time = time.monotonic()
    steps = math.inf if seconds is None else round(seconds / dt)
    count = 0
    try:
        while count < steps:
            sensors = io.read()
            check_sensors(sensors, stamp, dt, joints)
            stamp = sensors.stamp
            if on_step:
                on_step(controller, controller.time)
            io.write(controller.step(sensors))
            count += 1
            next_time += dt
            wait = next_time - time.monotonic()
            if wait > 0:
                time.sleep(wait)
                late = 0
            else:
                late += 1
                if late > max_late_steps:
                    raise LoopError(f"{late} control steps in a row missed the {dt * 1000:.0f} ms deadline")
                next_time = time.monotonic()
    except BaseException:
        io.hold()
        raise
