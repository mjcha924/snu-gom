"""Turn-in-place rate correction for policies/paw-stride-v2 (s2r_d), outside the policy.

Measured in simulation (scripts/stress_test.py, ideal robot, 16 robots, 10 s turning in place from standing):
yaw-rate command (rad/s) -> average rate. Fast commands overshoot, slow ones undershoot, and commands of +-0.12 or less
barely turn (0.015 left, 0.005 right; +-0.05 and +-0.08 not at all), so the table starts at +-0.16.
"""

import numpy as np

COMMAND = np.array([-0.40, -0.30, -0.25, -0.20, -0.16, 0.16, 0.20, 0.25, 0.30, 0.40])
MEASURED = np.array([-0.734, -0.396, -0.233, -0.111, -0.037, 0.080, 0.159, 0.274, 0.397, 0.636])


def command_for(rate):
    """Yaw-rate command that gives this turn-in-place rate (rad/s). Rates slower than the slowest measured turn
    (0.080 left, 0.037 right) are not reachable by a steady command and return that command's sign x 0.16."""
    rate = float(rate)
    if rate == 0.0:
        return 0.0
    side = MEASURED > 0 if rate > 0 else MEASURED < 0
    measured, command = MEASURED[side], COMMAND[side]
    order = np.argsort(np.abs(measured))
    return float(np.sign(rate) * np.interp(abs(rate), np.abs(measured[order]), np.abs(command[order])))
