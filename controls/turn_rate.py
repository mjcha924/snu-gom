"""Turn-in-place rate correction for policies/paw-stride-v1 (stride_e), outside the policy.

The policy turns faster than commanded. Measured in simulation (10 s turning in place, 2 runs each, nominal physics):
yaw-rate command (rad/s) -> measured rate. Commands of +-0.05 did not turn at all.
"""

import numpy as np

COMMAND = np.array([-0.40, -0.30, -0.25, -0.20, -0.16, -0.12, -0.08, 0.08, 0.12, 0.16, 0.20, 0.25, 0.30, 0.40])
MEASURED = np.array([-0.726, -0.541, -0.428, -0.314, -0.229, -0.153, -0.084, 0.133, 0.211, 0.287, 0.364, 0.454, 0.540, 0.716])


def command_for(rate):
    """Yaw-rate command that gives this turn-in-place rate (rad/s). Rates slower than the slowest measured turn
    (0.084 right, 0.133 left) are not reachable by a steady command and return that command's sign x 0.08."""
    rate = float(rate)
    if rate == 0.0:
        return 0.0
    side = MEASURED > 0 if rate > 0 else MEASURED < 0
    measured, command = MEASURED[side], COMMAND[side]
    order = np.argsort(np.abs(measured))
    return float(np.sign(rate) * np.interp(abs(rate), np.abs(measured[order]), np.abs(command[order])))
