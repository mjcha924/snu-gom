"""The scripted parts that ran around the walk and crouch policies in training: head, arms, steering, greetings.

Each mirrors the training environment code named in its docstring. If that code changes, change this too and run
deploy/check_replay.py and tests/walking/test_deploy.py, which compare the two step by step.
"""

import json
import math
from pathlib import Path

import numpy as np

from .sensors import wrap


class HeadState:
    """Survives switching between the walk and crouch policies (one GomEnv in scripts/express.py)."""

    def __init__(self, yaw=0.0):
        self.heading_ref = yaw
        self.position = np.zeros(2)
        self.velocity = np.zeros(2)
        self.step_weight = 0.0
        self.lead = 0.0


def head_targets(spec, state, sensors, dt, commands, stepping, phase, turn=None):
    """Neck yaw and pitch targets (URDF radians). GomEnv.head_targets / smooth_head_targets."""
    yaw, pitch, roll = sensors.yaw, sensors.pitch, sensors.roll
    signs = np.asarray(spec["signs"])
    nod = math.radians(spec["nod_deg"]) * 0.5 * (1 - math.cos(4 * math.pi * phase))
    if spec["controller"] == "smooth":
        state.heading_ref = wrap(state.heading_ref + (dt / 0.5) * wrap(yaw - state.heading_ref))
        wobble = wrap(yaw - state.heading_ref)
        lead = 0.5 * commands[2]
        if spec["turn_by_angle"] and turn is not None and turn.active and not turn.done:
            lead = 0.7 * turn.error
        state.lead += (dt / 0.25) * (lead - state.lead)
        cap = spec["yaw_cap"]
        goal_yaw = min(cap, max(-cap, -spec["cancel"] * wobble + state.lead))
        goal_pitch = -pitch
        state.step_weight += (dt / 0.3) * (float(stepping) - state.step_weight)
        if spec["style"] == "waddle":
            goal_yaw = min(cap, max(-cap, goal_yaw + spec["waddle_yaw"] * roll * state.step_weight))
            goal_pitch = goal_pitch + nod * state.step_weight
        omega = 2 * math.pi * spec["bandwidth_hz"]
        accel = omega * omega * (goal_yaw - state.position[0]) - 2 * omega * state.velocity[0]
        rate = spec["rate_limit"]
        state.velocity[0] = min(rate, max(-rate, state.velocity[0] + accel * dt))
        state.position[0] = state.position[0] + state.velocity[0] * dt
        state.position[1] = goal_pitch
        desired = state.position / signs
    else:  # "v1"
        state.heading_ref = wrap(state.heading_ref + (dt / 1.0) * wrap(yaw - state.heading_ref))
        parts = [-wrap(yaw - state.heading_ref), -pitch]
        if spec["steer_commands"]:
            parts[0] += 1.3 * commands[2]
        if spec["style"] == "waddle":
            parts[0] += spec["waddle_yaw"] * roll * float(stepping)
            parts[1] += nod * float(stepping)
        desired = np.array(parts) / signs
    limits = np.asarray(spec["limits"])
    return np.clip(desired, limits[:, 0], limits[:, 1])


class ArmSwing:
    """Shoulders swing with the opposite foot, scaled by walking speed. GomEnv.arm_positions (natural_arms)."""

    def __init__(self, spec):
        self.spec = spec
        self.offsets = np.zeros(len(spec["joints"]))

    def targets(self, neutral, phase, forward_speed, dt):
        s = self.spec
        if s["amplitude"] == 0:
            return np.asarray(neutral, dtype=float)
        wave = -np.cos(2 * math.pi * (phase - np.asarray(s["swing_start"])))
        scale = min(1.0, max(0.0, forward_speed / s["full_at_speed"]))
        self.offsets = self.offsets + (dt / s["ease_s"]) * (scale - self.offsets)
        return np.asarray(neutral) + s["amplitude"] * wave * self.offsets * np.asarray(s["forward_signs"])


class Turn:
    """Turn-by-angle state (GomEnv turn_mode, turn_done, turn_error...)."""

    def __init__(self):
        self.active = False
        self.done = False
        self.error = 0.0
        self.start = 0.0
        self.elapsed = 0.0


class Steering:
    """Sets the yaw-rate command from the IMU heading. GomEnv._pre_physics_step (steer_commands, turn_style "steps")
    and GomEnv.apply_schedule. Commands: forward speed m/s; yaw None = hold the current heading, a number = yaw rate
    rad/s, ("turn", degrees) = turn by that angle (+ = left)."""

    def __init__(self, spec, period):
        self.spec = spec
        self.period = period
        self.hold = False
        self.heading_target = 0.0
        self.turn = Turn()

    def apply(self, commands, forward, yaw_request, yaw, tick, dt):
        """Returns the new gait phase offset if the turn re-aligned the gait clock, else None."""
        turning = isinstance(yaw_request, (tuple, list))
        if turning and not self.spec["turn_by_angle"]:
            raise ValueError("this walk policy was not trained to turn by an angle")
        offset = math.radians(float(yaw_request[1])) if turning else 0.0
        commands[:] = [forward, 0.0, 0.0 if yaw_request is None or turning else float(yaw_request)]
        self.heading_target = yaw + offset
        self.hold = yaw_request is None
        self.turn.active, self.turn.done, self.turn.start, self.turn.elapsed = turning, False, yaw, 0.0
        if turning:  # GomEnv.align_turn_phase: the turning-side foot lifts first
            now = tick * dt / self.period
            return ((0.08 if offset > 0 else 0.58) - now) % 1.0
        return None

    def update(self, commands, yaw, dt):
        s = self.spec
        error = wrap(self.heading_target - yaw)
        if self.hold:
            commands[2] = min(s["rate_cap"], max(-s["rate_cap"], s["heading_gain"] * error))
        if self.turn.active:
            t = self.turn
            t.elapsed += dt
            total = wrap(self.heading_target - t.start)
            size, first, later = abs(total), math.radians(s["first_step_deg"]), math.radians(s["turn_step_deg"])
            window = (t.elapsed - 0.02 * self.period) / (0.5 * self.period)
            k = max(math.floor(window), 0)

            def cumulative(n):
                return 0.0 if n < 1 else min(size, first + later * (n - 1))

            finished = cumulative(k) >= size - 1e-4
            t.done = t.done or (finished and abs(error) < math.radians(s["turn_settle_deg"]))
            cap = s["turn_command_cap"]
            commands[2] = 0.0 if t.done else min(cap, max(-cap, 3.0 * error))
            t.error = error


def turn_command_for(rate, table):
    """Yaw-rate command that gives this turn-in-place rate (rad/s), from a measured table (controls/turn_rate.py).
    Rates slower than the slowest measured turn give that command."""
    rate = float(rate)
    if rate == 0.0 or table is None:
        return rate
    measured, command = np.asarray(table["measured"]), np.asarray(table["command"])
    side = measured > 0 if rate > 0 else measured < 0
    measured, command = measured[side], command[side]
    order = np.argsort(np.abs(measured))
    return float(np.sign(rate) * np.interp(abs(rate), np.abs(measured[order]), np.abs(command[order])))


class Expressions:
    """Greeting keyframes from bundles/expressions.json (exported from expressions/motions.py)."""

    def __init__(self, path):
        data = json.loads(Path(path).read_text())
        self.channels = data["channels"]
        self.motions = data["motions"]
        self.needs_bare_arm = set(data["needs_bare_arm"])
        self.bare_arm = math.radians(data["bare_arm_deg"])

    def duration(self, name):
        return self.motions[name][-1][0]

    def pose(self, name, t):
        """{channel: value} at time t with minimum-jerk easing, as expressions.motions.pose."""
        times, rows, last = [], [], dict.fromkeys(self.channels, 0.0)
        for when, change in self.motions[name]:
            last = {**last, **change}
            times.append(when)
            rows.append([last[c] for c in self.channels])
        times, rows = np.array(times, dtype=float), np.array(rows, dtype=float)
        t = float(np.clip(t, times[0], times[-1]))
        i = int(np.clip(np.searchsorted(times, t, side="right") - 1, 0, len(times) - 2))
        s = (t - times[i]) / (times[i + 1] - times[i])
        s = 10 * s**3 - 15 * s**4 + 6 * s**5
        return dict(zip(self.channels, rows[i] + (rows[i + 1] - rows[i]) * s))
