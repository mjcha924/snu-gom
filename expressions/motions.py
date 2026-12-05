"""Scripted greeting motions: arms, head and body height over time. The crouch policy keeps the robot balanced.

Keyframes are (time s, {channel: value}). Channels, all 0 at rest:
  left, right   shoulder angle in degrees, + = arm forward and up
  yaw           head yaw in degrees, + = toward the robot's left
  pitch         head pitch in degrees, + = nose down
  drop          body lowered by this many mm
A channel keeps its last value until it is named again. Between keyframes each channel follows a minimum-jerk curve.
"""

import numpy as np

CHANNELS = ("left", "right", "yaw", "pitch", "drop")
# With the mascot arm shell the arm comes within 5 mm of the head shell from 65-90 deg forward, depending on the head pose.
SHELL_SAFE_ARM = 60.0
# Bare printed arm, right arm, CAD gap to the head: with the head straight it touches the simulator's head box from 100 deg
# (the box is bigger than the rounded shell). Turning the head toward the raised arm helps that arm but swings the box's back
# corner into the other arm. Head turned 8 deg toward the raised arm and tipped 22 deg up leaves 6-7 mm to both arm boxes
# at 110 deg, so the high motions hold that head pose while the arm is up.
BARE_ARM = 110.0
HIGH_HEAD = {"yaw": -8, "pitch": -22}
MAX_DROP_RATE = 90.0  # mm/s peak; the crouch policy was trained up to 70, so faster parts rely on the simulation test
MAX_ARM_RATE = 344.0  # deg/s = 6 rad/s, the shoulder speed limit used for walking
MAX_HEAD_RATE = 230.0  # deg/s = 4 rad/s

MOTIONS = {
    # Right arm up, four waves, head turned and cocked toward the raised arm, small dip at the start.
    "wave": [
        (0.0, {}), (0.35, {"drop": 8, "pitch": 5, "right": -10}), (0.9, {"drop": 0, "right": 58, "yaw": -14, "pitch": -10}),
        (1.2, {"right": 28}), (1.5, {"right": 58, "pitch": -4}), (1.8, {"right": 28}), (2.1, {"right": 58, "pitch": -10}),
        (2.4, {"right": 28}), (2.7, {"right": 58, "pitch": -4}), (3.0, {"right": 28}), (3.3, {"right": 58, "pitch": -10}),
        (3.9, {"right": 0, "yaw": 0, "pitch": 12}), (4.3, {"pitch": 0}),
    ],
    # Dip, snap the arm up and the chin high, hold, nod, snap down.
    "salute": [
        (0.0, {}), (0.4, {"drop": 12, "pitch": 8}), (0.8, {"drop": 0, "right": 60, "pitch": -14, "yaw": -8}),
        (2.1, {}), (2.35, {"pitch": 4}), (2.6, {"pitch": -14}), (2.9, {}), (3.3, {"right": 0, "pitch": 0, "yaw": 0}),
    ],
    # Korean-style greeting bow: arms swept back, body sinks and leans, head goes down, hold, rise.
    "bow": [
        (0.0, {}), (0.9, {"drop": 35, "left": -30, "right": -30, "pitch": 22}), (1.7, {}),
        (2.7, {"drop": 0, "left": 0, "right": 0, "pitch": -6}), (3.1, {"pitch": 0}),
    ],
    # Excited bouncing with alternating arms, head bobbing left and right.
    "happy_bounce": [
        (0.0, {}), (0.4, {"drop": 18, "left": 10, "right": 10, "pitch": 6}),
        (0.8, {"drop": 0, "left": 55, "right": -15, "yaw": 14, "pitch": -8}),
        (1.2, {"drop": 18, "left": 20, "right": 20, "yaw": 0, "pitch": 6}),
        (1.6, {"drop": 0, "left": -15, "right": 55, "yaw": -14, "pitch": -8}),
        (2.0, {"drop": 18, "left": 20, "right": 20, "yaw": 0, "pitch": 6}),
        (2.4, {"drop": 0, "left": 55, "right": -15, "yaw": 14, "pitch": -8}),
        (2.8, {"drop": 18, "left": 20, "right": 20, "yaw": 0, "pitch": 6}),
        (3.2, {"drop": 0, "left": 58, "right": 58, "pitch": -14}), (3.8, {}), (4.4, {"left": 0, "right": 0, "pitch": 0}),
    ],
    # Shy: sink down with both arms in front and the head hidden, peek left, peek right, then pop up with arms raised.
    "peekaboo": [
        (0.0, {}), (1.1, {"drop": 48, "left": 58, "right": 58, "pitch": 22}), (1.9, {}),
        (2.3, {"yaw": 28, "pitch": 4}), (2.8, {}), (3.3, {"yaw": -28}), (3.8, {}), (4.1, {"yaw": 0, "pitch": 18}), (4.4, {}),
        (5.5, {"drop": 0, "left": 60, "right": 60, "pitch": -16}), (6.1, {}), (6.7, {"left": 0, "right": 0, "pitch": 0}),
    ],
    # Curious puppy look: lower a little, look one way, lean the other way, small double nod.
    "curious": [
        (0.0, {}), (0.6, {"drop": 20, "yaw": 25, "pitch": 10, "left": 20}), (1.3, {}),
        (1.9, {"yaw": -25, "pitch": -8, "left": 0, "right": 20}), (2.6, {}), (3.0, {"yaw": 0, "pitch": 10, "right": 0}),
        (3.25, {"pitch": -4}), (3.5, {"pitch": 10}), (4.1, {"pitch": 0, "drop": 0}),
    ],
    # Bare printed arm only: the hand comes up beside the head, head turned toward it and chin up; nod after the arm is down.
    "salute_high": [
        (0.0, {}), (0.4, {"drop": 12, "pitch": 8}), (0.75, {"drop": 0, **HIGH_HEAD}), (1.45, {"right": BARE_ARM}),
        (2.7, {}), (3.4, {"right": 0}), (3.7, {"yaw": 0, "pitch": 10}), (4.0, {"pitch": -6}), (4.3, {"pitch": 0}),
    ],
    # Bare printed arm only: wave with the hand above the shoulder.
    "wave_high": [
        (0.0, {}), (0.35, {"drop": 8, "pitch": 5, "right": -10}), (0.8, {"drop": 0, **HIGH_HEAD, "right": 40}), (1.25, {"right": BARE_ARM}),
        (1.55, {"right": 70}), (1.85, {"right": BARE_ARM}), (2.15, {"right": 70}), (2.45, {"right": BARE_ARM}), (2.75, {"right": 70}),
        (3.05, {"right": BARE_ARM}), (3.35, {"right": 70}), (3.65, {"right": BARE_ARM}), (4.3, {"right": 0}),
        (4.7, {"yaw": 0, "pitch": 12}), (5.1, {"pitch": 0}),
    ],
    # Yes: three nods, chin tipping a little higher each time back up, a small happy dip at the end.
    "nod_yes": [
        (0.0, {}), (0.3, {"pitch": 16}), (0.6, {"pitch": -4}), (0.9, {"pitch": 16}), (1.2, {"pitch": -6}),
        (1.5, {"pitch": 16}), (1.85, {"pitch": -8, "drop": 10}), (2.3, {"pitch": 0, "drop": 0}),
    ],
    # No: head shakes left and right, chin slightly down, arms a little forward.
    "shake_no": [
        (0.0, {}), (0.4, {"pitch": 6, "left": 12, "right": 12, "yaw": 25}), (0.85, {"yaw": -25}), (1.3, {"yaw": 25}),
        (1.75, {"yaw": -25}), (2.2, {"yaw": 0}), (2.7, {"pitch": 0, "left": 0, "right": 0}),
    ],
    # Looking around the room: far left, far right, back to the front, then up at a standing person's face. Turning back
    # and tipping up are done one after the other: together they swing the simulator's head box into the left arm.
    "look_around": [
        (0.0, {}), (0.8, {"yaw": 50, "pitch": -5}), (1.6, {}), (2.6, {"yaw": -50}), (3.4, {}), (4.1, {"yaw": 0}),
        (4.7, {"pitch": -25}), (5.5, {}), (6.1, {"pitch": 0}),
    ],
}
NEEDS_BARE_ARM = ("salute_high", "wave_high")


def duration(name):
    return MOTIONS[name][-1][0]


def _knots(name):
    times, rows, last = [], [], dict.fromkeys(CHANNELS, 0.0)
    for t, change in MOTIONS[name]:
        unknown = set(change) - set(CHANNELS)
        if unknown:
            raise ValueError(f"{name}: unknown channels {sorted(unknown)}")
        last = {**last, **change}
        times.append(t)
        rows.append([last[c] for c in CHANNELS])
    return np.array(times, dtype=float), np.array(rows, dtype=float)


def pose(name, t):
    """{channel: value} at time t; rest before the start and the last keyframe after the end."""
    times, rows = _knots(name)
    t = float(np.clip(t, times[0], times[-1]))
    i = int(np.clip(np.searchsorted(times, t, side="right") - 1, 0, len(times) - 2))
    s = (t - times[i]) / (times[i + 1] - times[i])
    s = 10 * s**3 - 15 * s**4 + 6 * s**5
    return dict(zip(CHANNELS, rows[i] + (rows[i + 1] - rows[i]) * s))
