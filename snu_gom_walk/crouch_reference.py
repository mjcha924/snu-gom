"""Balanced crouch path from the URDF: feet flat, torso leaning forward up to 10 deg, centre of mass over a fixed point of the feet."""

import math
import xml.etree.ElementTree as ET

import numpy as np

from .model import ALL_JOINTS, ARM_JOINTS, FOOT_LINKS, LEG_JOINTS, URDF, audit_model, forward_kinematics

MODEL = audit_model()
LIMIT_MARGIN = math.radians(4.0)
MAX_LEAN = math.radians(10.0)  # v2_direct_rom: an upright torso reaches the ankle limit at 28 mm, 10 deg lean at about 50 mm
DEEP_KNEE = math.radians(111.0)  # knee angle at which the full lean is reached


def _link_inertials():
    out = {}
    for link in ET.parse(URDF).getroot().findall("link"):
        inertial = link.find("inertial")
        if inertial is not None:
            origin = inertial.find("origin")
            xyz = [float(v) for v in origin.get("xyz").split()] if origin is not None else [0.0, 0.0, 0.0]
            out[link.get("name")] = (float(inertial.find("mass").get("value")), np.array(xyz + [1.0]))
    return out


def crouch_pose(hip, knee, lean=0.0):
    """Symmetric feet-flat pose; knee > 0 is the normal bend (the right knee joint is mirrored)."""
    positions = {name: 0.0 for name in ALL_JOINTS + ARM_JOINTS}
    for side, sign in (("left", 1), ("right", -1)):
        positions[f"{side}_hip_pitch_joint"] = hip
        positions[f"{side}_knee_pitch_joint"] = sign * knee
        positions[f"{side}_ankle_pitch_joint"] = hip - knee - lean
    return positions


def _balance(positions, inertials, lean=0.0):
    """(base height, centre-of-mass x minus mean sole x, largest sole tilt in metres) for a pose with the torso pitched forward by lean."""
    frames = forward_kinematics(positions)
    c, s = math.cos(lean), math.sin(lean)
    world = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    soles = [(np.array(MODEL["foot_corners"][n]) @ frames[n][:3, :3].T + frames[n][:3, 3]) @ world.T for n in FOOT_LINKS]
    mass = sum(m for m, _ in inertials.values())
    com = world @ (sum(m * (frames[n] @ x)[:3] for n, (m, x) in inertials.items()) / mass)
    tilt = max(float(np.ptp(s[:, 2])) for s in soles)
    return -min(s[:, 2].min() for s in soles), com[0] - np.mean([s[:, 0].mean() for s in soles]), tilt


def within_limits(positions):
    return all(MODEL["joints"][n]["lower"] + LIMIT_MARGIN <= positions[n] <= MODEL["joints"][n]["upper"] - LIMIT_MARGIN
               for n in LEG_JOINTS)


def crouch_table(stance_knee, max_drop=0.06, rows=25):
    """(drops, joint targets in LEG_JOINTS order, torso lean) at evenly spaced drops; stops at the joint limits."""
    inertials = _link_inertials()
    height0, offset0, _ = _balance(crouch_pose(stance_knee / 2, stance_knee), inertials)
    drops, leans = [0.0], [0.0]
    joints = [[crouch_pose(stance_knee / 2, stance_knee)[n] for n in LEG_JOINTS]]
    for knee in np.arange(stance_knee + 0.02, 2.0, 0.02):
        lean = MAX_LEAN * min(1.0, (knee - stance_knee) / (DEEP_KNEE - stance_knee))
        low, high = 0.0, float(knee)  # more hip flexion moves the feet forward, so the offset falls
        for _ in range(40):
            hip = (low + high) / 2
            low, high = (hip, high) if _balance(crouch_pose(hip, knee, lean), inertials, lean)[1] > offset0 else (low, hip)
        pose = crouch_pose(hip, knee, lean)
        height, offset, _ = _balance(pose, inertials, lean)
        if not within_limits(pose) or abs(offset - offset0) > 1e-3 or height0 - height > max_drop:
            break
        if height0 - height > drops[-1]:
            drops.append(height0 - height)
            leans.append(lean)
            joints.append([pose[n] for n in LEG_JOINTS])
    grid = np.linspace(0.0, drops[-1], rows)
    joints = np.array(joints)
    table = np.stack([np.interp(grid, drops, joints[:, k]) for k in range(joints.shape[1])], axis=1)
    return grid, table, np.interp(grid, drops, leans)
