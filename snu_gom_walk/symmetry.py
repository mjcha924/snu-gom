"""Left-right mirror of the walking observations and actions (RSL-RL symmetry hook).

The robot walks with a half-cycle clock offset between the feet, so mirroring the robot (y -> -y) swaps the left and right
joints, flips sideways quantities and moves the gait clock by half a period (sin and cos change sign).
"""

import xml.etree.ElementTree as ET

import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .model import ALL_JOINTS, LEG_JOINTS, URDF


def joint_axes():
    """World axis of every joint at the zero pose."""
    root = ET.parse(URDF).getroot()
    children, kids = {}, set()
    for joint in root.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
        kids.add(joint.find("child").get("link"))
    base = next(l.get("name") for l in root.findall("link") if l.get("name") not in kids)
    axes = {}

    def walk(link, rot):
        for joint in children.get(link, []):
            origin = joint.find("origin")
            rpy = [0.0] * 3 if origin is None else [float(v) for v in origin.get("rpy", "0 0 0").split()]
            here = rot @ Rotation.from_euler("xyz", rpy).as_matrix()
            axis = joint.find("axis")
            if axis is not None:
                axes[joint.get("name")] = here @ np.array([float(v) for v in axis.get("xyz").split()])
            walk(joint.find("child").get("link"), here)

    walk(base, np.eye(3))
    return axes


def mirror_table(joints):
    """(source index, sign) for each joint: mirrored[i] = sign[i] * original[source[i]]."""
    axes = joint_axes()
    source, sign = [], []
    for name in joints:
        other = name.replace("left_", "right_") if name.startswith("left_") else name.replace("right_", "left_")
        a = axes[other] * np.array([-1.0, 1.0, -1.0])  # an axial vector mirrored about the xz plane
        dot = float(a @ axes[name])
        if abs(dot) < 0.9:
            raise ValueError(f"{name}: no clean mirror of {other} (dot {dot:.3f})")
        source.append(joints.index(other))
        sign.append(1.0 if dot > 0 else -1.0)
    return source, sign


def _vector_layout(tail):
    """Index and sign for a full observation: ang vel 3, gravity 3, commands 3, joint pos 12, joint vel 12, actions 10, clock 2."""
    all_source, all_sign = mirror_table(ALL_JOINTS)
    leg_source, leg_sign = mirror_table(LEG_JOINTS)
    index, sign = [], []

    def add(values, flips):
        start = len(index)
        index.extend(start + v for v in values)
        sign.extend(flips)

    add(range(3), [-1, 1, -1])      # angular velocity (axial)
    add(range(3), [1, -1, 1])       # gravity
    add(range(3), [1, -1, -1])      # forward, sideways, yaw command
    add(all_source, all_sign)       # joint pos
    add(all_source, all_sign)       # joint vel
    add(leg_source, leg_sign)       # previous actions
    add(range(2), [-1, -1])         # clock
    if tail:  # critic: base lin vel 3, height 1, contacts 2, sole heights 2, leg torque 10
        add(range(3), [1, -1, 1])
        add([0], [1])
        add([1, 0], [1, 1])
        add([1, 0], [1, 1])
        add(leg_source, leg_sign)
    return index, sign


_cache = {}


def _apply(x, index, sign):
    return x[..., index] * torch.tensor(sign, device=x.device, dtype=x.dtype)


def mirror(env=None, obs=None, actions=None):
    """RSL-RL symmetry function: returns [original, mirrored] batches."""
    if not _cache:
        _cache["policy"], _cache["critic"] = _vector_layout(False), _vector_layout(True)
        _cache["action"] = mirror_table(LEG_JOINTS)
    new_obs = new_actions = None
    if obs is not None:
        flipped = obs.clone()
        for key in ("policy", "critic"):
            if key in obs.keys():
                flipped[key] = _apply(obs[key], *_cache[key])
        new_obs = torch.cat([obs, flipped], dim=0)
    if actions is not None:
        new_actions = torch.cat([actions, _apply(actions, *_cache["action"])], dim=0)
    return new_obs, new_actions
