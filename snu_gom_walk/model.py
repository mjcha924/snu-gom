"""Read the supplied URDF without changing its kinematic or inertial data."""

import hashlib
import itertools
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
# v2 (default): arms + 6 mm longer hip roll links, see snu_gom_description/docs/v2/V2_CHANGES.md.
# v1: the model used by every checkpoint up to November 2026. Select with SNU_GOM_MODEL=v1.
MODELS = {
    "v1": dict(urdf="snu_gom_description/urdf/snu_gom_preview_relative.urdf", config="snu_gom_description/config"),
    "v2": dict(urdf="snu_gom_description/urdf/snu_gom_v2_relative.urdf", config="snu_gom_description/config/v2"),
    # v2_direct (2026-11-30 design package): same joints/motors as v2; printed torso frame with the boards
    # mounted directly, 3S 1800 mAh battery, belly mechanism fixed at 0 mm (mass merged into base_link), cute paw
    # (sole pad + rim hull) instead of the v2 paw shell. 1.245 kg. See snu_gom_description/docs/v2_direct/.
    "v2_direct": dict(urdf="snu_gom_description/urdf/snu_gom_v2_direct_relative.urdf",
                      config="snu_gom_description/config/v2_direct"),
    # v2_direct_rom (2026-12-02): v2_direct with pitch joint limits from CAD clearance instead of the preview
    # placeholders. Geometry, masses and motors are identical. See snu_gom_description/docs/v2_direct_rom/CHANGES.md.
    "v2_direct_rom": dict(urdf="snu_gom_description/urdf/snu_gom_v2_direct_rom_relative.urdf",
                          config="snu_gom_description/config/v2_direct_rom"),
    # v2_direct_paw (experiment): v2_direct_rom with the v2 paw shell underside as the foot contact shape instead of the
    # flat sole pad box + rim hull of the direct-mount package. Masses unchanged.
    "v2_direct_paw": dict(urdf="snu_gom_description/urdf/snu_gom_v2_direct_paw_relative.urdf",
                          config="snu_gom_description/config/v2_direct_paw"),
}
MODEL_VERSION = os.environ.get("SNU_GOM_MODEL", "v2")
if MODEL_VERSION not in MODELS:
    raise ValueError(f"SNU_GOM_MODEL must be one of {sorted(MODELS)}, not {MODEL_VERSION!r}")
URDF = ROOT / MODELS[MODEL_VERSION]["urdf"]
CONFIG_DIR = ROOT / MODELS[MODEL_VERSION]["config"]
LEG_JOINTS = [
    f"{side}_{joint}_joint"
    for side in ["left", "right"]
    for joint in ["hip_yaw", "hip_roll", "hip_pitch", "knee_pitch", "ankle_pitch"]
]
# Observed joints (policy interface): unchanged between v1 and v2.
ALL_JOINTS = LEG_JOINTS + ["neck_yaw_joint", "neck_pitch_joint"]
# v2 shoulders: held at their neutral target like the neck; not actions, not observed.
ARM_JOINTS = ["left_shoulder_joint", "right_shoulder_joint"] if MODEL_VERSION.startswith("v2") else []
FOOT_LINKS = ["left_foot_link", "right_foot_link"]


def _joints_with_motor(motor):
    import csv

    with open(CONFIG_DIR / "joint_parameters.csv", newline="", encoding="utf-8") as handle:
        return [row["joint"] for row in csv.DictReader(handle) if row["motor_model"] == motor and row["joint"] in LEG_JOINTS]


# Leg joints whose servo is listed as XC330-M288-T (hip pitch and knee); used by train.py --xc330-effort.
XC330_JOINTS = _joints_with_motor("XC330-M288-T")


def origin_matrix(element):
    matrix = np.eye(4)
    origin = element.find("origin")
    if origin is not None:
        matrix[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        matrix[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        ).as_matrix()
    return matrix


def forward_kinematics(positions):
    robot = ET.parse(URDF).getroot()
    frames = {"base_reference": np.eye(4)}
    pending = list(robot.findall("joint"))
    while pending:
        progressed = False
        for joint in pending[:]:
            parent = joint.find("parent").get("link")
            if parent not in frames:
                continue
            motion = np.eye(4)
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                axis /= np.linalg.norm(axis)
                motion[:3, :3] = Rotation.from_rotvec(axis * positions.get(joint.get("name"), 0.0)).as_matrix()
            frames[joint.find("child").get("link")] = frames[parent] @ origin_matrix(joint) @ motion
            pending.remove(joint)
            progressed = True
        if not progressed:
            raise ValueError("URDF joint tree is disconnected or cyclic")
    return frames


def stance_configuration(knee_angle, model):
    positions = {name: 0.0 for name in ALL_JOINTS + ARM_JOINTS}
    for side, knee_sign in [("left", 1), ("right", -1)]:
        positions[f"{side}_hip_pitch_joint"] = knee_angle / 2
        positions[f"{side}_knee_pitch_joint"] = knee_sign * knee_angle
        positions[f"{side}_ankle_pitch_joint"] = -knee_angle / 2
    frames = forward_kinematics(positions)
    feet = {
        name: np.array(model["foot_corners"][name]) @ frames[name][:3, :3].T + frames[name][:3, 3]
        for name in FOOT_LINKS
    }
    height = -min(corners[:, 2].min() for corners in feet.values())
    centers = {name: corners.mean(axis=0).tolist() for name, corners in feet.items()}
    return positions, float(height), centers


def audit_model():
    robot = ET.parse(URDF).getroot()
    frames = {"base_reference": np.eye(4)}
    pending = list(robot.findall("joint"))
    joints = {}
    while pending:
        progressed = False
        for joint in pending[:]:
            parent = joint.find("parent").get("link")
            if parent not in frames:
                continue
            child = joint.find("child").get("link")
            frames[child] = frames[parent] @ origin_matrix(joint)
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                limits = {key: float(value) for key, value in joint.find("limit").attrib.items()}
                joints[joint.get("name")] = {
                    **limits,
                    "axis_at_neutral": (frames[child][:3, :3] @ axis).tolist(),
                }
            pending.remove(joint)
            progressed = True
        if not progressed:
            raise ValueError("URDF joint tree is disconnected or cyclic")
    masses = {}
    inertias = {}
    foot_corners = {}
    hashes = {str(URDF.relative_to(ROOT)): hashlib.sha256(URDF.read_bytes()).hexdigest()}
    for link in robot.findall("link"):
        name = link.get("name")
        inertial = link.find("inertial")
        if inertial is not None:
            masses[name] = float(inertial.find("mass").get("value"))
            values = {key: float(value) for key, value in inertial.find("inertia").attrib.items()}
            matrix = np.array([
                [values["ixx"], values["ixy"], values["ixz"]],
                [values["ixy"], values["iyy"], values["iyz"]],
                [values["ixz"], values["iyz"], values["izz"]],
            ])
            moments = np.linalg.eigvalsh(matrix)
            if masses[name] <= 0 or moments.min() <= 0 or moments[-1] > moments[:2].sum() + 1e-10:
                raise ValueError(f"Invalid mass/inertia for {name}")
            inertias[name] = {"principal_moments": moments.tolist()}
        for mesh in link.findall("visual/geometry/mesh"):
            path = (URDF.parent / mesh.get("filename")).resolve()
            hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
        if name in FOOT_LINKS:
            collision = link.find("collision")
            half = np.fromstring(collision.find("geometry/box").get("size"), sep=" ") / 2
            corners = np.array(list(itertools.product([-1, 1], repeat=3))) * half
            transform = origin_matrix(collision)
            foot_corners[name] = (corners @ transform[:3, :3].T + transform[:3, 3]).tolist()
    assert set(joints) == set(ALL_JOINTS + ARM_JOINTS)
    for path in sorted(CONFIG_DIR.glob("*.csv")):
        hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    lowest = min(
        (np.array(foot_corners[name]) @ frames[name][:3, :3].T + frames[name][:3, 3])[:, 2].min()
        for name in FOOT_LINKS
    )
    return {
        "mass_kg": sum(masses.values()),
        "body_masses": masses,
        "inertias": inertias,
        "joints": joints,
        "policy_joint_order": LEG_JOINTS,
        "observation_joint_order": ALL_JOINTS,
        "held_arm_joints": ARM_JOINTS,
        "model_version": MODEL_VERSION,
        "foot_corners": foot_corners,
        "initial_height": float(-lowest + 0.003),
        "hashes": hashes,
    }


def arm_forward_signs():
    """For each ARM_JOINTS entry: +1 if a positive shoulder angle moves that arm's
    centre of mass forward (+X), -1 if backward. Read from the URDF, not assumed."""
    robot = ET.parse(URDF).getroot()
    children = {joint.get("name"): joint.find("child").get("link") for joint in robot.findall("joint")}
    centers = {
        link.get("name"): origin_matrix(link.find("inertial"))[:3, 3]
        for link in robot.findall("link") if link.find("inertial") is not None
    }
    signs = []
    for name in ARM_JOINTS:
        link = children[name]
        x = [(frames := forward_kinematics({name: angle}))[link][:3, :3] @ centers[link] + frames[link][:3, 3]
             for angle in (-0.05, 0.05)]
        delta = x[1][0] - x[0][0]
        if abs(delta) < 1e-4:
            raise ValueError(f"{name} does not swing the arm fore-aft")
        signs.append(1.0 if delta > 0 else -1.0)
    return signs
