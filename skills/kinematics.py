"""Fast forward kinematics from a URDF (numpy only): link frames, joint frames, link masses and centres."""

import math
import xml.etree.ElementTree as ET

import numpy as np

from snu_gom_walk.model import origin_matrix


def rodrigues(axis, angle):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


class Robot:
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        self.joints = []
        known = {"base_reference"}
        pending = list(root.findall("joint"))
        while pending:  # topological order
            for joint in pending[:]:
                if joint.find("parent").get("link") in known:
                    axis = joint.find("axis")
                    vector = np.fromstring(axis.get("xyz"), sep=" ") if axis is not None else np.zeros(3)
                    limit = joint.find("limit")
                    self.joints.append(dict(
                        name=joint.get("name"), parent=joint.find("parent").get("link"),
                        child=joint.find("child").get("link"), origin=origin_matrix(joint),
                        axis=vector / (np.linalg.norm(vector) or 1.0), revolute=joint.get("type") == "revolute",
                        lower=float(limit.get("lower")) if limit is not None else 0.0,
                        upper=float(limit.get("upper")) if limit is not None else 0.0))
                    known.add(joint.find("child").get("link"))
                    pending.remove(joint)
        self.mass = {}
        self.com = {}
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is not None:
                self.mass[link.get("name")] = float(inertial.find("mass").get("value"))
                self.com[link.get("name")] = origin_matrix(inertial)[:3, 3]
        self.total = sum(self.mass.values())
        self.limits = {j["name"]: (j["lower"], j["upper"]) for j in self.joints if j["revolute"]}

    def frames(self, q, base=np.eye(4)):
        frames = {"base_reference": base}
        for j in self.joints:
            motion = np.eye(4)
            if j["revolute"]:
                motion[:3, :3] = rodrigues(j["axis"], q.get(j["name"], 0.0))
            frames[j["child"]] = frames[j["parent"]] @ j["origin"] @ motion
        return frames

    def joint_frame(self, frames, name):
        j = next(j for j in self.joints if j["name"] == name)
        frame = frames[j["parent"]] @ j["origin"]
        return frame[:3, 3], frame[:3, :3] @ j["axis"], j["child"]

    def subtree(self, link):
        out = [link]
        for j in self.joints:
            if j["parent"] in out:
                out.append(j["child"])
        return out


def pitch_y(angle):
    m = np.eye(4)
    m[:3, :3] = rodrigues(np.array([0.0, 1.0, 0.0]), angle)
    return m
