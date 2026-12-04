"""Can the legs lift the robot from a deep squat to standing? A quasi-static check, no training.

For symmetric poses with both paws flat on the floor, this sweeps torso lean, hip pitch and knee bend, picks
the ankle angle that keeps the paws flat, keeps only poses whose centre of mass is over the paws, and
computes each leg joint's holding torque with the weight shared equally between the feet. Torques are
compared with the stall torque at 5 V: XC330-M288-T 0.93 N·m (hip pitch, knee), XL330-M288-T 0.54 N·m
(the BAM profile's kt * V / R; ankle, hip roll, hip yaw).

Quasi-static means slow: rising quickly needs more torque, and contact with the floor other than the paws
(knees, belly, hands) is not modelled. Joint limits are the URDF's (CAD clearance for the pitch joints);
self-collision is not checked beyond those limits.

    SNU_GOM_MODEL=v2_direct_paw python tools/getup_statics.py [--json out.json]
"""

import argparse
import json
import math
import os
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ.setdefault("SNU_GOM_MODEL", "v2_direct_paw")

from snu_gom_walk.model import FOOT_LINKS, URDF, origin_matrix  # noqa: E402
from snu_gom_walk.paw_hull import paw_hull_files, read_stl  # noqa: E402

STALL = {"XC330-M288-T": 0.93, "XL330-M288-T": 0.3706 * 5.0 / 3.452}
G = 9.81
MARGIN = 0.010  # m, centre of mass must be this far inside the paw's front and back edge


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


def sole_points():
    with tempfile.TemporaryDirectory() as tmp:
        hulls = paw_hull_files(URDF, FOOT_LINKS, tmp)
        return {name: np.unique(read_stl(info["path"]).reshape(-1, 3), axis=0) for name, info in hulls.items()}


def motors():
    import csv
    path = Path(URDF).parents[1] / "config" / os.environ["SNU_GOM_MODEL"] / "joint_parameters.csv"
    with open(path, newline="", encoding="utf-8") as handle:
        return {row["joint"]: row["motor_model"] for row in csv.DictReader(handle)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", type=Path)
    parser.add_argument("--step", type=float, default=5.0, help="grid step, degrees")
    args = parser.parse_args()

    robot = Robot(URDF)
    soles = sole_points()
    motor = motors()
    legs = {side: [f"{side}_{n}_joint" for n in ("hip_yaw", "hip_roll", "hip_pitch", "knee_pitch", "ankle_pitch")]
            for side in ("left", "right")}
    knee_sign = {"left": 1.0, "right": -1.0}  # natural bend direction (model.stance_configuration)

    # Signs read from the model: which shoulder / neck direction moves mass forward (+x).
    def forward_sign(joint, link):
        xs = []
        for angle in (-0.05, 0.05):
            f = robot.frames({joint: angle})
            xs.append((f[link] @ np.append(robot.com[link], 1))[0])
        return 1.0 if xs[1] > xs[0] else -1.0
    arm_sign = {s: forward_sign(f"{s}_shoulder_joint", f"{s}_arm_link") for s in ("left", "right")}
    neck_sign = forward_sign("neck_pitch_joint", "head_link")

    foot_reference = {n: robot.frames({})[n][:3, :3] for n in FOOT_LINKS}
    sole_low = {n: soles[n][:, 2].min() for n in FOOT_LINKS}

    def pose(lean, hip, knee, ankle, arms, neck):
        q = {}
        for side in ("left", "right"):
            q[f"{side}_hip_pitch_joint"] = hip
            q[f"{side}_knee_pitch_joint"] = knee_sign[side] * knee
            q[f"{side}_ankle_pitch_joint"] = ankle
            q[f"{side}_shoulder_joint"] = arm_sign[side] * arms
        q["neck_pitch_joint"] = neck_sign * neck
        return q

    def foot_pitch(frames):
        # rotation of the left paw relative to flat, about world y (positive = toes up)
        r = frames["left_foot_link"][:3, :3] @ foot_reference["left_foot_link"].T
        return math.atan2(r[0, 2], r[2, 2])

    def evaluate(lean, hip, knee, arms, neck, wider=None):
        base = pitch_y(lean)
        # solve the ankle so the paws stay flat (pitch is close to linear in the ankle angle)
        a0, a1 = 0.0, 0.2
        p0 = foot_pitch(robot.frames(pose(lean, hip, knee, a0, arms, neck), base))
        p1 = foot_pitch(robot.frames(pose(lean, hip, knee, a1, arms, neck), base))
        if abs(p1 - p0) < 1e-6:
            return None
        ankle = a0 - p0 * (a1 - a0) / (p1 - p0)
        q = pose(lean, hip, knee, ankle, arms, neck)
        frames = robot.frames(q, base)
        if abs(foot_pitch(frames)) > math.radians(1.5):
            return None
        for name, value in q.items():
            low, high = robot.limits[name]
            if wider:
                for key, extra in wider.items():
                    if key in name:
                        low, high = low - extra, high + extra
            if not low - 1e-6 <= value <= high + 1e-6:
                return None
        # put the paws on the floor
        world_soles = {n: soles[n] @ frames[n][:3, :3].T + frames[n][:3, 3] for n in FOOT_LINKS}
        floor = min(s[:, 2].min() for s in world_soles.values())
        com_world = {l: (frames[l] @ np.append(c, 1))[:3] for l, c in robot.com.items()}
        com = sum(robot.mass[l] * com_world[l] for l in robot.mass) / robot.total
        contact = np.vstack([s[s[:, 2] < floor + 0.002] for s in world_soles.values()])
        x_low, x_high = contact[:, 0].min(), contact[:, 0].max()
        if not x_low + MARGIN <= com[0] <= x_high - MARGIN:
            return None
        torques = {}
        for side in ("left", "right"):
            foot = world_soles[f"{side}_foot_link"]
            cop = np.array([com[0], foot[:, 1].mean(), floor])
            ground = np.array([0.0, 0.0, robot.total * G / 2])
            for name in legs[side]:
                point, axis, child = robot.joint_frame(frames, name)
                moment = np.cross(cop - point, ground)
                for link in robot.subtree(child):
                    moment += np.cross(com_world[link] - point, np.array([0.0, 0.0, -robot.mass[link] * G]))
                torques[name] = float(abs(axis @ moment))
        load = {n: t / STALL[motor[n]] for n, t in torques.items()}
        hip_point = robot.joint_frame(frames, "left_hip_pitch_joint")[0]
        return dict(lean=math.degrees(lean), hip=math.degrees(hip), knee=math.degrees(knee),
                    ankle=math.degrees(ankle), hip_height=float(hip_point[2] - floor),
                    base_height=float(frames["base_link"][2, 3] - floor), torque=torques, load=load,
                    worst=max(load, key=load.get), worst_load=max(load.values()))

    step = math.radians(args.step)
    results = {}
    wide = lambda **kw: {k: math.radians(v) for k, v in kw.items()}
    cases = (
        ("arms down, head level", 0.0, 0.0, None),
        ("arms forward 60°, head down 25°", math.radians(60), math.radians(25), None),
        ("arms forward, ankle limit +15°", math.radians(60), math.radians(25), wide(ankle=15)),
        ("arms forward, hip pitch limit +20°", math.radians(60), math.radians(25), wide(hip_pitch=20)),
        ("arms forward, knee limit +20°", math.radians(60), math.radians(25), wide(knee=20)),
        ("arms forward, all three wider", math.radians(60), math.radians(25), wide(ankle=15, hip_pitch=20, knee=20)),
    )
    for label, arms, neck, wider in cases:
        rows = []
        for lean in np.arange(0.0, math.radians(85) + 1e-9, step):
            for hip in np.arange(math.radians(-25), math.radians(120) + 1e-9, step):
                for knee in np.arange(0.0, math.radians(135) + 1e-9, step):
                    row = evaluate(lean, hip, knee, arms, neck, wider)
                    if row:
                        rows.append(row)
        standing = min((r for r in rows if r["lean"] < 1 and r["knee"] < 1), key=lambda r: abs(r["hip"]), default=None)
        # best (lowest worst-joint load) pose in each 10 mm band of hip height
        bands = {}
        for r in rows:
            band = int(r["hip_height"] * 100)
            if band not in bands or r["worst_load"] < bands[band]["worst_load"]:
                bands[band] = r
        results[label] = dict(poses=len(rows), standing=standing, bands=[bands[b] for b in sorted(bands)])

    print(f"model {os.environ['SNU_GOM_MODEL']}, mass {robot.total:.3f} kg, stall N·m: "
          + ", ".join(f"{k} {v:.2f}" for k, v in STALL.items()))
    for label, result in results.items():
        print(f"\n== {label}: {result['poses']} balanced flat-paw poses")
        s = result["standing"]
        if s:
            print(f"standing straight: hip height {s['hip_height'] * 1000:.0f} mm, worst {s['worst']} "
                  f"{s['torque'][s['worst']]:.3f} N·m ({s['worst_load'] * 100:.0f}% of stall)")
        print(" hip height | lean  hip  knee ankle |  hip pitch   knee  ankle  hip roll (% stall) | worst")
        for r in result["bands"]:
            l = r["load"]
            print(f"  {r['hip_height'] * 1000:5.0f} mm  | {r['lean']:4.0f} {r['hip']:4.0f} {r['knee']:5.0f} {r['ankle']:5.0f} |"
                  f" {l['left_hip_pitch_joint'] * 100:7.0f} {l['left_knee_pitch_joint'] * 100:7.0f}"
                  f" {l['left_ankle_pitch_joint'] * 100:6.0f} {l['left_hip_roll_joint'] * 100:7.0f}"
                  f"           | {r['worst_load'] * 100:3.0f}%")
    if args.json:
        args.json.write_text(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
