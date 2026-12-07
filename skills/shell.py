"""Sim-only mascot shell collision for floor skills (sitting, getting up, falling).

The shell CAD is private and not in this repository: pass the folder holding mascot_parts.npz (body, belly
and arm shells, vertices in their robot link frames) and head_only.npz (head shell), for example with
SNU_GOM_SHELL=/path/to/mascot. Each part becomes one convex hull (at most 60 vertices) on its link. The
head and arm boxes of the URDF are replaced by their shell hulls. Shell mass is not added (unknown).

The full torso hull overlaps the legs and the turned head over their joint ranges (--check: keeping the
legs clear would need the hull cut to 71-146 mm above the torso origin, dropping the whole belly and
bottom). The real shell is meant to be soft where the joints move, so the floor skills keep the full
hulls and switch off collision between the torso and the legs and head instead (shell_filter_pairs).

    python -m skills.shell --check      # where the uncut torso hull meets the legs, head and arms
"""

import argparse
import itertools
import json
import os
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

TORSO_LINK = "base_link"  # base_reference joins base_link with an identity fixed joint
PART_LINKS = {"body": TORSO_LINK, "belly": TORSO_LINK, "arm_l": "left_arm_link", "arm_r": "right_arm_link",
              "head_shell": "head_link"}
CLEARANCE = 0.003  # m, minimum gap kept between a shell hull and the robot's own non-adjacent parts
DEFAULT_CUT = None  # optional (low, high) height band (m) for the torso hulls; None keeps them whole


def shell_dir():
    path = os.environ.get("SNU_GOM_SHELL")
    if not path:
        raise ValueError("Set SNU_GOM_SHELL to the folder with mascot_parts.npz and head_only.npz (private shell CAD)")
    return Path(path)


def load_parts(folder):
    parts = {}
    for name in ("mascot_parts.npz", "head_only.npz"):
        data = np.load(Path(folder) / name, allow_pickle=True)
        for part in data["names"]:
            part = str(part)
            if part in PART_LINKS:
                parts[part] = np.asarray(data[f"{part}__v"], dtype=float)
    missing = set(PART_LINKS) - set(parts)
    if missing:
        raise ValueError(f"Shell parts missing: {sorted(missing)}")
    return parts


MAX_VERTICES = 60  # PhysX cooks convex hulls with at most 64 vertices


def _farthest_points(points, count):
    chosen = [int(np.argmax(np.linalg.norm(points - points.mean(axis=0), axis=1)))]
    distance = np.linalg.norm(points - points[chosen[0]], axis=1)
    while len(chosen) < count:
        chosen.append(int(np.argmax(distance)))
        distance = np.minimum(distance, np.linalg.norm(points - points[chosen[-1]], axis=1))
    return points[chosen]


def hull_points(points, cut=None):
    """Convex hull vertices (at most MAX_VERTICES, spread by farthest-point sampling, so the hull is what
    PhysX will use); with cut=(low, high), the hull limited to that height band (approximate: vertices
    outside the band are pressed onto its planes before re-hulling)."""
    vertices = points[ConvexHull(points).vertices]
    if cut is not None:
        low, high = cut
        keep = vertices.copy()
        keep[:, 2] = keep[:, 2].clip(low, high)
        vertices = keep[ConvexHull(keep).vertices]
    if len(vertices) > MAX_VERTICES:
        vertices = _farthest_points(vertices, MAX_VERTICES)
        vertices = vertices[ConvexHull(vertices).vertices]
    return vertices


def write_hull_stl(path, vertices):
    hull = ConvexHull(vertices)
    centre = vertices.mean(axis=0)
    out = bytearray(b"shell hull".ljust(80, b" ") + struct.pack("<I", len(hull.simplices)))
    for face in hull.simplices:
        a, b, c = vertices[face]
        normal = np.cross(b - a, c - a)
        if np.dot(normal, a - centre) < 0:
            b, c = c, b
            normal = -normal
        normal /= np.linalg.norm(normal) or 1.0
        out += struct.pack("<12fH", *normal, *a, *b, *c, 0)
    Path(path).write_bytes(bytes(out))


def build_hulls(folder, cut=DEFAULT_CUT):
    parts = load_parts(folder)
    return {name: hull_points(points, cut if PART_LINKS[name] == TORSO_LINK else None) for name, points in parts.items()}


def shell_urdf(source_urdf, out_dir, folder=None, cut=DEFAULT_CUT):
    """Copy source_urdf (mesh paths absolute) with the shell hulls added; returns the new path."""
    folder = folder or shell_dir()
    hulls = build_hulls(folder, cut)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(source_urdf)
    links = {link.get("name"): link for link in tree.getroot().findall("link")}
    for link in ("head_link", "left_arm_link", "right_arm_link"):  # boxes replaced by the shell hulls
        for collision in links[link].findall("collision"):
            if collision.find("geometry/box") is not None:
                links[link].remove(collision)
    for name, vertices in hulls.items():
        path = out_dir / f"shell_{name}.stl"
        write_hull_stl(path, vertices)
        collision = ET.SubElement(links[PART_LINKS[name]], "collision", {"name": f"shell_{name}_collision"})
        ET.SubElement(collision, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(ET.SubElement(collision, "geometry"), "mesh", {"filename": str(path)})
    for mesh in tree.getroot().iter("mesh"):
        filename = Path(mesh.get("filename"))
        if not filename.is_absolute():
            mesh.set("filename", str((Path(source_urdf).parent / filename).resolve()))
    tag = f"_shell{cut[0] * 1000:+.0f}{cut[1] * 1000:+.0f}" if cut else "_shell"
    out = out_dir / (Path(source_urdf).stem + tag + ".urdf")
    text = ET.tostring(tree.getroot(), encoding="unicode")
    if not out.exists() or out.read_text() != text:
        out.write_text(text)
    return out


FILTERED_WITH_TORSO = [f"{side}_{part}" for side in ("left", "right")
                       for part in ("hip_roll_link", "thigh_link", "shank_link", "foot_link")] + ["head_link"]


def shell_filter_pairs(stage, robot_path):
    """Switch off collision between the torso and the legs and head under robot_path (call before cloning)."""
    from pxr import Usd, UsdPhysics

    bodies = {prim.GetName(): prim for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path))
              if prim.HasAPI(UsdPhysics.RigidBodyAPI)}
    torso = bodies.get("base_link") or bodies.get("base_reference")
    missing = [name for name in FILTERED_WITH_TORSO if name not in bodies]
    if torso is None or missing:
        raise ValueError(f"Cannot filter shell pairs: torso {torso}, missing {missing}, bodies {sorted(bodies)}")
    UsdPhysics.FilteredPairsAPI.Apply(torso).CreateFilteredPairsRel().SetTargets(
        [bodies[name].GetPath() for name in FILTERED_WITH_TORSO])
    return torso.GetName()


# ---- overlap check: shell hulls against the robot's own non-adjacent collision shapes over the joint ranges


def _box_surface(size, step=0.004):
    half = np.asarray(size) / 2
    axes = [np.linspace(-h, h, max(2, int(2 * h / step) + 1)) for h in half]
    points = []
    for axis in range(3):
        for sign in (-1, 1):
            grids = [axes[i] if i != axis else np.array([sign * half[axis]]) for i in range(3)]
            points.append(np.array(list(itertools.product(*grids))))
    return np.vstack(points)


def _collision_points(urdf):
    from skills.stl import read_stl_vertices
    from snu_gom_walk.model import origin_matrix

    root = ET.parse(urdf).getroot()
    out = {}
    for link in root.findall("link"):
        points = []
        for collision in link.findall("collision"):
            if (collision.get("name") or "").startswith("shell_"):
                continue
            geometry = collision.find("geometry")[0]
            transform = origin_matrix(collision)
            if geometry.tag == "box":
                local = _box_surface(np.fromstring(geometry.get("size"), sep=" "))
            elif geometry.tag == "mesh":
                path = Path(geometry.get("filename"))
                path = path if path.is_absolute() else (Path(urdf).parent / path).resolve()
                local = read_stl_vertices(path)
            else:
                continue
            points.append(local @ transform[:3, :3].T + transform[:3, 3])
        if points:
            out[link.get("name")] = np.vstack(points)
    return out


def _depth(hull_eq, points):
    """Largest penetration (m) of points into the hull given by its facet equations; <= 0 means outside."""
    signed = points @ hull_eq[:, :3].T + hull_eq[:, 3]
    return float((-signed.max(axis=1)).max())


def check(folder, urdf):
    """Find the torso hull cut: the highest leg point and the lowest head point that would sit inside
    the uncut torso hulls (plus CLEARANCE) over the joint ranges; also report arm-shell overlaps."""
    from skills.kinematics import Robot

    robot = Robot(urdf)
    others = {k: v[:: max(1, len(v) // 400)] for k, v in _collision_points(urdf).items()}
    deg = np.radians
    parts = load_parts(folder)
    uncut = {n: ConvexHull(hull_points(p)).equations for n, p in parts.items()}

    def inside(eq, points):
        return (points @ eq[:, :3].T + eq[:, 3]).max(axis=1) > -CLEARANCE

    def local_points(frames, own, links):
        inverse = np.linalg.inv(frames[own])
        world = np.vstack([others[l] @ frames[l][:3, :3].T + frames[l][:3, 3] for l in links if l in others])
        return world @ inverse[:3, :3].T + inverse[:3, 3]

    legs = [f"{s}_{n}" for s in ("left", "right") for n in ("hip_roll_link", "thigh_link", "shank_link", "foot_link")]
    leg_top = -1.0
    leg_pose = None
    for hip, knee, roll, yaw, ankle in itertools.product(np.arange(-25, 101, 10), np.arange(0, 116, 10), (-20, 0, 20),
                                                          (-30, 0, 30), (-45, 0, 45)):
        q = {}
        for side, sign in (("left", 1), ("right", -1)):
            q.update({f"{side}_hip_pitch_joint": deg(hip), f"{side}_knee_pitch_joint": sign * deg(knee),
                      f"{side}_hip_roll_joint": deg(roll), f"{side}_hip_yaw_joint": deg(yaw),
                      f"{side}_ankle_pitch_joint": deg(ankle)})
        points = local_points(robot.frames(q), TORSO_LINK, legs)
        hit = inside(uncut["body"], points) | inside(uncut["belly"], points)
        if hit.any() and points[hit, 2].max() > leg_top:
            leg_top, leg_pose = points[hit, 2].max(), (hip, knee, roll, yaw, ankle)
    head_bottom = 1.0
    head_pose = None
    for yaw, pitch in itertools.product(np.arange(-88, 92, 8), np.arange(-31, 30, 4)):
        frames = robot.frames({"neck_yaw_joint": deg(yaw), "neck_pitch_joint": deg(pitch)})
        points = local_points(frames, TORSO_LINK, ["head_link"])
        inverse = np.linalg.inv(frames[TORSO_LINK]) @ frames["head_link"]
        shell = parts["head_shell"][:: max(1, len(parts["head_shell"]) // 600)] @ inverse[:3, :3].T + inverse[:3, 3]
        points = np.vstack([points, shell])
        hit = inside(uncut["body"], points) | inside(uncut["belly"], points)
        if hit.any() and points[hit, 2].min() < head_bottom:
            head_bottom, head_pose = points[hit, 2].min(), (yaw, pitch)
    arm_depth = {}
    for arm, hip, knee in itertools.product(np.arange(-60, 61, 10), np.arange(-25, 101, 10), np.arange(0, 116, 10)):
        q = {"left_shoulder_joint": deg(arm), "right_shoulder_joint": deg(arm)}
        for side, sign in (("left", 1), ("right", -1)):
            q.update({f"{side}_hip_pitch_joint": deg(hip), f"{side}_knee_pitch_joint": sign * deg(knee)})
        frames = robot.frames(q)
        for part in ("arm_l", "arm_r"):
            points = local_points(frames, PART_LINKS[part], legs)
            depth = float((-(points @ uncut[part][:, :3].T + uncut[part][:, 3]).max(axis=1)).max())
            if depth > arm_depth.get(part, (-1,))[0]:
                arm_depth[part] = (round(depth * 1000, 1), (arm, hip, knee))
    result = {
        "cut_low_mm": round((leg_top + CLEARANCE) * 1000, 1), "leg_pose_deg (hip, knee, roll, yaw, ankle)": leg_pose,
        "cut_high_mm": round((head_bottom - CLEARANCE) * 1000, 1), "head_pose_deg (yaw, pitch)": head_pose,
        "arm_shell_vs_legs_depth_mm (arm, hip, knee)": arm_depth,
        "torso_shell_z_range_mm": [round(min(parts[p][:, 2].min() for p in ("body", "belly")) * 1000),
                                   round(max(parts[p][:, 2].max() for p in ("body", "belly")) * 1000)],
    }
    print(json.dumps(result, default=float), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--urdf", type=Path, help="paw URDF made by snu_gom_walk.env.mesh_paw_urdf (needs Isaac Lab to make)")
    args = parser.parse_args()
    os.environ.setdefault("SNU_GOM_MODEL", "v2_direct_paw")
    paw = args.urdf or ROOT / "assets/generated/urdf/snu_gom_v2_direct_paw_relative_meshpaw.urdf"
    if args.check:
        check(shell_dir(), paw)
    else:
        print(shell_urdf(paw, ROOT / "assets/generated/shell"))


if __name__ == "__main__":
    main()
