"""Build a compact convex collision shape for each paw from the paw shell's underside.

The full paw shell (a domed shell around the foot plate) is a poor convex hull: PhysX caps hulls at
64 vertices, so its flat sole gets coarsened. This samples only the underside (flat pad + rounded rim,
up to RIM_HEIGHT above the lowest point) on a coarse grid, adds a flat top at SLAB_HEIGHT, and writes
the hull in the foot link frame. numpy + scipy only.
"""

import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

GRID = 0.004  # m, sample spacing of the underside
RIM_HEIGHT = 0.006  # m, keep underside points up to this far above the lowest point
SLAB_HEIGHT = 0.012  # m, flat top of the collision slab above the lowest point


def read_stl(path):
    data = Path(path).read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    rows = np.frombuffer(data[84:84 + count * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rows["v"].reshape(-1, 3, 3).astype(float)


def write_stl(path, vertices, faces):
    out = bytearray(b"paw sole hull".ljust(80, b" ") + struct.pack("<I", len(faces)))
    for face in faces:
        a, b, c = vertices[face]
        normal = np.cross(b - a, c - a)
        normal /= np.linalg.norm(normal) or 1.0
        out += struct.pack("<12fH", *normal, *a, *b, *c, 0)
    Path(path).write_bytes(bytes(out))


def underside_heightmap(triangles, grid=GRID):
    lo, hi = triangles.reshape(-1, 3).min(0), triangles.reshape(-1, 3).max(0)
    xs = np.arange(lo[0], hi[0] + grid, grid)
    ys = np.arange(lo[1], hi[1] + grid, grid)
    height = np.full((len(xs), len(ys)), np.inf)
    for (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) in triangles:
        ix = np.where((xs >= min(x0, x1, x2)) & (xs <= max(x0, x1, x2)))[0]
        iy = np.where((ys >= min(y0, y1, y2)) & (ys <= max(y0, y1, y2)))[0]
        det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if not len(ix) or not len(iy) or abs(det) < 1e-15:
            continue
        X, Y = np.meshgrid(xs[ix], ys[iy], indexing="ij")
        l0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / det
        l1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / det
        inside = (l0 >= -1e-9) & (l1 >= -1e-9) & (1 - l0 - l1 >= -1e-9)
        z = l0 * z0 + l1 * z1 + (1 - l0 - l1) * z2
        block = height[np.ix_(ix, iy)]
        block[inside] = np.minimum(block[inside], z[inside])
        height[np.ix_(ix, iy)] = block
    return xs, ys, height


def _rocker_points(footprint, lowest, radius, lateral, rows=11):
    """Sparse hull points: a cylinder across `lateral` under the footprint outline, flat top above it."""
    lateral = lateral / np.linalg.norm(lateral)
    forward = np.array([-lateral[1], lateral[0]])
    outline = footprint[ConvexHull(footprint).vertices]
    centre = outline.mean(0)
    u_all = (outline - centre) @ lateral
    points = []
    for u in np.linspace(u_all.min(), u_all.max(), rows):
        ends = []
        for a, b in zip(outline, np.roll(outline, -1, axis=0)):
            ua, ub = (a - centre) @ lateral, (b - centre) @ lateral
            if (ua - u) * (ub - u) <= 0 and ua != ub:
                ends.append(a + (b - a) * (u - ua) / (ub - ua))
        if len(ends) < 2:
            continue
        f = [(e - centre) @ forward for e in ends]
        z = lowest + radius - np.sqrt(radius**2 - min(u * u, 0.998 * radius**2))
        for e in (ends[int(np.argmin(f))], ends[int(np.argmax(f))]):
            points.append([e[0], e[1], z])
    points = np.array(points)
    top_z = max(lowest + SLAB_HEIGHT, points[:, 2].max() + 0.003)
    top = np.column_stack([outline, np.full(len(outline), top_z)])
    return np.vstack([points, top])


def build_paw_hull(mesh_path, origin_xyz, origin_rpy, out_path, rocker_radius=None, lateral=None):
    """Hull in the foot link frame; returns (vertex count, lowest z).

    rocker_radius: curve the sole across `lateral` (unit vector in the foot frame, the robot's sideways
    direction) with this radius, centred on the footprint; the rounded rim is kept where it is higher.
    """
    triangles = read_stl(mesh_path)
    rotation = Rotation.from_euler("xyz", origin_rpy).as_matrix()
    triangles = triangles @ rotation.T + np.asarray(origin_xyz)
    xs, ys, height = underside_heightmap(triangles)
    lowest = height[np.isfinite(height)].min()
    keep = np.isfinite(height) & (height <= lowest + RIM_HEIGHT)
    ix, iy = np.nonzero(keep)
    bottom = np.column_stack([xs[ix], ys[iy], height[keep]])
    if rocker_radius:
        points = _rocker_points(bottom[:, :2], lowest, rocker_radius, np.asarray(lateral, dtype=float)[:2])
    else:
        top = bottom.copy()
        top[:, 2] = lowest + SLAB_HEIGHT
        points = np.vstack([bottom, top])
    hull = ConvexHull(points)
    used = np.unique(hull.simplices)
    remap = {old: new for new, old in enumerate(used)}
    vertices = points[used]
    faces = np.array([[remap[i] for i in simplex] for simplex in hull.simplices])
    centre = vertices.mean(0)
    for face in faces:  # orient outward
        a, b, c = vertices[face]
        if np.dot(np.cross(b - a, c - a), a - centre) < 0:
            face[[1, 2]] = face[[2, 1]]
    write_stl(out_path, vertices, faces)
    return len(vertices), float(lowest)


def _world_rotations(root):
    """Link orientations at the zero pose (URDF joint origins only)."""
    children = {}
    for joint in root.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    child_links = {j.find("child").get("link") for j in root.findall("joint")}
    base = next(l.get("name") for l in root.findall("link") if l.get("name") not in child_links)
    rotations = {}

    def walk(name, rot):
        rotations[name] = rot
        for joint in children.get(name, []):
            origin = joint.find("origin")
            rpy = [0.0, 0.0, 0.0] if origin is None else [float(v) for v in origin.get("rpy", "0 0 0").split()]
            walk(joint.find("child").get("link"), rot @ Rotation.from_euler("xyz", rpy).as_matrix())

    walk(base, np.eye(3))
    return rotations


def paw_hull_files(urdf_path, foot_links, out_dir, rocker_radius=None):
    """Write one hull per foot from the URDF's <side>_paw_shell visual; returns {link: path}."""
    root = ET.parse(urdf_path).getroot()
    rotations = _world_rotations(root)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    result = {}
    for link in root.findall("link"):
        name = link.get("name")
        if name not in foot_links:
            continue
        side = name.split("_")[0]
        visual = next(v for v in link.findall("visual") if v.get("name") == f"{side}_paw_shell")
        origin = visual.find("origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        mesh = (Path(urdf_path).parent / visual.find("geometry/mesh").get("filename")).resolve()
        out = out_dir / f"{side}_paw_sole_hull.stl"
        lateral = rotations[name].T @ np.array([0.0, 1.0, 0.0])  # world sideways axis in the foot frame
        count, lowest = build_paw_hull(mesh, xyz, rpy, out, rocker_radius=rocker_radius, lateral=lateral)
        result[name] = {"path": out, "vertices": count, "lowest_z": lowest}
    return result
