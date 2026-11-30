"""Generate a balance-planned walking reference for SNU-GOM v2 with Placo (Rhoban, MIT).

Placo plans footsteps, swing-foot paths and a centre-of-mass path that keeps the ZMP inside the
support foot (linear inverted pendulum), then solves whole-body IK for joint angles. Output is a
kinematic reference (no physics here), saved in render_replay's "single" format plus gait metadata.

Separate environment (Placo pins its own Pinocchio; keep it out of the Isaac venv):
  uv venv .venv-placo --python 3.11 && uv pip install --python .venv-placo/bin/python -r requirements-placo.txt
  .venv-placo/bin/python tools/placo_gait.py --out reports/placo/walk_a --dx 0.03 --period 0.5 --steps 12 --velocity-limit 8

Finding (2026-11-30): with both soles flat and no ankle roll, the solved motion sways the CoM 0.4 mm sideways
against 89 mm planned, so the LIPM/ZMP walk is kinematically unreachable on the v2 legs. See
docs/experiments/dynamic-walking-v2.md.
"""

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO = Path(__file__).resolve().parents[1]
URDF = REPO / "snu_gom_description/urdf/snu_gom_v2_relative.urdf"
LEG = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee_pitch", "ankle_pitch")]
OTHER = ["neck_yaw_joint", "neck_pitch_joint", "left_shoulder_joint", "right_shoulder_joint"]


def _T(el):
    o = None if el is None else el.find("origin")
    xyz = [0, 0, 0] if o is None else [float(v) for v in o.get("xyz", "0 0 0").split()]
    rpy = [0, 0, 0] if o is None else [float(v) for v in o.get("rpy", "0 0 0").split()]
    M = np.eye(4)
    M[:3, :3] = R.from_euler("xyz", rpy).as_matrix()
    M[:3, 3] = xyz
    return M


def placo_urdf(out_dir):
    """URDF copy with Placo's frames: trunk (= base_link) and level sole frames left_foot/right_foot."""
    tree = ET.parse(URDF)
    root = tree.getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    children = {}
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)
    world = {}

    def walk(name, M):
        world[name] = M
        for j in children.get(name, []):
            walk(j.find("child").get("link"), M @ _T(j))

    walk("base_reference", np.eye(4))
    sole = {}
    for side in ("left", "right"):
        link = links[f"{side}_foot_link"]
        box = next(c for c in link.findall("collision") if c.get("name") == f"{side}_paw_shell_collision")
        half = np.array([float(v) for v in box.find("geometry/box").get("size").split()]) / 2
        bottom_world = (world[f"{side}_foot_link"] @ _T(box) @ np.array([0, 0, -half[2], 1]))[:3]
        T_world_sole = np.eye(4)
        T_world_sole[:3, 3] = bottom_world  # level, axes aligned with the robot at zero pose
        T_link_sole = np.linalg.inv(world[f"{side}_foot_link"]) @ T_world_sole
        sole[side] = bottom_world
        xyz = " ".join(f"{v:.9g}" for v in T_link_sole[:3, 3])
        rpy = " ".join(f"{v:.9g}" for v in R.from_matrix(T_link_sole[:3, :3]).as_euler("xyz"))
        ET.SubElement(root, "link", {"name": f"{side}_foot"})
        joint = ET.SubElement(root, "joint", {"name": f"{side}_sole_frame", "type": "fixed"})
        ET.SubElement(joint, "parent", {"link": f"{side}_foot_link"})
        ET.SubElement(joint, "child", {"link": f"{side}_foot"})
        ET.SubElement(joint, "origin", {"xyz": xyz, "rpy": rpy})
    ET.SubElement(root, "link", {"name": "trunk"})
    joint = ET.SubElement(root, "joint", {"name": "trunk_frame", "type": "fixed"})
    ET.SubElement(joint, "parent", {"link": "base_link"})
    ET.SubElement(joint, "child", {"link": "trunk"})
    ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    for mesh in root.iter("mesh"):
        mesh.set("filename", str((URDF.parent / mesh.get("filename")).resolve()))
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "robot.urdf"
    path.write_text(ET.tostring(root, encoding="unicode"))
    return path, sole


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--dx", type=float, default=0.03, help="forward step length (m)")
    ap.add_argument("--period", type=float, default=0.5, help="single-support duration per step (s)")
    ap.add_argument("--double-support", type=float, default=0.2, help="double-support ratio")
    ap.add_argument("--foot-height", type=float, default=0.02)
    ap.add_argument("--com-height", type=float, default=0.17, help="planned CoM height above the soles (m)")
    ap.add_argument("--trunk-pitch", type=float, default=0.0)
    ap.add_argument("--spacing", type=float, default=None, help="lateral foot spacing (m); default = model")
    ap.add_argument("--steps", type=int, default=12)
    ap.add_argument("--dt", type=float, default=0.02)
    ap.add_argument("--velocity-limit", type=float, default=None, help="override every joint's speed limit (rad/s); default = URDF")
    args = ap.parse_args()
    import placo

    urdf, sole = placo_urdf(args.out / "placo_robot")
    robot = placo.HumanoidRobot(str(urdf))
    if args.velocity_limit:
        for name in LEG + OTHER:
            robot.set_velocity_limit(name, args.velocity_limit)
    p = placo.HumanoidParameters()
    p.single_support_duration = args.period
    p.single_support_timesteps = 10
    p.double_support_ratio = args.double_support
    p.startend_double_support_ratio = 1.5
    p.planned_timesteps = 48
    p.walk_com_height = args.com_height
    p.walk_foot_height = args.foot_height
    p.walk_trunk_pitch = args.trunk_pitch
    p.walk_foot_rise_ratio = 0.2
    p.foot_length = 0.056  # flat pad of the paw (fore-aft), from the underside height map
    p.foot_width = 0.044
    p.feet_spacing = args.spacing if args.spacing else float(sole["left"][1] - sole["right"][1])
    p.zmp_margin = 0.005
    p.walk_max_dx_forward = 0.08
    p.walk_max_dx_backward = 0.03
    p.walk_max_dy = 0.04
    p.walk_max_dtheta = 0.5

    solver = placo.KinematicsSolver(robot)
    solver.enable_velocity_limits(True)
    solver.enable_joint_limits(True)
    solver.dt = args.dt
    tasks = placo.WalkTasks()
    tasks.initialize_tasks(solver, robot)
    hold = solver.add_joints_task()
    hold.set_joints({name: 0.0 for name in OTHER})
    hold.configure("hold", "soft", 1.0)
    tasks.reach_initial_pose(np.eye(4), p.feet_spacing, p.walk_com_height, p.walk_trunk_pitch)

    walk = placo.WalkPatternGenerator(robot, p)
    planner = placo.FootstepsPlannerRepetitive(p)
    planner.configure(args.dx, 0.0, 0.0, args.steps)
    left = placo.flatten_on_floor(robot.get_T_world_left())
    right = placo.flatten_on_floor(robot.get_T_world_right())
    footsteps = planner.plan(placo.HumanoidRobot_Side.left, left, right)
    supports = placo.FootstepsPlanner.make_supports(footsteps, 0.0, True, p.has_double_support(), True)
    trajectory = walk.plan(supports, robot.com_world(), 0.0)

    names = LEG + OTHER
    rec = {k: [] for k in ["time", "root_pos", "root_quat", "joint_pos", "support", "com", "zmp", "left_foot", "right_foot"]}
    t = 0.0
    while t <= trajectory.t_end:
        tasks.update_tasks_from_trajectory(trajectory, t)
        robot.update_kinematics()
        solver.solve(True)
        if not trajectory.support_is_both(t):
            robot.update_support_side(str(trajectory.support_side(t)))
        robot.ensure_on_floor()
        T = robot.get_T_world_trunk()
        q = R.from_matrix(T[:3, :3]).as_quat()
        rec["time"].append(t)
        rec["root_pos"].append(T[:3, 3])
        rec["root_quat"].append([q[3], q[0], q[1], q[2]])
        rec["joint_pos"].append([robot.get_joint(n) for n in names])
        rec["support"].append("both" if trajectory.support_is_both(t) else str(trajectory.support_side(t)))
        rec["com"].append(robot.com_world())
        rec.setdefault("com_planned", []).append(trajectory.get_p_world_CoM(t))
        rec["zmp"].append(trajectory.get_p_world_ZMP(t, p.dt()) if hasattr(trajectory, "get_p_world_ZMP") else [np.nan] * 2)
        rec["left_foot"].append(robot.get_T_world_left()[:3, 3])
        rec["right_foot"].append(robot.get_T_world_right()[:3, 3])
        t += args.dt
    arrays = {k: np.array(v) for k, v in rec.items() if k != "support"}
    joint_pos = arrays["joint_pos"]
    np.savez_compressed(args.out / "episode_0.npz", joint_names=np.array(names), model_version="v2",
                        effort_limits=np.full(len(names), 1.0), torque=np.zeros_like(joint_pos),
                        support=np.array(rec["support"]), **arrays)
    lim = {}
    for el in ET.parse(URDF).getroot().findall("joint"):
        if el.get("name") in LEG:
            l = el.find("limit")
            lim[el.get("name")] = (float(l.get("lower")), float(l.get("upper")))
    rng = {n: [float(joint_pos[:, i].min()), float(joint_pos[:, i].max())] for i, n in enumerate(LEG)}
    at_limit = [n for n in LEG if rng[n][0] <= lim[n][0] + 1e-3 or rng[n][1] >= lim[n][1] - 1e-3]
    lift = [float(arrays[f"{s}_foot"][:, 2].max() - arrays[f"{s}_foot"][:, 2].min()) for s in ("left", "right")]
    com_y = arrays["com"][:, 1]
    planned_y = arrays["com_planned"][:, 1]
    summary = {"args": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()},
               "feet_spacing": p.feet_spacing, "duration_s": float(trajectory.t_end),
               "distance_m": float(arrays["root_pos"][-1, 0] - arrays["root_pos"][0, 0]),
               "foot_lift_m": lift, "com_lateral_sway_m": float(com_y.max() - com_y.min()),
               "planned_com_lateral_sway_m": float(planned_y.max() - planned_y.min()),
               "com_tracking_error_max_m": float(np.abs(arrays["com"][:, :2] - arrays["com_planned"][:, :2]).max()),
               "trunk_height_m": [float(arrays["root_pos"][:, 2].min()), float(arrays["root_pos"][:, 2].max())],
               "leg_joint_range_rad": rng, "joints_at_limit": at_limit,
               "peak_leg_joint_speed": float(np.abs(np.diff(joint_pos[:, :10], axis=0)).max() / args.dt)}
    (args.out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: v for k, v in summary.items() if k != "leg_joint_range_rad"}, indent=1))


if __name__ == "__main__":
    main()
