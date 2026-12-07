"""Small static home scene built entirely from inexpensive primitive shapes."""

import isaaclab.sim as sim_utils


def build_home(path, carpet=None):
    """carpet: None keeps the rug visual only; otherwise a dict with thickness (m), static/dynamic friction and
    optional compliant_stiffness (N/m) / compliant_damping (N s/m) for a soft pile."""
    parts = [
        ("back_wall", (0.08, 3.0, 1.2), (2.8, 0.0, 0.6), (0.65, 0.68, 0.70)),
        ("side_wall", (4.0, 0.08, 1.2), (0.8, 1.5, 0.6), (0.65, 0.68, 0.70)),
        ("sofa_seat", (1.2, 0.45, 0.3), (1.2, -1.15, 0.15), (0.22, 0.38, 0.45)),
        ("sofa_back", (1.2, 0.12, 0.45), (1.2, -1.36, 0.35), (0.22, 0.38, 0.45)),
        ("table_top", (0.8, 0.55, 0.05), (1.4, 1.05, 0.65), (0.45, 0.29, 0.16)),
        ("table_leg_1", (0.06, 0.06, 0.62), (1.07, 0.84, 0.31), (0.35, 0.23, 0.13)),
        ("table_leg_2", (0.06, 0.06, 0.62), (1.73, 0.84, 0.31), (0.35, 0.23, 0.13)),
        ("table_leg_3", (0.06, 0.06, 0.62), (1.07, 1.26, 0.31), (0.35, 0.23, 0.13)),
        ("table_leg_4", (0.06, 0.06, 0.62), (1.73, 1.26, 0.31), (0.35, 0.23, 0.13)),
    ]
    for name, size, position, color in parts:
        config = sim_utils.CuboidCfg(
            size=size,
            collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=0.001, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, roughness=0.9),
        )
        config.func(f"{path}/{name}", config, translation=position)
    if carpet is None:
        rug = sim_utils.CuboidCfg(
            size=(1.8, 0.9, 0.001),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.34, 0.30, 0.24), roughness=1.0),
        )
        rug.func(f"{path}/visual_rug", rug, translation=(0.9, 0.0, -0.0005))
        return
    # A real rug: starts `start` m ahead of the robot (default 0.15) so it has to step up onto the edge;
    # a short `length` makes it step back down onto the hard floor too.
    thickness = carpet["thickness"]
    start, length = carpet.get("start", 0.15), carpet.get("length", 1.8)
    rug = sim_utils.CuboidCfg(
        size=(length, 0.9, thickness),
        collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=0.001, rest_offset=0.0),
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=carpet["static_friction"], dynamic_friction=carpet["dynamic_friction"], restitution=0.0,
            compliant_contact_stiffness=carpet.get("compliant_stiffness", 0.0),
            compliant_contact_damping=carpet.get("compliant_damping", 0.0),
        ),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.55, 0.22, 0.18), roughness=1.0),
    )
    rug.func(f"{path}/carpet", rug, translation=(start + length / 2, 0.0, thickness / 2))


def build_bumps(path, bumps, seed=0):
    """Low static boxes on the floor round the robot's start (GomEnvCfg.floor_bumps), path/bump_<k>. Built in the
    source environment and cloned like the rest of the home scene, so every robot has the same layout (its commands
    send it over different parts of it). Per-robot layouts as global colliders broke GPU PhysX at 1024 robots
    (it paired every bump with every robot: 17M broadphase pairs, then out of memory)."""
    import math

    import numpy as np

    rng = np.random.default_rng(seed)
    count = int(bumps.get("count", 24))
    low_h, high_h = bumps.get("height", (0.001, 0.005))
    low_s, high_s = bumps.get("size", (0.04, 0.25))
    mirror = bumps.get("mirror", False)  # each bump also at -y: no left/right bias to learn from the layout
    layout = []
    while len(layout) < count:
        x, y = rng.uniform(-1.0, 2.5), rng.uniform(-1.3, 1.3)
        if x * x + y * y < 0.3 ** 2:  # keep the start clear
            continue
        length, width = rng.uniform(low_s, high_s, 2)
        height, yaw = rng.uniform(low_h, high_h), rng.uniform(0, math.pi)
        layout.append((x, y, length, width, height, yaw))
        if mirror:
            layout.append((x, -y, length, width, height, -yaw))
    for placed, (x, y, length, width, height, yaw) in enumerate(layout[:count]):
        box = sim_utils.CuboidCfg(
            size=(float(length), float(width), float(height) + 0.001),  # 1 mm sunk into the floor
            collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=0.001, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.42, 0.40, 0.36), roughness=0.9),
        )
        box.func(f"{path}/bump_{placed}", box, translation=(float(x), float(y), (float(height) - 0.001) / 2),
                 orientation=(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
    return min(len(layout), count)
