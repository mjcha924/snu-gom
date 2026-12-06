"""Floating-base SNU-GOM environment for the installed Isaac Lab runtime."""

import math
from pathlib import Path

import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_from_angle_axis

from .model import ALL_JOINTS, ARM_JOINTS, FOOT_LINKS, LEG_JOINTS, ROOT, URDF, arm_forward_signs, audit_model, stance_configuration
from .arm_swing import arm_swing_targets, effective_amplitude
from .gait import gait_targets
from .stepping import TouchdownTracker, reference_tracking_reward, supported_lift_rewards


MODEL = audit_model()


def mesh_paw_urdf(rocker_radius=None, hip_pitch_shift=None, mesh_paws=True, neck_roll=False):
    """Write a sim-only URDF copy whose foot sole boxes are replaced by a convex hull of the paw underside."""
    import xml.etree.ElementTree as ET

    from .paw_hull import paw_hull_files

    out_dir = ROOT / "assets/generated/urdf"
    tag = f"_rocker{rocker_radius * 1000:g}" if rocker_radius else ""
    tree = ET.parse(URDF)
    replaced = 0
    hip_tag = ""
    if hip_pitch_shift:
        import numpy as np

        from .paw_hull import _world_rotations

        rotations = _world_rotations(tree.getroot())
        for joint in tree.getroot().findall("joint"):
            name = joint.get("name")
            if name in ("left_hip_pitch_joint", "right_hip_pitch_joint"):
                side = 1.0 if name.startswith("left") else -1.0  # robot left is +y
                parent = joint.find("parent").get("link")
                local = rotations[parent].T @ np.array([0.0, side * hip_pitch_shift, 0.0])
                origin = joint.find("origin")
                xyz = np.array([float(v) for v in origin.get("xyz").split()]) + local
                origin.set("xyz", " ".join(f"{v:.9g}" for v in xyz))
        hip_tag = f"_hip{hip_pitch_shift * 1000:+g}mm"
    neck_tag = ""
    if neck_roll:
        import numpy as np

        from .paw_hull import _world_rotations

        root = tree.getroot()
        head_rotation = _world_rotations(root)["head_link"]
        axis = head_rotation.T @ np.array([1.0, 0.0, 0.0])  # robot forward axis in the head frame
        # The head is no longer adjacent to neck_yaw_link, so their overlapping boxes would collide
        # (PhysX only filters parent/child pairs). Drop the small neck yaw box, enclosed between torso and head.
        neck_yaw = next(l for l in root.findall("link") if l.get("name") == "neck_yaw_link")
        for collision in neck_yaw.findall("collision"):
            neck_yaw.remove(collision)
        pitch = next(j for j in root.findall("joint") if j.get("name") == "neck_pitch_joint")
        pitch.find("child").set("link", "neck_roll_link")
        link = ET.SubElement(root, "link", {"name": "neck_roll_link"})
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": "0.018"})  # one XL330-M288-T
        ET.SubElement(inertial, "inertia", {"ixx": "2.7e-6", "ixy": "0", "ixz": "0", "iyy": "1.6e-6", "iyz": "0", "izz": "2.3e-6"})
        joint = ET.SubElement(root, "joint", {"name": "neck_roll_joint", "type": "revolute"})
        ET.SubElement(joint, "parent", {"link": "neck_roll_link"})
        ET.SubElement(joint, "child", {"link": "head_link"})
        ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(joint, "axis", {"xyz": " ".join(f"{v:.9g}" for v in axis)})
        ET.SubElement(joint, "limit", {"lower": "-0.5", "upper": "0.5", "effort": "0.15", "velocity": "6.0"})
        ET.SubElement(joint, "dynamics", {"damping": "0.01", "friction": "0"})
        neck_tag = "_neckroll"
    if not mesh_paws:
        replaced = 2
    paw_visuals = [v for v in tree.getroot().iter("visual") if (v.get("name") or "").endswith("_paw_shell")]
    if mesh_paws and not paw_visuals:  # v2_direct: the URDF already carries its paw sole pad box + rim hull meshes
        mesh_paws, replaced = False, 2
    hulls = paw_hull_files(URDF, FOOT_LINKS, out_dir / f"paw_hulls{tag}", rocker_radius=rocker_radius) if mesh_paws else {}
    for link in tree.getroot().findall("link") if mesh_paws else []:
        if link.get("name") not in FOOT_LINKS:
            continue
        side = link.get("name").split("_")[0]
        for collision in link.findall("collision"):
            if collision.get("name") == f"{side}_paw_shell_collision":
                link.remove(collision)
                new = ET.SubElement(link, "collision", {"name": f"{side}_paw_sole_hull_collision"})
                ET.SubElement(new, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
                geometry = ET.SubElement(new, "geometry")
                ET.SubElement(geometry, "mesh", {"filename": str(hulls[link.get("name")]["path"])})
                replaced += 1
    for mesh in tree.getroot().iter("mesh"):  # the copy lives elsewhere: make every mesh path absolute
        mesh.set("filename", str((URDF.parent / mesh.get("filename")).resolve()))
    if replaced != 2:
        raise ValueError("Expected one paw shell sole collision per foot")
    out = out_dir / (URDF.stem + ("_meshpaw" if mesh_paws else "") + tag + hip_tag + neck_tag + ".urdf")
    text = ET.tostring(tree.getroot(), encoding="unicode")
    if not out.exists() or out.read_text() != text:
        out.write_text(text)
    return out


def randomization_events(hardware=False, pushes=True, foot_mass=None):
    """Isaac Lab event terms for sim-to-real randomization (ranges are planning guesses, not measurements)."""
    import isaaclab.envs.mdp as mdp
    from isaaclab.managers import EventTermCfg, SceneEntityCfg

    @configclass
    class RandomizationEventsCfg:
        friction = EventTermCfg(func=mdp.randomize_rigid_body_material, mode="startup", params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"), "static_friction_range": (0.4, 1.3),
            "dynamic_friction_range": (0.3, 1.2), "restitution_range": (0.0, 0.0), "num_buckets": 64,
            "make_consistent": True,
        })
        torso_mass = EventTermCfg(func=mdp.randomize_rigid_body_mass, mode="startup", params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base_.*"), "mass_distribution_params": (-0.08, 0.12),
            "operation": "add",
        })
        foot_mass_term = None if foot_mass is None else EventTermCfg(func=mdp.randomize_rigid_body_mass, mode="startup", params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_foot_link"), "mass_distribution_params": tuple(foot_mass),
            "operation": "add",
        })
        torso_com = EventTermCfg(func=mdp.randomize_rigid_body_com, mode="startup", params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base_.*"),
            "com_range": {"x": (-0.01, 0.01), "y": (-0.01, 0.01), "z": (-0.01, 0.01)},
        })
        # Implicit PD: randomize gains and add joint friction/armature. Dynamixel models (hardware): gains are
        # firmware-side (voltage sag is sampled in the actuator), so scale the modelled friction/armature instead.
        motor_gains = None if hardware else EventTermCfg(func=mdp.randomize_actuator_gains, mode="reset", params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=LEG_JOINTS), "stiffness_distribution_params": (0.8, 1.2),
            "damping_distribution_params": (0.7, 1.3), "operation": "scale",
        })
        joint_friction = EventTermCfg(func=mdp.randomize_joint_parameters, mode="startup", params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=LEG_JOINTS),
            "friction_distribution_params": (0.8, 1.25) if hardware else (0.0, 0.01),
            "armature_distribution_params": (0.8, 1.25) if hardware else (1e-4, 1e-3),
            "operation": "scale" if hardware else "abs",
        })
        push = None if not pushes else EventTermCfg(func=mdp.push_by_setting_velocity, mode="interval", interval_range_s=(3.0, 6.0), params={
            "velocity_range": {"x": (-0.15, 0.15), "y": (-0.15, 0.15)},
        })

    return RandomizationEventsCfg()


# Paw shell CAD mass estimate per foot (config/v2/component_masses.csv, left/right_paw_shell).
PAW_SHELL_CAD_MASS = 0.0922864048


@configclass
class GomEnvCfg(DirectRLEnvCfg):
    decimation = 10
    episode_length_s = 10.0
    action_space = 10
    observation_space = 45
    state_space = 63
    seed = 42
    task = "walk"
    evaluation = False
    scene_layout = "flat"
    speed = 0.025
    gait_period = 2.4
    stance_knee = 0.30
    foot_clearance = 0.006
    reference_assistance = False
    reference_kind = "ik"
    reference_lean = 0.20
    reference_reward_weight = 3.0
    dense_lift_rewards = False
    # Dense-lift only: measure lift from the mean of the 4 lowest sole corners instead of the single
    # lowest one, so a heel/toe lift earns partial credit before the whole sole clears the floor.
    dense_lift_sole_mean = False
    reference_swing_fraction = 0.35
    reference_knee_amplitude = 0.25
    reference_speed_scale = 1.0
    reference_roll_pulse = False
    # v2 only: scripted shoulder swing (rad) opposite the same-side leg; 0 holds the arms still.
    # Capped so the swing stays under 90% of the shoulder velocity limit at this gait period.
    arm_swing_amplitude = 0.25
    stiffness = 4.0
    damping = 0.08
    # Guided-stand experiment knobs (defaults keep the original baseline unchanged).
    # saturation_penalty: weight on squared torque above saturation_threshold x effort limit (legs).
    saturation_penalty = 0.0
    saturation_threshold = 0.8
    # effort_overrides: {joint_name: N·m} replacing the model's preview effort limit in simulation only,
    # e.g. XC330-M288-T hip pitch. The URDF/config files are not changed.
    effort_overrides = None
    # paw_shell_mass: sim-only paw shell mass (kg) per foot, replacing the 92.3 g CAD estimate
    # (config/v2/component_masses.csv, PLA at 0.95 material fraction). The foot link's mass changes by
    # the difference and its inertia scales with it; its centre of mass is left where it is.
    paw_shell_mass = None
    # paw_collision: "box" keeps the URDF's flat sole box; "mesh" swaps each foot's sole box for the
    # paw shell mesh (imported as its convex hull: flat pad with rounded edges) in a generated URDF copy.
    # Foot height measurements keep using the box corners (box bottom -26.4 mm vs mesh -26.7 mm).
    paw_collision = "box"
    # rocker_radius (m): with paw_collision="mesh", curve the sole across its width (BD-X-style rocker
    # sole) with this radius; None keeps the real paw underside.
    rocker_radius = None
    # hip_pitch_shift (m): move each hip pitch joint (and everything below it) sideways in a generated URDF
    # copy; + outward, - inward. -0.006 reproduces the v1 (short green hip roll link) spacing on v2.
    hip_pitch_shift = None
    # neck_roll: sim-only extra XL330 (18 g) between the neck pitch joint and the head, turning about the
    # forward axis; with head_stabilization it counters torso roll. Not observed by the policy.
    neck_roll = False
    # natural_arms: sinusoidal shoulder swing at the gait frequency (each arm opposite its same-side leg),
    # scaled by commanded speed (full at 0.1 m/s), eased in/out over ~0.2 s, shoulder speed limit 6 rad/s.
    natural_arms = False
    # carpet: home-scene rug as a real collider (see home.build_home), e.g. {"thickness": 0.006,
    # "static_friction": 1.0, "dynamic_friction": 0.9, "compliant_stiffness": 1e4, "compliant_damping": 150}.
    carpet = None
    # randomize: training-time domain randomization for sim-to-real (friction, torso mass/CoM, motor gains,
    # joint friction/armature, pushes, sensor noise, one-step action delay). Off in evaluation unless
    # randomize_in_evaluation.
    randomize = False
    randomize_in_evaluation = False
    # randomize_disturbances: with randomize, also push the robot and add sensor noise and action delay.
    # False keeps only the physical-parameter randomization (friction, masses, CoM, joints, voltage).
    randomize_disturbances = True
    # sim2real: with randomize, also the errors a built robot adds on top of the physical randomization: per-joint
    # zero (calibration) offsets in [-joint_offset_deg, +joint_offset_deg], seen by the policy and by the motor;
    # IMU mounting tilt up to imu_tilt_deg and gyro bias up to gyro_bias rad/s per axis; a motor-command delay
    # anywhere in latency_ms at physics resolution (2 ms; replaces the 0-or-20 ms action delay); and per-motor
    # strength (torque and stall torque) scaled within motor_strength_range. Sampled per robot at reset.
    # Ranges are estimates, not measurements.
    sim2real = False
    # yaw_tolerance: yaw-rate tracking scale (rad/s) in the yaw reward exp(-((rate - command) / tol)^2). At 0.2 a robot
    # that ignores a 0.2 rad/s walking turn still earns 37% of the term; 0.1 makes it 2%.
    yaw_tolerance = 0.2
    joint_offset_deg = 2.0
    imu_tilt_deg = 2.0
    gyro_bias = 0.03
    # imu_filter_gain (sim2real): the policy's gravity comes from a complementary filter, as a hobby IMU estimates its
    # attitude: gyro-propagated, pulled toward the accelerometer (gravity plus the torso's own acceleration, so each
    # footstep jolt tilts it) by a per-robot gain per 20 ms step drawn in this range. Low gains lag, high gains shake.
    # None = exact gravity.
    imu_filter_gain = None
    # latency_jitter_ms (sim2real): each control step's commands arrive up to this much later than the robot's
    # base delay (USB and Python loop timing), never out of order. stale_read_probability: chance per control step
    # that the policy gets the previous step's sensor readings again (a missed bus read). Per robot, drawn up to
    # these values.
    latency_jitter_ms = 0.0
    stale_read_probability = 0.0
    # floor_bumps (training only, home scene): static low boxes scattered round the robot's start, the same layout
    # for every robot, e.g. {"count": 40, "height": [0.001, 0.005], "size": [0.04, 0.25]} (m). "evaluation": True
    # builds them in evaluation too (scripts/stress_test.py --bumps).
    floor_bumps = None
    # walk_turn_weight: reward, while walking, for the gait-averaged yaw rate matching the command at a 0.15 rad/s
    # scale. The instant yaw term swings with every step and the 0.05 rad/s drift term is flat for a robot that
    # ignores a 0.25 rad/s turn, so neither pulled a walking robot into a turn.
    walk_turn_weight = 0.0
    # drift_wide_weight: reward, while walking, for the gait-averaged sideways speed matching the command at a 3 cm/s
    # scale. The drift term's lateral scale (drift_lateral_scale, 5 mm/s) gives no pull to a robot crabbing 3 cm/s.
    drift_wide_weight = 0.0
    latency_ms = (0.0, 30.0)
    motor_strength_range = (0.85, 1.1)
    # speed_overrides: {joint_name: rad/s} replacing the provisional 1 rad/s leg speed limit (sim only).
    speed_overrides = None
    # relaxed_termination: end episodes only when a non-foot body touches something, the base drops below
    # 8 cm or tilts past 75 deg (BD-X ends on torso/head contact). Leaning and stumbling are allowed.
    relaxed_termination = False
    # step_rewards: reward foot air time at touchdown and single support while moving.
    step_rewards = False
    # natural_rewards: tighter level-torso reward, penalties on roll/pitch rate and sideways body velocity,
    # and on leg joint motion while commanded to stand.
    natural_rewards = False
    # tilt_weight: quadratic torso-tilt penalty, -tilt_weight x (projected gravity x^2 + y^2) ~ tilt^2 in rad.
    # The natural_rewards level term is an exp with a ~3 deg scale, so it has almost no gradient at the
    # ~5 deg walking roll; this keeps pulling. 0 = off.
    tilt_weight = 0.0
    # knee_min_flex: both knees' targets stay at least this far (rad) on their natural bending side (left +, right -), with a
    # penalty on measured backward bending. None = off. Without it the walks learned a limp with the left knee bent 30 deg backward.
    knee_min_flex = None
    # bounce_penalty: per touchdown that ends an air phase shorter than 0.1 s (double taps). 0 = off.
    bounce_penalty = 0.0
    bounce_air_s = 0.1  # air phases shorter than this count as a bounce
    # contact_weight: reward for foot contacts matching the gait clock. At the default 2.0 the walks took four short steps per cycle
    # instead of two (2026-12-03 measurement).
    contact_weight = 2.0
    # extra_step_penalty: per touchdown outside the last part of that foot's clock swing (an extra step). 0 = off.
    extra_step_penalty = 0.0
    # surge_weight: penalty x (forward speed - its one-gait-period average)^2, against speeding up and slowing down. 0 = off.
    surge_weight = 0.0
    # stride reward (feet fore-aft at their gait-clock targets): scale (m) and weight. Defaults are the original values.
    stride_scale = 0.015
    stride_weight = 2.0
    # foot_mass_range: with randomize, extra mass (kg) added to each foot link at startup. None = off.
    foot_mass_range = None
    # head_stabilization: the neck (yaw + pitch; no roll joint) counters torso pitch and heading wobble
    # around a ~1 s smoothed heading, so the head looks steady. Scripted, not a policy action.
    head_stabilization = False
    # head_style (with head_stabilization, neck yaw + pitch only): "stabilize" keeps the gaze steady;
    # "waddle" adds a glance toward the side the body leans onto (head_waddle_yaw x torso roll) and a small
    # nod (head_nod_deg) on every footstep while stepping. Pitch and yaw cannot cancel torso roll.
    head_style = "stabilize"
    head_waddle_yaw = 0.8
    head_nod_deg = 4.0
    # head_controller: "v1" (runs up to v2_steer_push) adds 1.3 x the yaw command and fully cancels every
    # step's wobble, so the neck jumped up to 1.7 rad in one step when a turn started and reached 11 rad/s.
    # "smooth" (yaw only; pitch as v1): partial wobble cancellation (head_cancel), a gaze lead toward the target heading (turn by angle)
    # or 0.5 s along the commanded turn, capped at head_yaw_cap, then a critically damped 2nd-order filter
    # (head_bandwidth_hz) with a speed limit (head_rate_limit rad/s, inside XL330 no-load speed); the waddle
    # and nod fade in/out over ~0.3 s instead of switching.
    head_controller = "v1"
    head_cancel = 0.6
    head_yaw_cap = 0.6
    head_bandwidth_hz = 2.0
    head_rate_limit = 3.0
    # command_resample_s: during training, every this many seconds each robot gets a new forward command:
    # 0 (stop) with stop_probability, else uniform in [0.04, speed]. None keeps one command per episode.
    command_resample_s = None
    stop_probability = 0.3
    # action_filter: low-pass (exponential) filter on the policy's leg targets, 0 < alpha <= 1 (1 = off);
    # action_rate_weight: penalty on action change per step (0.02 originally). Reduce joint chatter.
    # heading_hold: outside the policy, set the yaw-rate command from the heading error (1.5 x error,
    # capped at 0.4 rad/s) toward the spawn heading, so the robot stops veering. On hardware the heading
    # comes from the IMU. The policy only follows the yaw-rate command it already observes.
    heading_hold = False
    heading_gain = 1.5
    heading_rate_cap = 0.4
    # lateral_hold: outside the policy, set the sideways velocity command from the sideways offset from the
    # spawn line (gain x offset, capped), so the robot stops crabbing. On hardware this needs odometry.
    # omni_commands: when a walking command is drawn (reset or resample), half the time also draw a random
    # sideways speed (+-0.04 m/s) and yaw rate (+-0.3 rad/s), so the policy learns to steer.
    omni_commands = False
    # steer_commands: learn walking, turning while walking and turning in place together. Every command draw
    # (reset, or every command_resample_s) picks: stop 15%, turn in place 20% (yaw rate +-0.15..0.4 rad/s),
    # walk with heading hold 40% (yaw-rate command = steer_heading_gain x heading error, capped; the same
    # outer loop runs on hardware from the IMU heading; a third of these also pick a new heading +-60 deg),
    # walk while turning 25% (yaw rate +-0.1..0.4 rad/s). Turning in place steps (gait clock, foot lift).
    # Adds a gait-averaged (one period) sideways and yaw-rate tracking reward against slow drift.
    steer_commands = False
    steer_heading_gain = 1.0
    steer_rate_cap = 0.4
    # drift reward: weight and sideways scale (m/s) of the gait-averaged sideways velocity term.
    drift_weight = 1.0
    drift_lateral_scale = 0.01
    # drift_gated: pay the drift reward only in proportion to forward-speed tracking (5 cm/s scale), so
    # standing still while told to walk earns no drift reward (stage C learned to stop walking without it).
    drift_gated = False
    # tracking_tolerance: velocity tracking scale (m/s); None keeps 0.1 with step rewards, else 0.025.
    tracking_tolerance = None
    # heading_trim: evaluation, rad added to the held heading (steering trim against a systematic crab).
    heading_trim = 0.0
    # turn_by_angle: part of the turn-in-place draws become "turn by an angle" (20-100 deg either way, up to
    # 5 s): the yaw command is 2 x the remaining heading error (capped at 1.2 rad/s), rewarded for closing the
    # error fast with few footsteps, and latched to 0 within 3 deg so the robot settles and stands still.
    turn_by_angle = False
    # push_recovery: training only, push each robot every push_interval_s (uniform) by an instant torso
    # velocity change of 0.1..push_max m/s in a random horizontal direction (replaces the +-0.15 m/s
    # randomization push). For push_recovery_s afterwards, footstep-shaping terms (contact pattern, foot
    # height/placement, pose, stand-still, step counts) are switched off so a standing robot may step to catch
    # itself. The policy is not told about the push; it reacts to what the IMU and joints feel.
    push_recovery = False
    push_max = 0.45
    push_interval_s = (2.5, 5.0)
    push_recovery_s = 1.0
    # push_walk_max: largest push (m/s) while walking or turning; None = push_max. Strong pushes while walking
    # made the gait shuffle and pump the knees; standing push robustness is the goal.
    push_walk_max = None
    # smooth_turns (with turn_by_angle): follow a minimum-jerk heading profile (peak turn_peak_rate rad/s, at
    # least 0.6 s) instead of a 2 x error step that let the policy snap round in 3 rad/s bursts while twisting
    # on planted feet. Yaw command = profile rate + 2 x profile error; rewarded for tracking the profile.
    # Also: foot_twist_weight x sum over loaded feet of foot yaw rate^2 (turn by stepping, not pivoting),
    # yaw_accel_weight x (torso yaw acceleration)^2, and turn_step_penalty per touchdown (was 0.5).
    smooth_turns = False
    turn_peak_rate = 1.0
    foot_twist_weight = 1.0
    yaw_accel_weight = 0.0005
    turn_step_penalty = 0.5
    # turn_style (with smooth_turns): "smooth" = peak turn_peak_rate (90 deg in ~3 s, too slow); "quick" =
    # step turns: the profile lasts one half gait period per ~40 deg (hip yaw is +-30 deg, so one step turns the
    # torso up to ~30 deg over the planted foot: 30 deg in one step, 90 deg in 2-3), + 0.15 s; yaw command
    # capped at turn_command_cap; the gait clock is aligned so the foot on the turning side lifts first; no
    # yaw-acceleration penalty while turning by an angle.
    # "steps": a staircase tied to the footsteps: during each swing window (half a gait period, starting with the
    # turning-side foot) the torso turns up to 30 deg on the first step (hip yaw limit from a square stance)
    # and up to turn_step_deg on later steps, holding still in between (30 deg = 1 step, 60 = 2, 90 = 3).
    # The command shows the remaining heading error (3 x error, capped), the reward tracks the staircase.
    turn_style = "smooth"
    turn_step_deg = 45.0
    # turn_settle_deg ("steps"): once the staircase has finished, the turn counts as done within this heading
    # error. A 3 deg deadband kept the command above the stepping threshold (0.05 rad/s at 3 x error) for
    # ~1-3 deg residuals, so the robot shuffled extra corrective steps after reaching the target.
    turn_settle_deg = 3.0
    # turn_angles_deg: training turn-by-angle draws pick one of these magnitudes (either direction), e.g.
    # [15, 30, 45, 60, 75, 90]; None = uniform 20-100 deg.
    turn_angles_deg = None
    # turn_angle_range: continuous magnitude range (deg) for turn-by-angle draws; with turn_angles_deg too, half
    # the draws are discrete and half continuous (any angle for HRI, with practice at the common increments).
    turn_angle_range = (20.0, 100.0)
    turn_command_cap = 2.0
    # style_table: phase-binned leg joint angles (LEG_JOINTS order, gait clock phase) of a reference walk, e.g.
    # reports/style/v2_steer_b_walk.json (stage B: clean waddle before disturbance training made the knees and
    # ankles pump and the steps shuffle). Reward style_weight x exp(-mean squared joint error / style_sigma^2)
    # while walking straight near the nominal speed (forward command >= 0.08 m/s, |yaw command| < 0.15 rad/s,
    # not recovering from a push). Like BD-X's reference-motion style term, on top of the task rewards.
    style_table = None
    style_weight = 3.0
    style_sigma = 0.2
    style_source = None
    # command_schedule: evaluation only, [[t_start, forward m/s, yaw rad/s or None = hold heading], ...].
    command_schedule = None
    lateral_hold = False
    lateral_gain = 0.5
    lateral_speed_cap = 0.03
    action_filter = None
    action_rate_weight = 0.02
    actuator_model = "implicit"
    bam_parameters = None
    bam_voltage = None
    bam_kp = None
    # bam_kp_range: (low, high) firmware P gain sampled per robot at reset while randomizing (training);
    # None keeps bam_kp everywhere. Evaluation uses bam_kp unless randomize_in_evaluation.
    bam_kp_range = None
    sim = sim_utils.SimulationCfg(
        dt=0.002,
        render_interval=10,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=0.8, dynamic_friction=0.7, restitution=0.0,
        ),
    )
    scene = InteractiveSceneCfg(num_envs=64, env_spacing=1.5, replicate_physics=True)
    robot = ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=sim_utils.UrdfFileCfg(
            asset_path=str(URDF),
            usd_dir=str(ROOT / "assets/generated/isaac"),
            usd_file_name="snu_gom.usd",
            fix_base=False,
            merge_fixed_joints=True,
            self_collision=True,
            activate_contact_sensors=True,
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
            ),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False, max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=2,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, MODEL["initial_height"]), joint_pos={".*": 0.0}, joint_vel={".*": 0.0},
        ),
        actuators={
            "legs": ImplicitActuatorCfg(
                joint_names_expr=LEG_JOINTS,
                stiffness=4.0,
                damping=0.08,
                effort_limit_sim={name: MODEL["joints"][name]["effort"] for name in LEG_JOINTS},
                velocity_limit_sim={name: MODEL["joints"][name]["velocity"] for name in LEG_JOINTS},
            ),
            "neck": ImplicitActuatorCfg(
                joint_names_expr=["neck_.*"], stiffness=1.0, damping=0.04,
                effort_limit_sim=0.15, velocity_limit_sim=1.0,
            ),
            # v2 shoulders: scripted swing targets (arm_swing_amplitude), not policy actions.
            # natural_arms raises their sim speed limit to 6 rad/s in GomEnv.__init__.
            **({"arms": ImplicitActuatorCfg(
                joint_names_expr=ARM_JOINTS, stiffness=1.0, damping=0.04,
                effort_limit_sim={name: MODEL["joints"][name]["effort"] for name in ARM_JOINTS},
                velocity_limit_sim={name: MODEL["joints"][name]["velocity"] for name in ARM_JOINTS},
            )} if ARM_JOINTS else {}),
        },
    )


class GomEnv(DirectRLEnv):
    cfg: GomEnvCfg
    MAX_LATENCY_STEPS = 50  # motor-command delay buffer: 100 ms at 2 ms physics steps

    def __init__(self, cfg, render_mode=None, **kwargs):
        positions, height, centers = stance_configuration(cfg.stance_knee, MODEL)
        cfg.robot.init_state.joint_pos = positions
        cfg.robot.init_state.pos = (0.0, 0.0, height + 0.003)
        reference = None
        if cfg.reference_assistance:
            if cfg.reference_kind == "support":
                from .support_reference import build_support_seed

                reference = build_support_seed(
                    period=cfg.gait_period, speed=cfg.speed * cfg.reference_speed_scale, lean=cfg.reference_lean,
                    swing_fraction=cfg.reference_swing_fraction, knee_amplitude=cfg.reference_knee_amplitude,
                    roll_pulse=cfg.reference_roll_pulse, stance_knee=cfg.stance_knee,
                )
                geometry_valid = reference["position_limits_passed"]
            elif cfg.reference_kind == "ik":
                from .reference import build_reference

                reference = build_reference(period=cfg.gait_period, speed=cfg.speed, clearance=cfg.foot_clearance, lean=cfg.reference_lean, stance_knee=cfg.stance_knee)
                geometry_valid = reference["max_position_error_m"] <= 0.002
            else:
                raise ValueError("Unknown reference kind")
            if not reference["velocity_limits_passed"] or not geometry_valid:
                raise ValueError("Reference fails joint-speed or foot-placement feasibility checks")
        hardware_limits = None
        if cfg.actuator_model == "hardware":
            from .bam_actuator import configure_hardware_actuators

            joints = LEG_JOINTS + ["neck_yaw_joint", "neck_pitch_joint"] + (["neck_roll_joint"] if cfg.neck_roll else [])
            sag = (0.9, 1.05) if cfg.randomize and (not cfg.evaluation or cfg.randomize_in_evaluation) else (1.0, 1.0)
            hardware_limits = configure_hardware_actuators(
                cfg, MODEL, joints + ARM_JOINTS, cfg.bam_parameters, cfg.bam_voltage, cfg.bam_kp, voltage_range=sag,
                kp_range=tuple(cfg.bam_kp_range) if cfg.bam_kp_range and sag != (1.0, 1.0) else None,
                strength_range=tuple(cfg.motor_strength_range) if cfg.sim2real and sag != (1.0, 1.0) else None,
            )
        elif cfg.actuator_model == "bam-xl330-m1":
            from .bam_actuator import configure_bam_actuators

            configure_bam_actuators(cfg, MODEL)
        elif cfg.actuator_model == "implicit":
            cfg.robot.actuators["legs"].stiffness = cfg.stiffness
            cfg.robot.actuators["legs"].damping = cfg.damping
        else:
            raise ValueError("Unknown actuator model")
        self.leg_effort_limits = [MODEL["joints"][name]["effort"] for name in LEG_JOINTS]
        if hardware_limits:
            self.leg_effort_limits = [hardware_limits[name][0] for name in LEG_JOINTS]
        if cfg.effort_overrides and not hardware_limits:
            unknown = set(cfg.effort_overrides) - set(LEG_JOINTS)
            if unknown:
                raise ValueError(f"Effort overrides only apply to leg joints: {sorted(unknown)}")
            if cfg.actuator_model != "implicit":
                raise ValueError("Effort overrides are only supported with the implicit actuator")
            limits = dict(cfg.robot.actuators["legs"].effort_limit_sim)
            limits.update({name: float(value) for name, value in cfg.effort_overrides.items()})
            cfg.robot.actuators["legs"].effort_limit_sim = limits
            self.leg_effort_limits = [limits[name] for name in LEG_JOINTS]
        if cfg.natural_arms and ARM_JOINTS and "arms" in cfg.robot.actuators:
            cfg.robot.actuators["arms"].velocity_limit_sim = {name: 6.0 for name in ARM_JOINTS}
        if cfg.speed_overrides and "legs" in cfg.robot.actuators:
            unknown = set(cfg.speed_overrides) - set(LEG_JOINTS)
            if unknown:
                raise ValueError(f"Speed overrides only apply to leg joints: {sorted(unknown)}")
            speeds = dict(cfg.robot.actuators["legs"].velocity_limit_sim)
            speeds.update({name: float(value) for name, value in cfg.speed_overrides.items()})
            cfg.robot.actuators["legs"].velocity_limit_sim = speeds
        if cfg.rocker_radius and cfg.paw_collision != "mesh":
            raise ValueError("rocker_radius requires paw_collision='mesh'")
        if cfg.paw_collision == "mesh" or cfg.hip_pitch_shift or cfg.neck_roll:
            cfg.robot.spawn.asset_path = str(mesh_paw_urdf(cfg.rocker_radius, cfg.hip_pitch_shift, cfg.paw_collision == "mesh", cfg.neck_roll))
            suffix = ("_meshpaw" if cfg.paw_collision == "mesh" else "") + (f"_rocker{cfg.rocker_radius * 1000:g}" if cfg.rocker_radius else "")
            suffix += f"_hip{cfg.hip_pitch_shift * 1000:+g}mm" if cfg.hip_pitch_shift else ""
            suffix += "_neckroll" if cfg.neck_roll else ""
            if cfg.neck_roll and "neck" in cfg.robot.actuators:  # roll compensation needs more than 1 rad/s
                cfg.robot.actuators["neck"].velocity_limit_sim = 6.0
            cfg.robot.spawn.usd_dir = str(Path(cfg.robot.spawn.usd_dir).with_name(Path(cfg.robot.spawn.usd_dir).name + suffix))
        elif cfg.paw_collision != "box":
            raise ValueError("paw_collision must be 'box' or 'mesh'")
        self.randomizing = cfg.randomize and (not cfg.evaluation or cfg.randomize_in_evaluation)
        if self.randomizing:
            cfg.events = randomization_events(hardware=hardware_limits is not None,
                                              pushes=cfg.randomize_disturbances and not cfg.push_recovery,
                                              foot_mass=cfg.foot_mass_range)
        super().__init__(cfg, render_mode, **kwargs)
        self.leg_effort_limits = torch.tensor(self.leg_effort_limits, device=self.device)
        speeds = getattr(cfg.robot.actuators.get("legs"), "velocity_limit_sim", None)
        if hardware_limits:  # target rate limit for the policy: overrides, else 80% of no-load speed
            speeds = dict(cfg.speed_overrides or {n: 0.8 * hardware_limits[n][1] for n in LEG_JOINTS})
        if not isinstance(speeds, dict):
            speeds = {name: MODEL["joints"][name]["velocity"] for name in LEG_JOINTS}
        self.leg_speed_limits = torch.tensor([speeds[name] for name in LEG_JOINTS], device=self.device)
        self.bam_audit = None
        if cfg.actuator_model == "bam-xl330-m1":
            from .bam_actuator import verify_bam_runtime

            self.bam_audit = verify_bam_runtime(self.robot, cfg.bam_parameters)
        self.leg_ids, names = self.robot.find_joints(LEG_JOINTS, preserve_order=True)
        assert names == LEG_JOINTS
        self.obs_ids, names = self.robot.find_joints(ALL_JOINTS, preserve_order=True)
        assert names == ALL_JOINTS
        self.arm_ids, names = self.robot.find_joints(ARM_JOINTS, preserve_order=True) if ARM_JOINTS else ([], [])
        assert names == ARM_JOINTS
        self.arm_signs = arm_forward_signs()
        self.arm_amplitude = 0.0
        if ARM_JOINTS and cfg.arm_swing_amplitude > 0 and cfg.natural_arms:
            # sine swing: peak rate = amplitude x 2 pi / period; keep under 90% of 6 rad/s
            self.arm_amplitude = min(cfg.arm_swing_amplitude, 0.9 * 6.0 * cfg.gait_period / (2 * math.pi))
        elif ARM_JOINTS and cfg.arm_swing_amplitude > 0:
            self.arm_amplitude = effective_amplitude(
                cfg.arm_swing_amplitude, cfg.gait_period, min(MODEL["joints"][name]["velocity"] for name in ARM_JOINTS),
            )
        self.foot_ids, _ = self.robot.find_bodies(FOOT_LINKS, preserve_order=True)
        self.contact_foot_ids, _ = self.contacts.find_bodies(FOOT_LINKS, preserve_order=True)
        self.robot_mass = MODEL["mass_kg"]
        if cfg.paw_shell_mass is not None:
            self.robot_mass = self._override_paw_mass(cfg.paw_shell_mass)
        self.nonfoot_ids = [index for index, name in enumerate(self.contacts.body_names) if name not in FOOT_LINKS]
        self.scales = torch.tensor([0.15, 0.32, 0.65, 0.95, 0.40] * 2, device=self.device)
        self.reference_report = reference
        self.reference_table = None
        if reference is not None:
            self.reference_table = torch.tensor([row["joints"] for row in reference["rows"]], device=self.device)
            if cfg.reference_kind == "support":
                self.reference_heights = torch.tensor([row["sole_heights"] for row in reference["rows"]], device=self.device).clamp_min(0)
                self.reference_foot_x = torch.tensor([row["foot_x_offsets"] for row in reference["rows"]], device=self.device)
            self.scales = torch.tensor([0.08, 0.16, 0.25, 0.30, 0.20] * 2, device=self.device)
        self.stance_height = height
        self.nominal_foot_centers = torch.tensor([centers[name] for name in FOOT_LINKS], device=self.device)
        self.corner_offsets = torch.tensor([MODEL["foot_corners"][name] for name in FOOT_LINKS], device=self.device)
        self.actions = torch.zeros(self.num_envs, 10, device=self.device)
        self.previous_actions = self.actions.clone()
        self.targets = self.robot.data.default_joint_pos.clone()
        self.commands = torch.zeros(self.num_envs, 3, device=self.device)
        self.phase_offsets = torch.zeros(self.num_envs, device=self.device)
        self.episode_returns = torch.zeros(self.num_envs, device=self.device)
        self.last_metrics = {}
        self.last_terminal = {}
        self.touchdowns = TouchdownTracker(self.num_envs, self.step_dt, self.device)
        neck_names = ["neck_yaw_joint", "neck_pitch_joint"] + (["neck_roll_joint"] if cfg.neck_roll else [])
        self.neck_ids, names = self.robot.find_joints(neck_names, preserve_order=True)
        self.neck_signs = torch.tensor([
            -1.0 if MODEL["joints"]["neck_yaw_joint"]["axis_at_neutral"][2] < 0 else 1.0,
            1.0 if MODEL["joints"]["neck_pitch_joint"]["axis_at_neutral"][1] > 0 else -1.0,
        ] + ([1.0] if cfg.neck_roll else []), device=self.device)  # neck roll axis = robot forward (+x)
        self.neck_limits = torch.tensor([
            [MODEL["joints"][n]["lower"], MODEL["joints"][n]["upper"]] for n in ["neck_yaw_joint", "neck_pitch_joint"]
        ] + ([[-0.5, 0.5]] if cfg.neck_roll else []), device=self.device)
        self.heading_ref = torch.zeros(self.num_envs, device=self.device)
        self.head_position = torch.zeros(self.num_envs, 2, device=self.device)
        self.head_velocity = torch.zeros(self.num_envs, 2, device=self.device)
        self.head_step_weight = torch.zeros(self.num_envs, device=self.device)
        self.head_lead = torch.zeros(self.num_envs, device=self.device)
        self.command_timer = torch.zeros(self.num_envs, device=self.device)
        self.command_obs_scale = torch.tensor([10.0, 10.0, 1.0], device=self.device)
        self.turn_mode = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.turn_done = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.heading_mode = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.heading_target = torch.zeros(self.num_envs, device=self.device)
        self.turn_start = torch.zeros(self.num_envs, device=self.device)
        self.turn_elapsed = torch.zeros(self.num_envs, device=self.device)
        self.turn_reference_error = torch.zeros(self.num_envs, device=self.device)
        self.previous_yaw_rate = torch.zeros(self.num_envs, device=self.device)
        self.drift_average = torch.zeros(self.num_envs, 2, device=self.device)
        self.schedule_index = torch.full((self.num_envs,), -1, dtype=torch.long, device=self.device)
        self.filtered_targets = self.robot.data.default_joint_pos[:, self.leg_ids].clone()
        self.knee_columns = [LEG_JOINTS.index("left_knee_pitch_joint"), LEG_JOINTS.index("right_knee_pitch_joint")]
        self.surge_average = torch.zeros(self.num_envs, device=self.device)
        self.arm_offsets = torch.zeros(self.num_envs, len(self.arm_ids), device=self.device)
        self.last_raw_actions = torch.zeros(self.num_envs, 10, device=self.device)
        self.delay_mask = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.push_countdown = torch.zeros(self.num_envs, device=self.device)
        self.since_push = torch.full((self.num_envs,), 1e3, device=self.device)
        # Robot errors (cfg.sim2real; zero = an ideal robot). Set per robot at reset while randomizing, or directly
        # by an evaluation script (scripts/stress_test.py).
        self.env_index = torch.arange(self.num_envs, device=self.device)
        self.joint_offsets = torch.zeros_like(self.robot.data.default_joint_pos)  # measured - true angle
        self.imu_quat = torch.zeros(self.num_envs, 4, device=self.device)  # IMU mounting relative to the torso
        self.imu_quat[:, 0] = 1.0
        self.gyro_bias = torch.zeros(self.num_envs, 3, device=self.device)
        self.latency_steps = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)  # physics steps
        self.sensor_noise = self.randomizing and cfg.randomize_disturbances
        self.noise_gain = torch.ones(self.num_envs, device=self.device)
        self.target_history = self.robot.data.default_joint_pos[None].repeat(self.MAX_LATENCY_STEPS, 1, 1)
        self.physics_count = 0  # physics steps since start; the history slot of step k is k % MAX_LATENCY_STEPS
        self.applied_count = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.history_stale = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)
        self.jitter_steps = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)  # per robot, largest
        self.step_jitter = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)  # this control step
        self.stale_probability = torch.zeros(self.num_envs, device=self.device)
        self.last_policy_obs = None
        # IMU attitude filter (imu_filter_gain): estimate in the torso frame, gain per robot (0 = exact gravity).
        self.imu_gain = torch.zeros(self.num_envs, device=self.device)
        self.imu_gravity = torch.zeros(self.num_envs, 3, device=self.device)
        self.imu_gravity[:, 2] = -1.0
        self.imu_previous_velocity = torch.zeros(self.num_envs, 3, device=self.device)
        self.imu_fresh = torch.full((self.num_envs,), 2, dtype=torch.long, device=self.device)  # steps on the truth

    def _override_paw_mass(self, paw_mass):
        if not 0.005 <= paw_mass <= 0.2:
            raise ValueError("Paw shell mass must be between 5 g and 200 g")
        delta = paw_mass - PAW_SHELL_CAD_MASS
        env_ids = torch.arange(self.num_envs, dtype=torch.int, device="cpu")
        body_ids = torch.tensor(self.foot_ids, dtype=torch.long, device="cpu")
        masses = self.robot.root_physx_view.get_masses()
        inertias = self.robot.root_physx_view.get_inertias()
        old = masses[:, body_ids].clone()
        new = old + delta
        masses[:, body_ids] = new
        inertias[:, body_ids] = inertias[:, body_ids] * (new / old)[..., None]
        self.robot.root_physx_view.set_masses(masses, env_ids)
        self.robot.root_physx_view.set_inertias(inertias, env_ids)
        check = self.robot.root_physx_view.get_masses()[0, body_ids]
        print(f"[paw mass] foot link masses {old[0].tolist()} -> {check.tolist()} kg; robot {MODEL['mass_kg'] + 2 * delta:.4f} kg", flush=True)
        return MODEL["mass_kg"] + 2 * delta

    def _setup_scene(self):
        self.robot = Articulation(self.cfg.robot)
        from pxr import Usd

        robot_path = "/World/envs/env_0/Robot"
        for prim in Usd.PrimRange(self.scene.stage.GetPrimAtPath(robot_path)):
            if prim.IsInstance() and prim.GetName() == "collisions":
                prim.SetInstanceable(False)
        sim_utils.modify_collision_properties(
            robot_path, sim_utils.CollisionPropertiesCfg(contact_offset=0.001, rest_offset=0.0),
        )
        self.contacts = ContactSensor(ContactSensorCfg(
            prim_path="/World/envs/env_.*/Robot/.*", history_length=2, track_air_time=True,
        ))
        # The floor must cover every environment: 1024 robots at the home scene's 5 m spacing span ~160 m,
        # and robots beyond a fixed 100 m floor fell into the void within 7 steps.
        side = math.ceil(math.sqrt(self.cfg.scene.num_envs)) * self.cfg.scene.env_spacing + 20.0
        floor = sim_utils.CuboidCfg(
            size=(max(100.0, side), max(100.0, side), 0.1),
            collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=0.001, rest_offset=0.0),
            physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=0.8, dynamic_friction=0.7),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.18, 0.22, 0.27), roughness=0.9),
        )
        floor.func("/World/floor", floor, translation=(0.0, 0.0, -0.05))
        if self.cfg.scene_layout == "home":
            from .home import build_home

            build_home("/World/envs/env_0/Home", carpet=self.cfg.carpet)
        bumps = self.cfg.floor_bumps
        if bumps and (not self.cfg.evaluation or bumps.get("evaluation")):
            if self.cfg.scene_layout != "home":
                raise ValueError("floor_bumps needs the home scene")
            from .home import build_bumps

            built = build_bumps("/World/envs/env_0/Bumps", bumps, seed=self.cfg.seed or 0)
            print(f"[floor bumps] {built} boxes, the same layout for every robot", flush=True)
        self.scene.clone_environments(copy_from_source=False)
        self.scene.filter_collisions(global_prim_paths=["/World/floor"])
        self.scene.articulations["robot"] = self.robot
        self.scene.sensors["contacts"] = self.contacts
        light = sim_utils.DomeLightCfg(intensity=1500.0, color=(0.9, 0.92, 1.0))
        light.func("/World/Light", light)

    def _pre_physics_step(self, actions):
        if self.randomizing and self.cfg.randomize_disturbances and not self.cfg.sim2real:  # one-step (20 ms) delay
            delayed = torch.where(self.delay_mask[:, None], self.last_raw_actions, actions)
            self.last_raw_actions = actions.clone()
            actions = delayed
        self.previous_actions.copy_(self.actions)
        baseline = self.reference_positions()
        desired = baseline + actions.clamp(-1, 1) * self.scales
        if self.cfg.action_filter:
            desired = self.cfg.action_filter * desired + (1 - self.cfg.action_filter) * self.filtered_targets
            self.filtered_targets = desired.clone()
        limits = self.robot.data.soft_joint_pos_limits[:, self.leg_ids]
        desired = torch.clamp(desired, limits[..., 0], limits[..., 1])
        if self.cfg.knee_min_flex is not None:
            left, right = self.knee_columns
            desired[:, left] = desired[:, left].clamp_min(self.cfg.knee_min_flex)
            desired[:, right] = desired[:, right].clamp_max(-self.cfg.knee_min_flex)
        if self.jitter_steps.any():  # this control step's extra command delay
            self.step_jitter = (torch.rand(self.num_envs, device=self.device) * (self.jitter_steps + 1)).long()
        previous = self.targets[:, self.leg_ids]
        max_change = self.leg_speed_limits * self.step_dt
        self.targets[:, self.leg_ids] = previous + torch.clamp(desired - previous, -max_change, max_change)
        self.actions = (self.targets[:, self.leg_ids] - baseline) / self.scales
        if self.arm_ids:
            self.targets[:, self.arm_ids] = self.arm_positions()
        if self.cfg.command_resample_s and not self.cfg.evaluation:
            self.command_timer += self.step_dt
            due = self.command_timer >= self.cfg.command_resample_s
            if due.any():
                ids = due.nonzero(as_tuple=False).squeeze(-1)
                self.command_timer[ids] = 0
                if self.cfg.steer_commands:
                    self.draw_commands(ids)
                else:
                    speed = 0.04 + (self.cfg.speed - 0.04) * torch.rand(len(ids), device=self.device)
                    stop = torch.rand(len(ids), device=self.device) < self.cfg.stop_probability
                    self.commands[ids, 0] = torch.where(stop, torch.zeros_like(speed), speed)
                    self.draw_steering(ids)
        if self.cfg.push_recovery and not self.cfg.evaluation:
            self.apply_pushes()
        if self.cfg.steer_commands:
            if self.cfg.evaluation:
                self.apply_schedule()
            yaw, _ = self.torso_yaw_pitch()
            error = torch.remainder(self.heading_target - yaw + math.pi, 2 * math.pi) - math.pi
            cap = self.cfg.steer_rate_cap
            hold = (self.cfg.steer_heading_gain * error).clamp(-cap, cap)
            self.commands[:, 2] = torch.where(self.heading_mode, hold, self.commands[:, 2])
            if self.turn_mode.any() and self.cfg.smooth_turns and self.cfg.turn_style == "steps":
                self.turn_elapsed += self.step_dt
                total = torch.remainder(self.heading_target - self.turn_start + math.pi, 2 * math.pi) - math.pi
                size, first, later = total.abs(), math.radians(30.0), math.radians(self.cfg.turn_step_deg)
                window = (self.turn_elapsed - 0.02 * self.cfg.gait_period) / (0.5 * self.cfg.gait_period)
                k = window.floor().clamp_min(0)
                cumulative = lambda n: torch.where(n < 1, torch.zeros_like(size), torch.minimum(size, first + later * (n - 1)))
                frac = (window - window.floor()).clamp(0, 1) * (window >= 0).float()
                smooth = 10 * frac**3 - 15 * frac**4 + 6 * frac**5
                done_angle = cumulative(k) + (cumulative(k + 1) - cumulative(k)) * smooth
                reference = self.turn_start + torch.sign(total) * done_angle
                reference_error = torch.remainder(reference - yaw + math.pi, 2 * math.pi) - math.pi
                self.turn_reference_error = reference_error
                finished = cumulative(k) >= size - 1e-4
                self.turn_done |= self.turn_mode & finished & (error.abs() < math.radians(self.cfg.turn_settle_deg))
                cap = self.cfg.turn_command_cap
                turn = torch.where(self.turn_done, torch.zeros_like(error), (3.0 * error).clamp(-cap, cap))
                self.commands[:, 2] = torch.where(self.turn_mode, turn, self.commands[:, 2])
                self.turn_error = error
            elif self.turn_mode.any() and self.cfg.smooth_turns:
                self.turn_elapsed += self.step_dt
                total = torch.remainder(self.heading_target - self.turn_start + math.pi, 2 * math.pi) - math.pi
                if self.cfg.turn_style == "quick":
                    steps = torch.ceil(total.abs() / math.radians(40.0)).clamp_min(1)
                    duration = steps * 0.5 * self.cfg.gait_period + 0.15
                else:
                    duration = (1.875 * total.abs() / self.cfg.turn_peak_rate).clamp_min(0.6)
                s = (self.turn_elapsed / duration).clamp(0, 1)
                reference = self.turn_start + total * (10 * s**3 - 15 * s**4 + 6 * s**5)
                reference_rate = total / duration * (30 * s**2 - 60 * s**3 + 30 * s**4) * (s < 1).float()
                reference_error = torch.remainder(reference - yaw + math.pi, 2 * math.pi) - math.pi
                self.turn_reference_error = reference_error
                self.turn_done |= self.turn_mode & (s >= 1) & (error.abs() < math.radians(3.0))
                cap = self.cfg.turn_command_cap if self.cfg.turn_style == "quick" else 1.2
                gain = 3.0 if self.cfg.turn_style == "quick" else 2.0
                turn = torch.where(self.turn_done, torch.zeros_like(error),
                                   (reference_rate + gain * reference_error).clamp(-cap, cap))
                self.commands[:, 2] = torch.where(self.turn_mode, turn, self.commands[:, 2])
                self.turn_error = error
            elif self.turn_mode.any():
                self.turn_done |= self.turn_mode & (error.abs() < math.radians(3.0))
                turn = torch.where(self.turn_done, torch.zeros_like(error), (2.0 * error).clamp(-1.2, 1.2))
                self.commands[:, 2] = torch.where(self.turn_mode, turn, self.commands[:, 2])
                self.turn_error = error
        if self.cfg.heading_hold:
            yaw, _ = self.torso_yaw_pitch()
            error = torch.remainder(-yaw + math.pi, 2 * math.pi) - math.pi  # target heading 0 (spawn)
            cap = self.cfg.heading_rate_cap
            self.commands[:, 2] = (self.cfg.heading_gain * error).clamp(-cap, cap)
        if self.cfg.lateral_hold:
            offset = self.robot.data.root_pos_w[:, 1] - self.scene.env_origins[:, 1]
            cap = self.cfg.lateral_speed_cap
            self.commands[:, 1] = (-self.cfg.lateral_gain * offset).clamp(-cap, cap) * (self.commands[:, 0] > 0.005)
        if self.cfg.head_stabilization:
            self.targets[:, self.neck_ids] = self.head_targets()

    def align_turn_phase(self, ids, angle):
        """turn_style="quick": put the gait clock just before the turning-side foot's swing (left 0.10, right 0.60)."""
        if not (self.cfg.smooth_turns and self.cfg.turn_style in ("quick", "steps")) or len(ids) == 0:
            return
        now = self.episode_length_buf[ids] * self.step_dt / self.cfg.gait_period
        desired = torch.where(angle > 0, torch.full_like(now, 0.08), torch.full_like(now, 0.58))
        self.phase_offsets[ids] = torch.remainder(desired - now, 1.0)

    def apply_pushes(self):
        """push_recovery: kick robots whose countdown ran out (instant horizontal torso velocity change)."""
        self.since_push += self.step_dt
        self.push_countdown -= self.step_dt
        ids = (self.push_countdown <= 0).nonzero(as_tuple=False).squeeze(-1)
        if len(ids) == 0:
            return
        low, high = self.cfg.push_interval_s
        self.push_countdown[ids] = low + (high - low) * torch.rand(len(ids), device=self.device)
        angle = 2 * math.pi * torch.rand(len(ids), device=self.device)
        high = torch.full((len(ids),), self.cfg.push_max, device=self.device)
        if self.cfg.push_walk_max is not None:
            high = torch.where(self.stepping()[ids], torch.full_like(high, self.cfg.push_walk_max), high)
        size = 0.05 + (high - 0.05).clamp_min(0) * torch.rand(len(ids), device=self.device)
        velocity = self.robot.data.root_vel_w[ids].clone()
        velocity[:, 0] += size * angle.cos()
        velocity[:, 1] += size * angle.sin()
        self.robot.write_root_velocity_to_sim(velocity, ids)
        self.since_push[ids] = 0

    def stepping(self):
        """Robots that should step: walking, or (steer_commands) turning in place."""
        active = self.commands[:, 0] > 0.005
        if self.cfg.steer_commands:
            active |= self.commands[:, 2].abs() > 0.05
        return active

    def draw_commands(self, ids, reset=False):
        """steer_commands: draw stop / turn in place / walk with heading hold / walk while turning."""
        n = len(ids)
        if n == 0:
            return
        rand = lambda: torch.rand(n, device=self.device)
        sign = torch.where(rand() < 0.5, -1.0, 1.0)
        kind = rand()
        speed = 0.04 + (self.cfg.speed - 0.04) * rand()
        stop, in_place, hold = kind < 0.15, (kind >= 0.15) & (kind < 0.35), (kind >= 0.35) & (kind < 0.75)
        turning = kind >= 0.75
        if reset:  # half the resets walk straight from the spawn heading, toward the rug
            straight = rand() < 0.5
            stop, in_place, turning = stop & ~straight, in_place & ~straight, turning & ~straight
            hold = hold | straight
            speed = torch.where(straight, torch.full_like(speed, self.cfg.speed), speed)
        self.commands[ids] = 0
        self.commands[ids, 0] = speed * (hold | turning)
        self.commands[ids, 2] = sign * (in_place * (0.15 + 0.25 * rand()) + turning * (0.1 + 0.3 * rand()))
        if reset:  # spawn heading is 0; the pose buffers are stale inside _reset_idx
            self.heading_target[ids] = 0
        else:
            yaw, _ = self.torso_yaw_pitch()
            new_heading = rand() < 0.33
            self.heading_target[ids] = yaw[ids] + new_heading * (rand() * 2 - 1) * (math.pi / 3)
        self.heading_mode[ids] = hold
        self.turn_mode[ids] = False
        self.turn_done[ids] = False
        if self.cfg.turn_by_angle and not reset:
            by_angle = in_place & (rand() < 0.6)
            if by_angle.any():
                sub = ids[by_angle]
                yaw, _ = self.torso_yaw_pitch()
                low, high = (math.radians(a) for a in self.cfg.turn_angle_range)
                angle = sign[by_angle] * (low + (high - low) * torch.rand(len(sub), device=self.device))
                if self.cfg.turn_angles_deg:
                    choices = torch.tensor([math.radians(a) for a in self.cfg.turn_angles_deg], device=self.device)
                    discrete = sign[by_angle] * choices[torch.randint(len(choices), (len(sub),), device=self.device)]
                    mixed = tuple(self.cfg.turn_angle_range) != (20.0, 100.0)
                    pick = torch.rand(len(sub), device=self.device) < 0.5 if mixed else torch.ones(len(sub), dtype=torch.bool, device=self.device)
                    angle = torch.where(pick, discrete, angle)
                self.heading_target[sub] = yaw[sub] + angle
                self.turn_mode[sub] = True
                self.turn_start[sub] = yaw[sub]
                self.turn_elapsed[sub] = 0
                self.align_turn_phase(sub, angle)
                self.commands[sub, 2] = 0.0 if self.cfg.smooth_turns else (2.0 * angle).clamp(-1.2, 1.2)
                self.command_timer[sub] = -2.0  # 5 s to turn and settle

    def apply_schedule(self):
        t = self.episode_length_buf * self.step_dt
        schedule = self.cfg.command_schedule or [[0.0, self.cfg.speed, None]]
        starts = torch.tensor([float(row[0]) for row in schedule], device=self.device)
        index = (t[:, None] >= starts[None]).sum(dim=-1).clamp_min(1) - 1
        changed = index != self.schedule_index
        if not changed.any():
            return
        self.schedule_index = index
        forward = torch.tensor([float(row[1]) for row in schedule], device=self.device)[index]
        turn_deg = [float(row[2].split(":")[1]) if isinstance(row[2], str) else 0.0 for row in schedule]
        rate = torch.tensor([0.0 if row[2] is None or isinstance(row[2], str) else float(row[2]) for row in schedule], device=self.device)[index]
        holding = torch.tensor([row[2] is None for row in schedule], device=self.device)[index]
        turning = torch.tensor([isinstance(row[2], str) for row in schedule], device=self.device)[index]
        offset = torch.tensor([math.radians(d) for d in turn_deg], device=self.device)[index]
        yaw, _ = self.torso_yaw_pitch()
        yaw = torch.where(t < 1e-6, torch.zeros_like(yaw), yaw)  # spawn heading at the first step
        self.commands[changed, 0] = forward[changed]
        self.commands[changed, 1] = 0
        self.commands[changed, 2] = rate[changed]
        self.heading_target[changed] = yaw[changed] + self.cfg.heading_trim + offset[changed]
        self.heading_mode[changed] = holding[changed]
        self.turn_mode[changed] = turning[changed]
        self.turn_done[changed] = False
        self.turn_start[changed] = yaw[changed]
        self.turn_elapsed[changed] = 0
        started = (changed & turning).nonzero(as_tuple=False).squeeze(-1)
        self.align_turn_phase(started, offset[started])

    def draw_steering(self, ids):
        self.commands[ids, 1:] = 0
        if not self.cfg.omni_commands or self.cfg.evaluation:
            return
        n = len(ids)
        walking = (self.commands[ids, 0] > 0.005) & (torch.rand(n, device=self.device) < 0.5)
        self.commands[ids, 1] = (torch.rand(n, device=self.device) * 2 - 1) * 0.04 * walking
        self.commands[ids, 2] = (torch.rand(n, device=self.device) * 2 - 1) * 0.3 * walking

    def torso_yaw_pitch(self):
        q = self.robot.data.root_quat_w  # w, x, y, z
        yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2].square() + q[:, 3].square()))
        pitch = torch.asin(self.robot.data.projected_gravity_b[:, 0].clamp(-1, 1))  # + = nose down
        return yaw, pitch

    def head_targets(self):
        if self.cfg.head_controller == "smooth":
            return self.smooth_head_targets()
        yaw, pitch = self.torso_yaw_pitch()
        wrap = lambda a: torch.remainder(a + math.pi, 2 * math.pi) - math.pi
        alpha = self.step_dt / 1.0  # ~1 s smoothing: cancel step wobble, follow real turns
        self.heading_ref = wrap(self.heading_ref + alpha * wrap(yaw - self.heading_ref))
        # Head world yaw = torso yaw + sign * q_yaw; head world pitch = torso pitch + sign * q_pitch.
        parts = [-wrap(yaw - self.heading_ref), -pitch]
        if self.cfg.steer_commands:  # cancel the 1 s smoothing lag and look ~0.3 s into the turn
            parts[0] = parts[0] + 1.3 * self.commands[:, 2]
        if self.cfg.head_style == "waddle":
            gravity = self.robot.data.projected_gravity_b
            roll = torch.atan2(-gravity[:, 1], -gravity[:, 2])  # + = leaning onto the left side
            stepping = self.stepping().float()
            nod = math.radians(self.cfg.head_nod_deg) * 0.5 * (1 - torch.cos(4 * math.pi * self.phase()))
            parts[0] = parts[0] + self.cfg.head_waddle_yaw * roll * stepping
            parts[1] = parts[1] + nod * stepping  # + = nose down (same sign as torso pitch)
        if self.cfg.neck_roll:
            gravity = self.robot.data.projected_gravity_b
            parts.append(-torch.atan2(-gravity[:, 1], -gravity[:, 2]))  # cancel torso roll
        desired = torch.stack(parts, dim=-1) / self.neck_signs
        return torch.clamp(desired, self.neck_limits[:, 0], self.neck_limits[:, 1])

    def smooth_head_targets(self):
        """head_controller="smooth": neck yaw + pitch targets that move like a head, not a gimbal."""
        dt = self.step_dt
        yaw, pitch = self.torso_yaw_pitch()
        wrap = lambda a: torch.remainder(a + math.pi, 2 * math.pi) - math.pi
        self.heading_ref = wrap(self.heading_ref + (dt / 0.5) * wrap(yaw - self.heading_ref))
        wobble = wrap(yaw - self.heading_ref)
        # Gaze lead: toward the target heading when turning by an angle, else 0.5 s along the commanded turn.
        lead = 0.5 * self.commands[:, 2]
        if self.cfg.turn_by_angle and self.turn_mode.any():
            error = getattr(self, "turn_error", torch.zeros_like(lead))
            lead = torch.where(self.turn_mode & ~self.turn_done, 0.7 * error, lead)
        self.head_lead += (dt / 0.25) * (lead - self.head_lead)
        cap = self.cfg.head_yaw_cap
        goal_yaw = (-self.cfg.head_cancel * wobble + self.head_lead).clamp(-cap, cap)
        # Pitch stays a full, unfiltered counter-pitch as in v1: the head is ~14% of the robot's mass and the
        # policies were trained with it as a balance aid (partial or lagged pitch made the torso lean 7-12 deg
        # forward instead of 4-6 and tip over at the start). v1 pitch was already gentle (p95 0.5 rad/s).
        goal_pitch = -pitch
        self.head_step_weight += (dt / 0.3) * (self.stepping().float() - self.head_step_weight)
        if self.cfg.head_style == "waddle":
            gravity = self.robot.data.projected_gravity_b
            roll = torch.atan2(-gravity[:, 1], -gravity[:, 2])  # + = leaning onto the left side
            nod = math.radians(self.cfg.head_nod_deg) * 0.5 * (1 - torch.cos(4 * math.pi * self.phase()))
            goal_yaw = (goal_yaw + self.cfg.head_waddle_yaw * roll * self.head_step_weight).clamp(-cap, cap)
            goal_pitch = goal_pitch + nod * self.head_step_weight
        # Yaw only: critically damped 2nd-order filter with a speed limit.
        omega = 2 * math.pi * self.cfg.head_bandwidth_hz
        acceleration = omega * omega * (goal_yaw - self.head_position[:, 0]) - 2 * omega * self.head_velocity[:, 0]
        self.head_velocity[:, 0] = (self.head_velocity[:, 0] + acceleration * dt).clamp(-self.cfg.head_rate_limit, self.cfg.head_rate_limit)
        self.head_position[:, 0] = self.head_position[:, 0] + self.head_velocity[:, 0] * dt
        self.head_position[:, 1] = goal_pitch
        desired = self.head_position / self.neck_signs[:2]
        return torch.clamp(desired, self.neck_limits[:2, 0], self.neck_limits[:2, 1])

    def arm_positions(self):
        neutral = self.robot.data.default_joint_pos[:, self.arm_ids]
        if self.arm_amplitude == 0:
            return neutral
        if self.cfg.natural_arms:
            # Arm i follows the opposite foot (gait offsets: left foot 0.10, right foot 0.60): back when that
            # foot starts its swing, forward as it lands.
            phase = self.phase()
            opposite_swing_start = torch.tensor([0.60, 0.10], device=self.device)
            wave = -torch.cos(2 * math.pi * (phase[:, None] - opposite_swing_start))
            # Ease only the swing envelope in/out (~0.2 s) when starting or stopping; filtering the oscillation
            # itself would act as a low-pass and halve the swing at the gait frequency.
            scale = (self.commands[:, :1] / 0.1).clamp(0, 1)
            alpha = self.step_dt / 0.2
            self.arm_offsets = self.arm_offsets + alpha * (scale.expand_as(self.arm_offsets) - self.arm_offsets)
            signs = torch.as_tensor(self.arm_signs, device=self.device, dtype=wave.dtype)
            return neutral + self.arm_amplitude * wave * self.arm_offsets * signs
        swing = arm_swing_targets(self.phase(), self.commands[:, 0], self.cfg.gait_period, self.arm_amplitude, self.arm_signs)
        ramp = (self.episode_length_buf * self.step_dt / 2.0).clamp(0, 1)[:, None]  # same 2 s ramp as the reference
        return neutral + swing * ramp

    def reference_positions(self):
        neutral = self.robot.data.default_joint_pos[:, self.leg_ids]
        if self.reference_table is None:
            return neutral
        reference = self.reference_values(self.reference_table)
        ramp = (self.episode_length_buf * self.step_dt / 2.0).clamp(0, 1)[:, None]
        reference = torch.lerp(neutral, reference, ramp)
        return torch.where(self.commands[:, :1] > 0.005, reference, neutral)

    def reference_values(self, table):
        coordinate = self.phase() * len(table)
        index = coordinate.long() % len(table)
        fraction = (coordinate - coordinate.floor())[:, None]
        return torch.lerp(table[index], table[(index + 1) % len(table)], fraction)

    def _apply_action(self):
        # The motor holds its own (miscalibrated) zero: a target means true angle = target - offset. Commands reach
        # the motors latency_steps physics steps late.
        commanded = self.targets - self.joint_offsets
        if self.history_stale.any():  # just reset (subclasses may set their own start pose): no older commands
            self.target_history[:, self.history_stale] = commanded[self.history_stale]
            self.history_stale[:] = False
        self.physics_count += 1
        self.target_history[self.physics_count % self.MAX_LATENCY_STEPS] = commanded
        latency = (self.latency_steps + self.step_jitter).clamp_max(self.MAX_LATENCY_STEPS - 1)
        # A command, once applied, is never replaced by an older one (the delay can shrink, not run backwards).
        self.applied_count = torch.maximum(self.applied_count, self.physics_count - latency)
        slot = torch.remainder(self.applied_count, self.MAX_LATENCY_STEPS)
        self.robot.set_joint_position_target(self.target_history[slot, self.env_index])

    def phase(self):
        phase = self.episode_length_buf * self.step_dt / self.cfg.gait_period + self.phase_offsets
        return torch.remainder(phase, 1.0)

    def foot_corners_world(self):
        rotations = self.robot.data.body_quat_w[:, self.foot_ids, None, :].expand(-1, -1, 8, -1)
        corners = self.corner_offsets[None].expand(self.num_envs, -1, -1, -1)
        world = quat_apply(rotations.reshape(-1, 4), corners.reshape(-1, 3)).reshape(self.num_envs, 2, 8, 3)
        world += self.robot.data.body_pos_w[:, self.foot_ids, None, :]
        return world

    def foot_state(self):
        forces = self.contacts.data.net_forces_w[:, self.contact_foot_ids]
        contacts = torch.linalg.vector_norm(forces, dim=-1) > 0.3
        world = self.foot_corners_world()
        heights = world[..., 2].min(dim=-1).values
        return contacts, heights

    def _get_observations(self):
        phase = self.phase() * (2 * math.pi)
        clock = torch.stack((phase.sin(), phase.cos()), dim=-1)
        if self.reference_table is not None:
            clock *= (self.episode_length_buf * self.step_dt / 2.0).clamp(0, 1)[:, None]
        clock = torch.where(self.stepping()[:, None], clock, torch.zeros_like(clock))
        parts = [
            self.robot.data.root_ang_vel_b * 0.25,
            self.robot.data.projected_gravity_b,
            # steer_commands: yaw rate x1 (not x10) so a 0.4 rad/s turn is not a far out-of-range input
            self.commands * (self.command_obs_scale if self.cfg.steer_commands else 10),
            self.robot.data.joint_pos[:, self.obs_ids] - self.robot.data.default_joint_pos[:, self.obs_ids],
            self.robot.data.joint_vel[:, self.obs_ids] * 0.25,
            self.actions,
            clock,
        ]
        clean = torch.cat(parts, dim=-1)  # the critic sees the true state
        # What the robot's sensors report: IMU mounted slightly tilted with a gyro bias, joints with zero offsets.
        parts[0] = (quat_apply_inverse(self.imu_quat, self.robot.data.root_ang_vel_b) + self.gyro_bias) * 0.25
        parts[1] = quat_apply_inverse(self.imu_quat, self.imu_attitude())
        parts[3] = parts[3] + self.joint_offsets[:, self.obs_ids]
        policy = torch.cat(parts, dim=-1)
        if self.sensor_noise:
            # ang vel (3), gravity (3), commands (3), joint pos (12), joint vel (12), actions (10), clock (2)
            scale = torch.tensor([0.05] * 3 + [0.03] * 3 + [0.0] * 3 + [0.01] * 12 + [0.15] * 12 + [0.0] * 12,
                                 device=self.device)
            policy = policy + (torch.rand_like(policy) * 2 - 1) * scale * self.noise_gain[:, None]
        if self.stale_probability.any():  # a missed read: the IMU and joint readings of the step before
            stale = (torch.rand(self.num_envs, device=self.device) < self.stale_probability) & (self.episode_length_buf > 0)
            if self.last_policy_obs is not None and stale.any():
                joints = len(self.obs_ids)
                sensed = torch.zeros(policy.shape[1], dtype=torch.bool, device=self.device)
                sensed[:6] = True
                sensed[9:9 + 2 * joints] = True
                policy = torch.where(stale[:, None] & sensed, self.last_policy_obs, policy)
            self.last_policy_obs = policy.clone()
        contacts, heights = self.foot_state()
        critic = torch.cat([
            clean, self.robot.data.root_lin_vel_b,
            self.robot.data.root_pos_w[:, 2:3], contacts.float(), heights,
            self.robot.data.applied_torque[:, self.leg_ids],
        ], dim=-1)
        return {"policy": policy, "critic": critic}

    def imu_attitude(self):
        """Gravity in the torso frame as the robot's IMU reports it (exact where imu_gain is 0)."""
        true = self.robot.data.projected_gravity_b
        if not (self.imu_gain > 0).any():
            return true
        velocity = self.robot.data.root_lin_vel_w
        fresh = self.imu_fresh > 0  # just reset (the velocity buffer may still hold the old episode's)
        acceleration = (velocity - self.imu_previous_velocity) / self.step_dt
        self.imu_previous_velocity = velocity.clone()
        gravity_w = torch.tensor([0.0, 0.0, -9.81], device=self.device)
        # The accelerometer feels gravity minus the torso's acceleration; its direction is the gravity estimate.
        felt = quat_apply_inverse(self.robot.data.root_quat_w, gravity_w - acceleration)
        felt = felt / felt.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        rate = self.robot.data.root_ang_vel_b + quat_apply(self.imu_quat, self.gyro_bias)  # what the gyro reports
        predicted = self.imu_gravity - self.step_dt * torch.cross(rate, self.imu_gravity, dim=-1)
        predicted = predicted / predicted.norm(dim=-1, keepdim=True)
        gain = self.imu_gain[:, None]
        estimate = (1 - gain) * predicted + gain * felt
        estimate = estimate / estimate.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        estimate = torch.where(fresh[:, None], true, estimate)  # just reset: start from the truth
        self.imu_gravity = estimate
        self.imu_fresh = (self.imu_fresh - 1).clamp_min(0)
        return torch.where((self.imu_gain > 0)[:, None], estimate, true)

    def _get_dones(self):
        height = self.robot.data.root_pos_w[:, 2]
        upright = -self.robot.data.projected_gravity_b[:, 2]
        nonfoot_force = self.contacts.data.net_forces_w[:, self.nonfoot_ids].norm(dim=-1).max(dim=-1).values
        invalid = ~torch.isfinite(self.robot.data.root_state_w).all(dim=-1)
        invalid |= ~torch.isfinite(self.robot.data.joint_pos).all(dim=-1)
        if self.cfg.relaxed_termination:
            fallen = (height < 0.08) | (upright < 0.26) | (nonfoot_force > 2.0) | invalid
        else:
            fallen = (height < 0.10) | (upright < 0.707) | (nonfoot_force > 2.0) | invalid
        timeout = self.episode_length_buf >= self.max_episode_length - 1
        self.last_terminal = {
            "position": self.robot.data.root_pos_w.detach().clone(),
            "velocity": self.robot.data.root_lin_vel_b.detach().clone(),
            "fallen": fallen.detach().clone(),
            "quaternion": self.robot.data.root_quat_w.detach().clone(),
            "foot_positions": self.robot.data.body_pos_w[:, self.foot_ids].detach().clone(),
            "joint_velocities": self.robot.data.joint_vel.detach().clone(),
            "torques": self.robot.data.applied_torque.detach().clone(),
            "body_contact_forces": self.contacts.data.net_forces_w.detach().clone(),
        }
        return fallen, timeout

    def _get_rewards(self):
        velocity = self.robot.data.root_lin_vel_b
        angular = self.robot.data.root_ang_vel_b
        gravity = self.robot.data.projected_gravity_b
        contacts, heights = self.foot_state()
        phase = self.phase()
        swing, desired_heights, desired_x = gait_targets(
            phase, self.commands[:, 0], self.cfg.gait_period, self.cfg.foot_clearance,
            self.stepping() if self.cfg.steer_commands else None,
        )
        if self.reference_table is not None and self.cfg.reference_kind == "support":
            ramp = (self.episode_length_buf * self.step_dt / 2.0).clamp(0, 1)[:, None]
            moving = self.commands[:, :1] > 0.005
            desired_heights = self.reference_values(self.reference_heights) * ramp * moving
            desired_x = self.reference_values(self.reference_foot_x) * ramp * moving
            swing = desired_heights > 0.002
        expected_contacts = ~swing
        # Step runs command ~0.1 m/s: a 25 mm/s tolerance gives a standing robot ~1e-7 reward and no gradient.
        speed_tolerance = 0.1 if self.cfg.step_rewards else 0.025
        if self.cfg.tracking_tolerance:
            speed_tolerance = self.cfg.tracking_tolerance
        tracking = torch.exp(-((velocity[:, :2] - self.commands[:, :2]) / speed_tolerance).square().sum(dim=-1))
        yaw = torch.exp(-((angular[:, 2] - self.commands[:, 2]) / self.cfg.yaw_tolerance).square())
        posture = torch.exp(-gravity[:, :2].square().sum(dim=-1) / 0.08)
        contact_match = (contacts == expected_contacts).float().mean(dim=-1)
        clearance = torch.exp(-((heights - desired_heights) / 0.003).square()).mean(dim=-1)
        foot_rotations = self.robot.data.body_quat_w[:, self.foot_ids]
        local_centers = self.corner_offsets.mean(dim=1)[None].expand(self.num_envs, -1, -1)
        centers = self.robot.data.body_pos_w[:, self.foot_ids] + quat_apply(foot_rotations, local_centers)
        relative = quat_apply_inverse(
            self.robot.data.root_quat_w[:, None].expand(-1, 2, -1),
            centers - self.robot.data.root_pos_w[:, None],
        )
        foot_x_error = relative[..., 0] - self.nominal_foot_centers[None, :, 0] - desired_x
        stride = torch.exp(-(foot_x_error / self.cfg.stride_scale).square()).mean(dim=-1)
        slip = (self.robot.data.body_lin_vel_w[:, self.foot_ids, :2].square().sum(dim=-1) * contacts).sum(dim=-1)
        if self.reference_table is not None:
            corners = self.foot_corners_world()
            lowest = corners[..., 2].amin(dim=-1, keepdim=True)
            mask = (corners[..., 2] < lowest + 0.001).float()
            point = (corners * mask[..., None]).sum(dim=-2) / mask.sum(dim=-1, keepdim=True)
            offset = point - self.robot.data.body_com_pos_w[:, self.foot_ids]
            point_velocity = self.robot.data.body_com_lin_vel_w[:, self.foot_ids] + torch.cross(
                self.robot.data.body_com_ang_vel_w[:, self.foot_ids], offset, dim=-1,
            )
            slip = (point_velocity[..., :2].square().sum(dim=-1) * contacts).sum(dim=-1)
        height_error = self.robot.data.root_pos_w[:, 2] - self.stance_height
        terms = {
            "tracking": 3.0 * tracking,
            "yaw": (1.5 if self.cfg.steer_commands else 0.5) * yaw - 2.0 * (angular[:, 2] - self.commands[:, 2]).square(),
            "upright": 0.5 * posture,
            "contact": self.cfg.contact_weight * contact_match,
            "clearance": 2.0 * clearance,
            "stride": self.cfg.stride_weight * stride,
            "height": -100.0 * height_error.square(),
            "vertical": -2.0 * velocity[:, 2].square(),
            "angular": -0.03 * angular[:, :2].square().sum(dim=-1),
            "slip": -200.0 * slip,
            "action_rate": -self.cfg.action_rate_weight * (self.actions - self.previous_actions).square().sum(dim=-1),
            "effort": -0.02 * self.robot.data.applied_torque.square().sum(dim=-1),
            # Observed joints only: the scripted arm swing is not the policy's to penalise (same as v1).
            "pose": -0.05 * (self.robot.data.joint_pos[:, self.obs_ids] - self.robot.data.default_joint_pos[:, self.obs_ids]).square().sum(dim=-1),
        }
        if self.cfg.saturation_penalty > 0:
            # Penalise holding a leg joint near its torque limit (e.g. squeezing the hips against each
            # other to brace). Zero below the threshold, 1 per joint at the limit.
            load = self.robot.data.applied_torque[:, self.leg_ids].abs() / self.leg_effort_limits
            excess = ((load - self.cfg.saturation_threshold) / (1 - self.cfg.saturation_threshold)).clamp_min(0)
            terms["saturation"] = -self.cfg.saturation_penalty * excess.square().sum(dim=-1)
        if self.reference_table is not None:
            terms["reference"] = reference_tracking_reward(
                self.robot.data.joint_pos[:, self.leg_ids], self.reference_positions(), self.cfg.reference_reward_weight,
            )
            terms["slip"] = -30.0 * slip
            terms["clearance"] = 4.0 * (torch.exp(-((heights - desired_heights) / 0.003).square()) * swing).sum(dim=-1)
        if self.cfg.dense_lift_rewards:
            vertical_forces = self.contacts.data.net_forces_w[:, self.contact_foot_ids, 2]
            lift_heights = heights
            if self.cfg.dense_lift_sole_mean:
                lift_heights = self.foot_corners_world()[..., 2].topk(4, dim=-1, largest=False).values.mean(dim=-1)
            lift, unloading = supported_lift_rewards(
                lift_heights, desired_heights, vertical_forces, self.robot_mass * 9.81,
                self.commands[:, 0] > 0.005,
            )
            stable = (-gravity[:, 2] > 0.9) & ~self.reset_terminated
            terms["clearance"] = 4.0 * lift * stable
            terms["unloading"] = 2.0 * unloading * stable
        if self.cfg.natural_rewards:
            standing = (~self.stepping()).float()
            terms["level"] = 1.0 * torch.exp(-gravity[:, :2].square().sum(dim=-1) / 0.0025)  # ~3 deg scale
            terms["sway_rate"] = -0.2 * angular[:, 0].square() - 0.1 * angular[:, 1].square()
            terms["lateral"] = -20.0 * velocity[:, 1].square()
            terms["stand_still"] = -0.05 * self.robot.data.joint_vel[:, self.leg_ids].square().sum(dim=-1) * standing
        if self.cfg.tilt_weight > 0:
            terms["tilt"] = -self.cfg.tilt_weight * gravity[:, :2].square().sum(dim=-1)
        if self.cfg.knee_min_flex is not None:
            left, right = self.knee_columns
            q = self.robot.data.joint_pos[:, self.leg_ids]
            back = (self.cfg.knee_min_flex - q[:, left]).clamp_min(0) + (self.cfg.knee_min_flex + q[:, right]).clamp_min(0)
            terms["knee_back"] = -10.0 * back
        if self.cfg.surge_weight > 0:
            self.surge_average += (self.step_dt / self.cfg.gait_period) * (velocity[:, 0] - self.surge_average)
            terms["surge"] = -self.cfg.surge_weight * (velocity[:, 0] - self.surge_average).square() * self.stepping().float()
        if self.cfg.step_rewards:
            moving = self.stepping().float()
            first = self.contacts.compute_first_contact(self.step_dt)[:, self.contact_foot_ids]
            air = self.contacts.data.last_air_time[:, self.contact_foot_ids]
            # Per touchdown: 3 x (air time - 80 ms), capped at 0.25 s; flickering contacts earn nothing.
            terms["air_time"] = 3.0 * ((air - 0.08).clamp(0.0, 0.25) * first).sum(dim=-1) / self.step_dt * moving
            if self.cfg.bounce_penalty > 0:
                terms["bounce"] = -self.cfg.bounce_penalty * ((air < self.cfg.bounce_air_s).float() * first).sum(dim=-1) / self.step_dt * moving
            if self.cfg.extra_step_penalty > 0:
                local = torch.remainder(phase[:, None] - torch.tensor([0.10, 0.60], device=self.device), 1.0)
                expected = (local > 0.20) & (local < 0.50)  # the clock swing ends at 0.35
                terms["extra_step"] = -self.cfg.extra_step_penalty * (first & ~expected).float().sum(dim=-1) / self.step_dt * moving
            terms["single_support"] = 1.0 * (contacts.sum(dim=-1) == 1).float() * moving
        touchdown, alternating = self.touchdowns.update(
            contacts, heights, self.stepping(), self.reset_terminated,
        )
        if self.cfg.turn_by_angle:
            # Turn by angle: close the heading error fast (instead of matching a yaw rate), with few footsteps.
            error = getattr(self, "turn_error", torch.zeros(self.num_envs, device=self.device)).abs()
            active = self.turn_mode.float()
            if self.cfg.smooth_turns:  # keep the yaw-rate term (the command is now a smooth profile)
                reference_error = self.turn_reference_error.abs()
                terms["turn_heading"] = 2.0 * torch.exp(-(reference_error / 0.1).square()) * active
                if self.cfg.turn_style == "steps":  # the command is the remaining error, not a rate to match
                    terms["yaw"] = terms["yaw"] * (1 - active)
                    terms["turn_heading"] = 3.0 * torch.exp(-(reference_error / 0.1).square()) * active
            else:
                terms["yaw"] = terms["yaw"] * (1 - active)
                terms["turn_heading"] = 2.0 * torch.exp(-(error / 0.15).square()) * active
            touchdowns = self.contacts.compute_first_contact(self.step_dt)[:, self.contact_foot_ids].float().sum(dim=-1)
            terms["turn_steps"] = (-self.cfg.turn_step_penalty * touchdowns / self.step_dt
                                   * (self.turn_mode & ~self.turn_done).float())
        if self.cfg.smooth_turns:
            foot_yaw_rate = self.robot.data.body_ang_vel_w[:, self.foot_ids, 2]
            terms["foot_twist"] = -self.cfg.foot_twist_weight * (foot_yaw_rate.square() * contacts.float()).sum(dim=-1)
            yaw_acceleration = (angular[:, 2] - self.previous_yaw_rate) / self.step_dt
            terms["yaw_accel"] = -self.cfg.yaw_accel_weight * yaw_acceleration.square() * (~self.reset_terminated).float()
            if self.cfg.turn_style in ("quick", "steps"):
                terms["yaw_accel"] = terms["yaw_accel"] * (~self.turn_mode).float()
            self.previous_yaw_rate = angular[:, 2].clone()
        if self.cfg.steer_commands:
            # Drift: per-step sideways/yaw velocity swings with every step; average over ~one gait period
            # and reward tracking the command (1 cm/s and 0.05 rad/s scales).
            current = torch.stack((velocity[:, 1], angular[:, 2]), dim=-1)
            self.drift_average += (self.step_dt / self.cfg.gait_period) * (current - self.drift_average)
            drift_error = self.drift_average - self.commands[:, 1:]
            terms["drift"] = (self.cfg.drift_weight * torch.exp(-(drift_error[:, 0] / self.cfg.drift_lateral_scale).square())
                              + torch.exp(-(drift_error[:, 1] / 0.05).square()))
            if self.cfg.drift_gated:
                terms["drift"] = terms["drift"] * torch.exp(-((velocity[:, 0] - self.commands[:, 0]) / 0.05).square())
            walking = (self.commands[:, 0] > 0.005) & ~self.turn_mode
            if self.cfg.drift_wide_weight > 0:
                terms["drift_wide"] = (self.cfg.drift_wide_weight * torch.exp(-(drift_error[:, 0] / 0.03).square())
                                       * walking.float())
            if self.cfg.walk_turn_weight > 0:
                terms["walk_turn"] = (self.cfg.walk_turn_weight * torch.exp(-(drift_error[:, 1] / 0.15).square())
                                      * walking.float())
        if self.cfg.style_table is not None:
            table = torch.as_tensor(self.cfg.style_table, device=self.device, dtype=torch.float32)
            index = (self.phase() * len(table)).long().clamp(0, len(table) - 1)
            error = (self.robot.data.joint_pos[:, self.leg_ids] - table[index]).square().mean(dim=-1)
            straight = (self.commands[:, 0] >= 0.08) & (self.commands[:, 2].abs() < 0.15) & self.stepping()
            if self.cfg.push_recovery:
                straight &= self.since_push >= self.cfg.push_recovery_s
            terms["style"] = self.cfg.style_weight * torch.exp(-error / self.cfg.style_sigma**2) * straight.float()
        if self.cfg.push_recovery:
            settled = (self.since_push >= self.cfg.push_recovery_s).float()
            for name in ("contact", "clearance", "stride", "pose", "stand_still", "unloading", "air_time",
                         "single_support", "turn_steps", "surge", "bounce", "extra_step"):
                if name in terms:
                    terms[name] = terms[name] * settled
        reward = sum(terms.values()) * self.step_dt - self.reset_terminated.float()
        self.episode_returns += reward
        self.last_metrics = {
            "speed": velocity[:, 0].detach(),
            "contacts": contacts.detach(),
            "sole_heights": heights.detach(),
            "upright": (-gravity[:, 2]).detach(),
            "qualified_touchdowns": touchdown.detach(),
            "alternating_touchdowns": alternating.detach(),
        }
        self.extras["log"] = {f"Reward/{name}": value.mean() for name, value in terms.items()}
        self.extras["log"]["Metrics/forward_speed"] = velocity[:, 0].mean()
        self.extras["log"]["Metrics/sole_clearance"] = heights.max(dim=-1).values.mean()
        self.extras["log"]["Metrics/qualified_touchdowns"] = touchdown.float().sum(dim=-1).mean()
        self.extras["log"]["Metrics/alternating_touchdowns"] = alternating.float().mean()
        return reward

    def draw_robot_errors(self, ids):
        """sim2real: a new set of build errors for these robots (see GomEnvCfg.sim2real)."""
        cfg, count = self.cfg, len(ids)
        rand = lambda *shape: torch.rand(*shape, device=self.device)
        self.joint_offsets[ids] = (rand(count, self.joint_offsets.shape[1]) * 2 - 1) * math.radians(cfg.joint_offset_deg)
        tilt = rand(count) * math.radians(cfg.imu_tilt_deg)
        direction = rand(count) * 2 * math.pi
        axis = torch.stack((direction.cos(), direction.sin(), torch.zeros_like(direction)), dim=-1)
        self.imu_quat[ids] = quat_from_angle_axis(tilt, axis)
        self.gyro_bias[ids] = (rand(count, 3) * 2 - 1) * cfg.gyro_bias
        low, high = (round(ms / (1000 * self.physics_dt)) for ms in cfg.latency_ms)
        if not 0 <= low <= high < self.MAX_LATENCY_STEPS:
            raise ValueError(f"latency_ms must be within 0-{(self.MAX_LATENCY_STEPS - 1) * 1000 * self.physics_dt:g} ms")
        self.latency_steps[ids] = torch.randint(low, high + 1, (count,), device=self.device)
        jitter = round(cfg.latency_jitter_ms / (1000 * self.physics_dt))
        self.jitter_steps[ids] = torch.randint(0, jitter + 1, (count,), device=self.device)
        self.stale_probability[ids] = rand(count) * cfg.stale_read_probability
        if cfg.imu_filter_gain is not None:
            low, high = cfg.imu_filter_gain
            if not 0 < low <= high <= 1:
                raise ValueError("imu_filter_gain must be within (0, 1]")
            self.imu_gain[ids] = low + (high - low) * rand(count)

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        self.touchdowns.reset(env_ids)
        positions = self.robot.data.default_joint_pos[env_ids].clone()
        if not self.cfg.evaluation:
            positions += (torch.rand_like(positions) - 0.5) * 0.01
        velocities = torch.zeros_like(positions)
        root = self.robot.data.default_root_state[env_ids].clone()
        root[:, :3] += self.scene.env_origins[env_ids]
        self.robot.write_root_pose_to_sim(root[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(root[:, 7:], env_ids)
        if self.randomizing and self.cfg.sim2real:
            self.draw_robot_errors(env_ids)
        true_positions = positions - self.joint_offsets[env_ids]  # the motors hold the targets in their own frame
        self.robot.write_joint_state_to_sim(true_positions, velocities, env_ids=env_ids)
        self.targets[env_ids] = positions
        self.history_stale[env_ids] = True
        self.step_jitter[env_ids] = 0
        self.imu_fresh[env_ids] = 2
        self.robot.set_joint_position_target(true_positions, env_ids=env_ids)
        self.actions[env_ids] = 0
        self.previous_actions[env_ids] = 0
        self.commands[env_ids] = 0
        if self.cfg.task == "walk":
            self.commands[env_ids, 0] = self.cfg.speed
            if not self.cfg.evaluation:
                standing = torch.rand(len(env_ids), device=self.device) < 0.15
                self.commands[env_ids[standing], 0] = 0
        self.draw_steering(env_ids)
        self.heading_mode[env_ids] = False
        self.turn_mode[env_ids] = False
        self.turn_done[env_ids] = False
        self.heading_target[env_ids] = 0
        self.turn_start[env_ids] = 0
        self.turn_elapsed[env_ids] = 0
        self.turn_reference_error[env_ids] = 0
        self.previous_yaw_rate[env_ids] = 0
        self.drift_average[env_ids] = 0
        self.surge_average[env_ids] = 0
        self.schedule_index[env_ids] = -1
        if self.cfg.steer_commands and self.cfg.task == "walk" and not self.cfg.evaluation:
            self.draw_commands(env_ids, reset=True)
        self.phase_offsets[env_ids] = 0
        self.heading_ref[env_ids] = 0
        self.head_position[env_ids] = 0
        self.head_velocity[env_ids] = 0
        self.head_step_weight[env_ids] = 0
        self.head_lead[env_ids] = 0
        self.filtered_targets[env_ids] = positions[:, self.leg_ids]
        self.arm_offsets[env_ids] = 0
        self.last_raw_actions[env_ids] = 0
        if self.randomizing:
            self.delay_mask[env_ids] = torch.rand(len(env_ids), device=self.device) < 0.5
        self.command_timer[env_ids] = 0
        self.since_push[env_ids] = 1e3
        low, high = self.cfg.push_interval_s
        self.push_countdown[env_ids] = low + (high - low) * torch.rand(len(env_ids), device=self.device)
        self.episode_returns[env_ids] = 0
