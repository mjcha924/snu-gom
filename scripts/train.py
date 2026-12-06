"""Train a small SNU-GOM PPO policy in headless Isaac Sim."""

import argparse
from datetime import datetime
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import subprocess
import shutil
import time

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime
from snu_gom_walk.bam import add_bam_arguments, bam_settings, provenance


def source_hashes():
    return {
        str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted((ROOT / "snu_gom_walk").glob("*.py"))
    }


def main():
    kit_args = configure_runtime("training")
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser()
    parser.add_argument("--task", choices=["stand", "walk", "getup", "crouch", "sitstand", "fall"], default="walk")
    parser.add_argument("--floor-starts", action="store_true", help="sitstand: also start lying on the back, belly and sides (staged)")
    parser.add_argument("--fall-weights", type=json.loads, help='fall: reward weights as JSON, e.g. {"head_touch": 3, "motor_torque": 2}')
    parser.add_argument("--sit-mode", choices=["both", "sit", "stand"], default="both",
                        help="sitstand: one policy for both commands, or a sit-down-only / stand-up-only policy")
    parser.add_argument("--penalty-start", type=int, default=500, help="sitstand: iteration where action-rate/torque penalties start ramping in")
    parser.add_argument("--crouch-max-drop", type=float, default=0.06, help="crouch: deepest commanded body drop in metres")
    parser.add_argument("--getup-curriculum", action="store_true", help="getup: reverse curriculum from mid-fall tilts to lying")
    parser.add_argument("--getup-advance", type=float, default=0.5, help="getup curriculum: success rate needed to raise the tilt level")
    parser.add_argument("--getup-strong", action="store_true", help="getup: near-datasheet stall torques (XC330 0.8, XL330 0.45 N·m)")
    parser.add_argument("--num-envs", type=int, default=64)
    parser.add_argument("--iterations", type=int, default=20)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--scene", choices=["flat", "home"], default="flat")
    parser.add_argument("--speed", type=float, default=0.025)
    parser.add_argument("--gait-period", type=float, default=2.4)
    parser.add_argument("--reference", action="store_true")
    parser.add_argument("--reference-weight", type=float, default=3.0)
    parser.add_argument("--support-reference", action="store_true")
    parser.add_argument("--dense-lift", action="store_true")
    parser.add_argument("--lift-sole-mean", action="store_true",
                        help="dense-lift: credit partial heel/toe lifts (mean of the 4 lowest sole corners)")
    parser.add_argument("--short-support", action="store_true")
    parser.add_argument("--arm-swing", type=float, default=0.25, help="v2 scripted shoulder swing amplitude (rad); 0 holds the arms")
    # Guided experiments (defaults reproduce the original baseline).
    parser.add_argument("--stance-knee", type=float, default=0.30, help="neutral knee bend (rad); hip/ankle pitch follow at half")
    parser.add_argument("--init-std", type=float, default=0.3, help="initial PPO action std (exploration)")
    parser.add_argument("--entropy-coef", type=float, default=0.005, help="PPO entropy bonus; 0 lets exploration shrink")
    parser.add_argument("--saturation-penalty", type=float, default=0.0, help="weight on leg torque above 80%% of its limit")
    parser.add_argument("--xc330-effort", type=float, help="sim-only effort limit (N·m) for the XC330-M288-T joints (hip pitch, knee)")
    parser.add_argument("--paw-mass", type=float, help="sim-only paw shell mass per foot in kg (CAD estimate 0.092)")
    parser.add_argument("--paw-collision", choices=["box", "mesh"], default="box", help="foot sole collision: URDF box or paw mesh hull")
    parser.add_argument("--rocker-radius", type=float, help="with --paw-collision mesh: rocker sole radius across the width (m)")
    parser.add_argument("--hip-pitch-shift", type=float, help="move hip pitch joints sideways (m; -0.006 = v1 short green link spacing)")
    parser.add_argument("--datasheet-speed", action="store_true",
                        help="sim-only leg speed limits near datasheet under load: XL330 6.0, XC330 4.5 rad/s (provisional: 1.0)")
    parser.add_argument("--relaxed-termination", action="store_true", help="end episodes only on non-foot contact, base < 8 cm or tilt > 75 deg")
    parser.add_argument("--step-rewards", action="store_true", help="reward foot air time at touchdown and single support")
    parser.add_argument("--foot-clearance", type=float, help="swing sole height target (m) for the gait-clock rewards")
    parser.add_argument("--tilt-weight", type=float, default=0.0, help="quadratic torso tilt penalty weight (x tilt^2, rad); 0 = off")
    parser.add_argument("--knee-min-flex", type=float, help="keep both knees at least this far (rad) on their natural bending side")
    parser.add_argument("--bounce-penalty", type=float, default=0.0, help="penalty per touchdown after less than 0.1 s in the air (double taps)")
    parser.add_argument("--bounce-air", type=float, default=0.1, help="--bounce-penalty: air time (s) below which a touchdown counts")
    parser.add_argument("--contact-weight", type=float, default=2.0, help="reward for contacts matching the gait clock")
    parser.add_argument("--extra-step-penalty", type=float, default=0.0, help="penalty per touchdown away from the clock's landing time")
    parser.add_argument("--surge-weight", type=float, default=0.0, help="penalty on forward speed varying within a gait cycle")
    parser.add_argument("--stride-scale", type=float, default=0.015, help="stride reward scale (m)")
    parser.add_argument("--stride-weight", type=float, default=2.0)
    parser.add_argument("--foot-mass-range", type=float, nargs=2, metavar=("LOW", "HIGH"), help="with --randomize: extra foot mass (kg)")
    parser.add_argument("--mirror-loss", type=float, default=0.0, help="left-right symmetry loss weight (0 = off)")
    parser.add_argument("--natural-rewards", action="store_true", help="level torso, low roll/pitch rate and sideways velocity, still when stopped")
    parser.add_argument("--head-stabilization", action="store_true", help="neck counters torso pitch and heading wobble (scripted)")
    parser.add_argument("--command-resample", type=float, help="seconds between new forward commands during training (includes stops)")
    parser.add_argument("--stop-probability", type=float, default=0.3)
    parser.add_argument("--natural-arms", action="store_true", help="sinusoidal speed-scaled shoulder swing, 6 rad/s shoulder limit")
    parser.add_argument("--carpet", action="store_true", help="home scene: real 6 mm rug collider with carpet friction (1.0/0.9) and soft pile")
    parser.add_argument("--carpet-length", type=float, default=1.8, help="rug length (m), starting 0.15 m ahead of the robot")
    parser.add_argument("--carpet-thickness", type=float, default=0.006, help="rug thickness (m) = the step at its edge")
    parser.add_argument("--randomize-physics-only", action="store_true", help="with --randomize: no pushes, sensor noise or action delay")
    parser.add_argument("--randomize", action="store_true", help="domain randomization (friction, torso mass/CoM, gains, joints, pushes, noise, delay)")
    parser.add_argument("--sim2real", action="store_true",
                        help="with --randomize: also joint zero offsets, IMU tilt and gyro bias, 0-30 ms motor delay, motor strength")
    parser.add_argument("--yaw-tolerance", type=float, default=0.2, help="yaw-rate tracking scale in the yaw reward (rad/s)")
    parser.add_argument("--joint-offset-deg", type=float, default=2.0, help="--sim2real: largest joint zero offset (deg)")
    parser.add_argument("--imu-tilt-deg", type=float, default=2.0, help="--sim2real: largest IMU mounting tilt (deg)")
    parser.add_argument("--gyro-bias", type=float, default=0.03, help="--sim2real: largest gyro bias per axis (rad/s)")
    parser.add_argument("--latency-ms", type=float, nargs=2, default=[0.0, 30.0], metavar=("LOW", "HIGH"),
                        help="--sim2real: motor-command delay range (ms, 2 ms steps)")
    parser.add_argument("--motor-strength", type=float, nargs=2, default=[0.85, 1.1], metavar=("LOW", "HIGH"),
                        help="--sim2real: per-motor torque factor range (hardware actuator model)")
    parser.add_argument("--imu-filter-gain", type=float, nargs=2, metavar=("LOW", "HIGH"),
                        help="--sim2real: policy gravity from a complementary filter, per-robot gain per 20 ms step")
    parser.add_argument("--latency-jitter-ms", type=float, default=0.0, help="--sim2real: extra per-step command delay, up to (ms)")
    parser.add_argument("--stale-reads", type=float, default=0.0, help="--sim2real: chance per step of repeating the last sensor read")
    parser.add_argument("--floor-bumps", type=float, nargs="?", const=5.0, metavar="MAX_MM",
                        help="home scene: 40 low boxes (1 mm to MAX_MM, default 5 mm high) round the start")
    parser.add_argument("--drift-wide-weight", type=float, default=0.0, help="reward gait-averaged sideways speed while walking (3 cm/s scale)")
    parser.add_argument("--walk-turn-weight", type=float, default=0.0, help="reward gait-averaged yaw rate while walking (0.15 rad/s scale)")
    parser.add_argument("--neck-roll", action="store_true", help="sim-only neck roll motor (with --head-stabilization it levels the head)")
    parser.add_argument("--heading-hold", action="store_true", help="yaw-rate command from heading error (stops veering)")
    parser.add_argument("--heading-gain", type=float, default=1.5)
    parser.add_argument("--steer-commands", action="store_true", help="train walking, turning while walking, turning in place and heading hold together")
    parser.add_argument("--drift-weight", type=float, default=1.0, help="steer: weight of the averaged sideways-velocity reward")
    parser.add_argument("--head-controller", choices=["v1", "smooth"], default="v1", help="scripted neck controller")
    parser.add_argument("--head-style", choices=["stabilize", "waddle"], default="stabilize", help="neck yaw+pitch head motion")
    parser.add_argument("--push-recovery", action="store_true",
                        help="random pushes up to --push-max m/s every 2.5-5 s; stepping is not penalised for "
                             "--push-recovery-s after each push (replaces the +-0.15 m/s randomization push)")
    parser.add_argument("--push-max", type=float, default=0.45)
    parser.add_argument("--push-recovery-s", type=float, default=1.0)
    parser.add_argument("--push-walk-max", type=float, help="largest push while walking/turning (default --push-max)")
    parser.add_argument("--smooth-turns", action="store_true",
                        help="turn by angle along a min-jerk heading profile; penalise foot twist and yaw acceleration")
    parser.add_argument("--turn-step-penalty", type=float, default=0.5)
    parser.add_argument("--foot-twist-weight", type=float, default=1.0)
    parser.add_argument("--turn-angles", type=float, nargs="+", help="turn-by-angle training magnitudes (deg)")
    parser.add_argument("--turn-angle-range", type=float, nargs=2, default=[20.0, 100.0], metavar=("LOW", "HIGH"),
                        help="continuous turn-by-angle magnitudes (deg); with --turn-angles, half the draws each")
    parser.add_argument("--turn-settle-deg", type=float, default=3.0,
                        help="step turns: heading error (deg) at which a finished turn counts as done and stepping stops")
    parser.add_argument("--turn-style", choices=["smooth", "quick", "steps"], default="smooth",
                        help="smooth turns: slow min-jerk profile, or quick step turns (~0.35 s per 40 deg)")
    parser.add_argument("--push-interval", type=float, nargs=2, default=[2.5, 5.0], metavar=("LOW", "HIGH"))
    parser.add_argument("--style-reference", type=Path, help="phase-binned reference walk JSON (reports/style/...)")
    parser.add_argument("--style-weight", type=float, default=3.0)
    parser.add_argument("--turn-by-angle", action="store_true", help="steer: train turn-in-place by an angle, few steps, then settle")
    parser.add_argument("--drift-gated", action="store_true", help="steer: drift reward only while tracking the forward command")
    parser.add_argument("--tracking-tolerance", type=float, help="velocity tracking scale in m/s (default 0.1 with step rewards)")
    parser.add_argument("--drift-lateral-scale", type=float, default=0.01, help="steer: sideways drift scale (m/s)")
    parser.add_argument("--omni-commands", action="store_true", help="random sideways speed and yaw rate commands while walking")
    parser.add_argument("--lateral-hold", action="store_true", help="sideways velocity command from sideways offset (stops crabbing)")
    parser.add_argument("--heading-rate-cap", type=float, default=0.4, help="rad/s")
    parser.add_argument("--smooth-actions", action="store_true", help="low-pass leg targets (alpha 0.5) and 5x action-rate penalty")
    parser.add_argument("--action-rate-weight", type=float, help="override the action-rate penalty weight (default 0.02; 0.1 with --smooth-actions)")
    parser.add_argument("--init-from", type=Path, help="start a NEW experiment from another run's actor/critic weights")
    parser.add_argument("--transfer-model", action="store_true",
                        help="--init-from a checkpoint trained on another robot model (same joints), e.g. v2 -> v2_direct")
    parser.add_argument("--record-training-steps", type=int, default=0,
                        help="save every robot's pose for this many control steps at the start and end of training (for videos)")
    add_bam_arguments(parser)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    try:
        actuator_settings = bam_settings(args)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    if args.lift_sole_mean and not args.dense_lift:
        parser.error("--lift-sole-mean requires --dense-lift")
    if args.dense_lift and not args.support_reference:
        parser.error("Dense-lift ablation requires --support-reference")
    if args.short_support and not args.support_reference:
        parser.error("Short support requires --support-reference")
    if args.num_envs < 1 or args.iterations < 1:
        parser.error("Environment count and iterations must be positive")
    if not math.isfinite(args.arm_swing) or not 0 <= args.arm_swing <= 0.5:
        parser.error("Arm swing must be between 0 and 0.5 rad")
    if not math.isfinite(args.reference_weight) or args.reference_weight < 0:
        parser.error("Reference weight must be finite and nonnegative")
    if args.reference_weight != 3.0 and not (args.reference or args.support_reference):
        parser.error("A nondefault reference weight requires a reference")
    if not math.isfinite(args.speed) or args.speed < 0:
        parser.error("Speed must be finite and nonnegative")
    if not math.isfinite(args.gait_period) or args.gait_period <= 0:
        parser.error("Gait period must be finite and positive")
    if not 0.0 <= args.stance_knee <= 1.0:
        parser.error("Stance knee must be between 0 and 1 rad")
    if args.init_std <= 0 or args.entropy_coef < 0 or args.saturation_penalty < 0:
        parser.error("Init std must be positive; entropy and saturation weights nonnegative")
    if args.xc330_effort is not None and not 0 < args.xc330_effort <= 1.0:
        parser.error("XC330 effort must be in (0, 1] N·m")
    if args.sim2real and not (args.randomize and not args.randomize_physics_only and args.actuator_model == "hardware"):
        parser.error("--sim2real needs --randomize (with disturbances) and --actuator-model hardware")
    if args.init_from and args.checkpoint:
        parser.error("Use --checkpoint to resume the same experiment or --init-from to start a new one, not both")
    args.headless = True
    args.enable_cameras = False
    args.kit_args = f"{kit_args} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import torch
        import warp
        from isaaclab.utils.io import dump_yaml
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.agent import agent_config
        from snu_gom_walk.env import GomEnv, GomEnvCfg, MODEL
        from snu_gom_walk.model import LEG_JOINTS, XC330_JOINTS

        torch.set_num_threads(4)
        warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        run_dir = (args.output or ROOT / "runs" / f"{datetime.now():%Y%m%d_%H%M%S}_{args.task}").resolve()
        if not run_dir.is_relative_to(ROOT):
            raise ValueError("Run output must be inside the snu-gom workspace")
        run_dir.mkdir(parents=True, exist_ok=False)
        cfg = GomEnvCfg()
        for key, value in actuator_settings.items():
            setattr(cfg, key, value)
        cfg.scene.num_envs = args.num_envs
        cfg.sim.device = args.device
        cfg.task = args.task
        cfg.seed = args.seed
        cfg.scene_layout = args.scene
        cfg.speed = args.speed
        cfg.gait_period = args.gait_period
        cfg.arm_swing_amplitude = args.arm_swing
        cfg.reference_assistance = args.reference or args.support_reference
        cfg.reference_reward_weight = args.reference_weight
        cfg.dense_lift_rewards = args.dense_lift
        cfg.dense_lift_sole_mean = args.lift_sole_mean
        cfg.stance_knee = args.stance_knee
        cfg.saturation_penalty = args.saturation_penalty
        cfg.paw_shell_mass = args.paw_mass
        cfg.paw_collision = args.paw_collision
        cfg.rocker_radius = args.rocker_radius
        cfg.hip_pitch_shift = args.hip_pitch_shift
        cfg.neck_roll = args.neck_roll
        cfg.natural_arms = args.natural_arms
        cfg.heading_hold = args.heading_hold
        cfg.heading_gain, cfg.heading_rate_cap = args.heading_gain, args.heading_rate_cap
        cfg.lateral_hold = args.lateral_hold
        cfg.omni_commands = args.omni_commands
        cfg.steer_commands = args.steer_commands
        cfg.drift_weight, cfg.drift_lateral_scale = args.drift_weight, args.drift_lateral_scale
        cfg.drift_gated, cfg.tracking_tolerance = args.drift_gated, args.tracking_tolerance
        cfg.turn_by_angle = args.turn_by_angle
        cfg.head_style = args.head_style
        cfg.head_controller = args.head_controller
        cfg.smooth_turns, cfg.turn_step_penalty = args.smooth_turns, args.turn_step_penalty
        cfg.turn_style = args.turn_style
        cfg.turn_settle_deg = args.turn_settle_deg
        cfg.foot_twist_weight = args.foot_twist_weight
        cfg.turn_angles_deg = args.turn_angles
        cfg.turn_angle_range = tuple(args.turn_angle_range)
        if args.style_reference:
            style = json.loads(args.style_reference.read_text())
            if style["joints"] != LEG_JOINTS or abs(style["gait_period"] - cfg.gait_period) > 1e-6:
                parser.error("--style-reference joints/gait period do not match this run")
            cfg.style_table, cfg.style_weight = style["table"], args.style_weight
        cfg.push_interval_s = tuple(args.push_interval)
        cfg.push_recovery, cfg.push_max, cfg.push_recovery_s = args.push_recovery, args.push_max, args.push_recovery_s
        cfg.push_walk_max = args.push_walk_max
        cfg.randomize = args.randomize
        cfg.randomize_disturbances = not args.randomize_physics_only
        cfg.yaw_tolerance = args.yaw_tolerance
        if args.sim2real:
            cfg.sim2real, cfg.joint_offset_deg, cfg.imu_tilt_deg = True, args.joint_offset_deg, args.imu_tilt_deg
            cfg.gyro_bias, cfg.latency_ms, cfg.motor_strength_range = args.gyro_bias, tuple(args.latency_ms), tuple(args.motor_strength)
            cfg.imu_filter_gain = tuple(args.imu_filter_gain) if args.imu_filter_gain else None
            cfg.latency_jitter_ms, cfg.stale_read_probability = args.latency_jitter_ms, args.stale_reads
        elif args.imu_filter_gain or args.latency_jitter_ms or args.stale_reads:
            parser.error("--imu-filter-gain, --latency-jitter-ms and --stale-reads need --sim2real")
        if args.floor_bumps is not None:
            if args.scene != "home" or not 1.0 < args.floor_bumps <= 20.0:
                parser.error("--floor-bumps needs --scene home and a height of 1-20 mm")
            cfg.floor_bumps = {"count": 40, "height": [0.001, args.floor_bumps / 1000], "size": [0.04, 0.25], "mirror": True}
        cfg.walk_turn_weight, cfg.drift_wide_weight = args.walk_turn_weight, args.drift_wide_weight
        if args.carpet:
            cfg.carpet = {"thickness": args.carpet_thickness, "static_friction": 1.0, "dynamic_friction": 0.9,
                          "compliant_stiffness": 1.0e4, "compliant_damping": 150.0,
                          "start": 0.15, "length": args.carpet_length}
        if args.datasheet_speed:
            cfg.speed_overrides = {name: (4.5 if name in XC330_JOINTS else 6.0) for name in LEG_JOINTS}
        cfg.relaxed_termination = args.relaxed_termination
        cfg.step_rewards = args.step_rewards
        cfg.natural_rewards = args.natural_rewards
        cfg.tilt_weight = args.tilt_weight
        cfg.knee_min_flex, cfg.bounce_penalty, cfg.surge_weight = args.knee_min_flex, args.bounce_penalty, args.surge_weight
        cfg.stride_scale, cfg.stride_weight = args.stride_scale, args.stride_weight
        cfg.foot_mass_range = args.foot_mass_range
        cfg.bounce_air_s, cfg.contact_weight, cfg.extra_step_penalty = args.bounce_air, args.contact_weight, args.extra_step_penalty
        cfg.head_stabilization = args.head_stabilization
        cfg.command_resample_s = args.command_resample
        cfg.stop_probability = args.stop_probability
        if args.smooth_actions:
            cfg.action_filter, cfg.action_rate_weight = 0.5, 0.1
        if args.action_rate_weight is not None:
            cfg.action_rate_weight = args.action_rate_weight
        if args.xc330_effort is not None:
            # Joints whose motor_model is XC330-M288-T in the robot's joint_parameters.csv.
            cfg.effort_overrides = {name: args.xc330_effort for name in XC330_JOINTS}
        if cfg.reference_assistance:
            cfg.foot_clearance = 0.005
        if args.foot_clearance is not None:
            cfg.foot_clearance = args.foot_clearance
        if args.support_reference:
            cfg.reference_kind = "support"
            cfg.reference_lean = 0.30
        if args.short_support:
            cfg.reference_lean = 0.10
            cfg.reference_swing_fraction = 0.15
            cfg.reference_knee_amplitude = 0.10
            cfg.reference_speed_scale = 0.0
            cfg.reference_roll_pulse = True
        if args.scene == "home":
            cfg.scene.env_spacing = 5.0
        agent = agent_config(init_std=args.init_std, entropy_coef=args.entropy_coef)
        agent["seed"] = args.seed
        if args.mirror_loss > 0:
            agent["algorithm"]["symmetry_cfg"] = {
                "use_data_augmentation": False, "use_mirror_loss": True, "mirror_loss_coeff": args.mirror_loss,
                "data_augmentation_func": "snu_gom_walk.symmetry:mirror",
            }
        agent["device"] = args.device
        settings = {"task": cfg.task, "speed": cfg.speed, "seed": cfg.seed,
                    "stiffness": cfg.stiffness, "damping": cfg.damping, "gait_period": cfg.gait_period,
                    "scene_layout": cfg.scene_layout}
        settings.update(stance_knee=cfg.stance_knee, foot_clearance=cfg.foot_clearance)
        settings.update(reference_assistance=cfg.reference_assistance, reference_lean=cfg.reference_lean)
        settings["reference_kind"] = cfg.reference_kind
        settings["reference_reward_weight"] = cfg.reference_reward_weight
        settings["dense_lift_rewards"] = cfg.dense_lift_rewards
        settings.update(reference_swing_fraction=cfg.reference_swing_fraction,
                        reference_knee_amplitude=cfg.reference_knee_amplitude,
                        reference_speed_scale=cfg.reference_speed_scale,
                        reference_roll_pulse=cfg.reference_roll_pulse)
        settings.update(actuator_settings)
        settings["arm_swing_amplitude"] = cfg.arm_swing_amplitude
        # Only recorded when used, so the baseline's settings (and resume checks) are unchanged.
        if cfg.saturation_penalty:
            settings["saturation_penalty"] = cfg.saturation_penalty
        if cfg.paw_collision != "box":
            settings["paw_collision"] = cfg.paw_collision
        if cfg.rocker_radius:
            settings["rocker_radius"] = cfg.rocker_radius
        if cfg.hip_pitch_shift:
            settings["hip_pitch_shift"] = cfg.hip_pitch_shift
        if cfg.neck_roll:
            settings["neck_roll"] = True
        if cfg.natural_arms:
            settings["natural_arms"] = True
        if cfg.heading_hold:
            settings.update(heading_hold=True, heading_gain=cfg.heading_gain, heading_rate_cap=cfg.heading_rate_cap)
        if cfg.omni_commands:
            settings["omni_commands"] = True
        if cfg.steer_commands:
            settings.update(steer_commands=True, steer_heading_gain=cfg.steer_heading_gain, steer_rate_cap=cfg.steer_rate_cap)
            if cfg.drift_gated:
                settings["drift_gated"] = True
            if cfg.turn_by_angle:
                settings["turn_by_angle"] = True
            if cfg.tracking_tolerance:
                settings["tracking_tolerance"] = cfg.tracking_tolerance
            if cfg.drift_weight != 1.0 or cfg.drift_lateral_scale != 0.01:
                settings.update(drift_weight=cfg.drift_weight, drift_lateral_scale=cfg.drift_lateral_scale)
        if cfg.head_style != "stabilize":
            settings["head_style"] = cfg.head_style
        if cfg.head_controller != "v1":
            settings["head_controller"] = cfg.head_controller
        if cfg.push_recovery:
            settings.update(push_recovery=True, push_max=cfg.push_max, push_recovery_s=cfg.push_recovery_s,
                            push_interval_s=list(cfg.push_interval_s), push_walk_max=cfg.push_walk_max)
        if cfg.style_table is not None:
            settings.update(style_table=cfg.style_table, style_weight=cfg.style_weight, style_sigma=cfg.style_sigma,
                            style_source=str(args.style_reference))
        if cfg.smooth_turns:
            settings.update(smooth_turns=True, turn_step_penalty=cfg.turn_step_penalty, turn_peak_rate=cfg.turn_peak_rate,
                            foot_twist_weight=cfg.foot_twist_weight, yaw_accel_weight=cfg.yaw_accel_weight,
                            turn_style=cfg.turn_style, turn_command_cap=cfg.turn_command_cap,
                            turn_step_deg=cfg.turn_step_deg, turn_angles_deg=cfg.turn_angles_deg,
                            turn_angle_range=list(cfg.turn_angle_range))
        if cfg.turn_settle_deg != 3.0:
            settings["turn_settle_deg"] = cfg.turn_settle_deg
        if cfg.lateral_hold:
            settings.update(lateral_hold=True, lateral_gain=cfg.lateral_gain, lateral_speed_cap=cfg.lateral_speed_cap)
        if args.task == "getup":
            settings.update(getup_strong=args.getup_strong, getup_curriculum=args.getup_curriculum, getup_advance=args.getup_advance, episode_length_s=6.0)
        if args.task == "crouch":
            settings.update(crouch_max_drop=args.crouch_max_drop, episode_length_s=12.0)
        if args.task == "fall":
            settings.update(episode_length_s=3.0, skill_actions="full_pitch")
            if args.fall_weights:
                settings["fall_weights"] = args.fall_weights
        if args.task == "sitstand":
            settings.update(floor_starts=args.floor_starts, penalty_start=args.penalty_start, episode_length_s=12.0,
                            skill_actions="full_pitch", sit_mode=args.sit_mode)
        if cfg.randomize:
            settings["randomize"] = True
            settings["randomize_disturbances"] = cfg.randomize_disturbances
        if cfg.yaw_tolerance != 0.2:
            settings["yaw_tolerance"] = cfg.yaw_tolerance
        if cfg.sim2real:
            settings.update(sim2real=True, joint_offset_deg=cfg.joint_offset_deg, imu_tilt_deg=cfg.imu_tilt_deg,
                            gyro_bias=cfg.gyro_bias, latency_ms=list(cfg.latency_ms),
                            motor_strength_range=list(cfg.motor_strength_range))
            if cfg.imu_filter_gain is not None:
                settings["imu_filter_gain"] = list(cfg.imu_filter_gain)
            if cfg.latency_jitter_ms or cfg.stale_read_probability:
                settings.update(latency_jitter_ms=cfg.latency_jitter_ms, stale_read_probability=cfg.stale_read_probability)
        if cfg.floor_bumps:
            settings["floor_bumps"] = cfg.floor_bumps
        if cfg.walk_turn_weight:
            settings["walk_turn_weight"] = cfg.walk_turn_weight
        if cfg.drift_wide_weight:
            settings["drift_wide_weight"] = cfg.drift_wide_weight
        if cfg.carpet:
            settings["carpet"] = cfg.carpet
        if cfg.speed_overrides:
            settings["speed_overrides"] = cfg.speed_overrides
        if cfg.relaxed_termination:
            settings["relaxed_termination"] = True
        if cfg.step_rewards:
            settings["step_rewards"] = True
        if cfg.natural_rewards:
            settings["natural_rewards"] = True
        if cfg.tilt_weight > 0:
            settings["tilt_weight"] = cfg.tilt_weight
        for name, default in (("knee_min_flex", None), ("bounce_penalty", 0.0), ("surge_weight", 0.0), ("stride_scale", 0.015),
                              ("stride_weight", 2.0), ("foot_mass_range", None), ("bounce_air_s", 0.1), ("contact_weight", 2.0),
                              ("extra_step_penalty", 0.0)):
            if getattr(cfg, name) != default:
                settings[name] = getattr(cfg, name)
        if cfg.head_stabilization:
            settings["head_stabilization"] = True
        if cfg.action_filter or cfg.action_rate_weight != 0.02:
            settings.update(action_filter=cfg.action_filter, action_rate_weight=cfg.action_rate_weight)
        if cfg.command_resample_s:
            settings.update(command_resample_s=cfg.command_resample_s, stop_probability=cfg.stop_probability)
        if cfg.paw_shell_mass is not None:
            settings["paw_shell_mass"] = cfg.paw_shell_mass
        if cfg.dense_lift_sole_mean:
            settings["dense_lift_sole_mean"] = True
        if cfg.effort_overrides:
            settings["effort_overrides"] = cfg.effort_overrides
        init_from = None
        if args.init_from:
            init_from = args.init_from.resolve()
            parent = json.loads((init_from.parent / "config.json").read_text())
            if parent["model_hashes"] != MODEL["hashes"] and not args.transfer_model:
                raise ValueError("--init-from checkpoint was trained on a different robot model (--transfer-model to fine-tune anyway)")
            if parent["settings"].get("stance_knee") != cfg.stance_knee:
                raise ValueError("--init-from checkpoint used a different stance; observations would be offset")
        if args.checkpoint:
            saved = json.loads((args.checkpoint.resolve().parent / "config.json").read_text())
            if saved["model_hashes"] != MODEL["hashes"] or saved["source_hashes"] != source_hashes():
                raise ValueError("Checkpoint model/source differs; start a new experiment")
            if saved["settings"] != settings:
                raise ValueError("Resume settings differ from the saved run")
            agent = saved["agent"]
        manifest = {
            "actuator_provenance": provenance() if args.actuator_model != "implicit" else None,
            "settings": settings,
            "agent": agent,
            "model_hashes": MODEL["hashes"],
            "robot_model": MODEL["model_version"],
            "source_hashes": source_hashes(),
            "num_envs": args.num_envs,
            "iterations_requested": args.iterations,
            "parent_checkpoint": str(args.checkpoint.resolve()) if args.checkpoint else None,
            "init_from": str(init_from) if init_from else None,
            "versions": {name: importlib.metadata.version(name) for name in ["isaacsim", "isaaclab", "rsl-rl-lib", "torch"]},
        }
        (run_dir / "config.json").write_text(json.dumps(manifest, indent=2) + "\n")
        for directory in ["snu_gom_walk", "scripts", "skills"]:
            shutil.copytree(ROOT / directory, run_dir / "source" / directory, ignore=shutil.ignore_patterns("__pycache__"))
        configure_asset_cache(cfg, MODEL)
        if args.task == "getup":
            from snu_gom_walk.getup import GomGetupEnv

            cfg.getup_strong = args.getup_strong
            cfg.getup_curriculum = args.getup_curriculum
            cfg.getup_advance = args.getup_advance
            cfg.episode_length_s = 6.0
            env = GomGetupEnv(cfg)
        elif args.task == "sitstand":
            from skills.sitstand import GomSitStandEnv

            cfg.floor_starts = args.floor_starts
            cfg.penalty_start = args.penalty_start
            cfg.sit_mode = args.sit_mode
            cfg.skill_actions = "full_pitch"
            cfg.episode_length_s = 12.0
            env = GomSitStandEnv(cfg)
        elif args.task == "fall":
            from skills.fall import GomFallEnv

            cfg.episode_length_s = 3.0
            cfg.fall_weights = args.fall_weights
            cfg.skill_actions = "full_pitch"
            env = GomFallEnv(cfg)
        elif args.task == "crouch":
            from snu_gom_walk.crouch import GomCrouchEnv

            cfg.crouch_max_drop = args.crouch_max_drop
            cfg.episode_length_s = 12.0
            env = GomCrouchEnv(cfg)
        else:
            env = GomEnv(cfg)
        if env.bam_audit is not None:
            (run_dir / "bam-runtime-audit.json").write_text(json.dumps(env.bam_audit, indent=2) + "\n")
        if env.reference_report is not None:
            (run_dir / "reference.json").write_text(json.dumps(env.reference_report, indent=2) + "\n")
        dump_yaml(str(run_dir / "environment.yaml"), env.cfg)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        if args.record_training_steps > 0:
            record_training(wrapped, env, run_dir, args.record_training_steps,
                            args.iterations * agent["num_steps_per_env"])
        runner = OnPolicyRunner(wrapped, agent, log_dir=str(run_dir), device=args.device)
        if args.checkpoint:
            runner.load(str(args.checkpoint.resolve()))
            runner.current_learning_iteration += 1
        if init_from:
            # Warm start: copy actor and critic weights only (fresh optimizer, iteration 0), then reset the
            # exploration std so the new task starts with the requested, small amount of exploration.
            runner.load(str(init_from), load_cfg={"actor": True, "critic": True})
            with torch.no_grad():
                runner.alg.actor.distribution.log_std_param.fill_(math.log(args.init_std))
                if cfg.steer_commands and not parent["settings"].get("steer_commands"):
                    # The parent never saw sideways/yaw commands: its observation normalizer has std 0 there,
                    # so a 0.25 rad/s command would arrive as ~25 sigma and make the robot spin. Give those
                    # inputs a sensible range (yaw x1 scale: std 0.2) and start with zero weight on them.
                    for model in (runner.alg.actor, runner.alg.critic):
                        normalizer = model.obs_normalizer
                        normalizer._mean[..., 7:9] = 0.0
                        normalizer._var[..., 7:9] = torch.tensor([0.1, 0.04], device=normalizer._var.device)
                        normalizer._std[..., 7:9] = normalizer._var[..., 7:9].sqrt()
                        model.mlp[0].weight[:, 7:9] = 0.0
                    print("STEER_WARM_START: reset command normalizer and weights for sideways/yaw", flush=True)
        started = time.monotonic()
        print(f"RUN_DIRECTORY={run_dir}", flush=True)
        runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=False)
        runner.save(str(run_dir / "model.pt"))
        runner.export_policy_to_jit(str(run_dir), filename="policy_jit.pt")
        with torch.inference_mode():
            observations = wrapped.get_observations()
            original = runner.get_inference_policy()(observations)
            exported = torch.jit.load(str(run_dir / "policy_jit.pt"), map_location=args.device)
            reproduced = exported(observations["policy"])
            torch.testing.assert_close(reproduced, original, atol=1e-5, rtol=1e-5)
        duration = time.monotonic() - started
        summary = {
            "status": "training_completed",
            "walking_validated": False,
            "iteration": runner.current_learning_iteration,
            "duration_seconds": duration,
            "transitions": args.iterations * args.num_envs * agent["num_steps_per_env"],
            "transitions_per_second": args.iterations * args.num_envs * agent["num_steps_per_env"] / duration,
            "export_action_equivalence": "passed",
            "gpu_memory_at_end": subprocess.check_output([
                "nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader"
            ], text=True).strip(),
        }
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary, indent=2), flush=True)
    finally:
        close_app(launcher)


def record_training(wrapped, env, run_dir, window, total_steps):
    """Record poses of all robots during the first and last `window` control steps of training.

    Wraps the vectorized env's step on this instance only; actions, rewards and PPO updates are untouched.
    """
    import numpy as np

    original = wrapped.step
    names = np.array(list(env.robot.joint_names))
    windows = {"start": (0, window), "end": (max(total_steps - window, window), total_steps)}
    buffers = {key: {k: [] for k in ["root_pos", "root_quat", "joint_pos", "resets"]} for key in windows}
    counter = {"step": 0}

    def step(actions):
        result = original(actions)
        index = counter["step"]
        counter["step"] += 1
        for key, (first, last) in windows.items():
            if first <= index < last:
                data, buffer = env.robot.data, buffers[key]
                buffer["root_pos"].append((data.root_pos_w - env.scene.env_origins).cpu().numpy().astype(np.float32))
                buffer["root_quat"].append(data.root_quat_w.cpu().numpy().astype(np.float32))
                buffer["joint_pos"].append(data.joint_pos.cpu().numpy().astype(np.float32))
                buffer["resets"].append(env.last_terminal["fallen"].cpu().numpy().astype(np.int8))
                if index == last - 1:
                    arrays = {k: np.stack(v) for k, v in buffer.items()}
                    np.savez_compressed(run_dir / f"training_footage_{key}.npz", joint_names=names,
                                        model_version=MODEL_VERSION_FOR_FOOTAGE, step_dt=env.step_dt,
                                        first_step=first, steps_per_iteration=32, **arrays)
        return result

    wrapped.step = step


MODEL_VERSION_FOR_FOOTAGE = __import__("os").environ.get("SNU_GOM_MODEL", "v2")


if __name__ == "__main__":
    main()
