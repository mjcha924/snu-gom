"""Sit down and stand up: the first floor skill, and the first stage of getting up.

One policy follows a sit/stand command that flips every few seconds. It controls the legs, neck and arms
(14 actions). Starts are standing or sitting on the floor (bottom down, legs forward). With
--floor-starts the mix also includes lying on the back, the belly and the sides, introduced in stages
like Microduck's stand-up task: easy starts first, the hard ones later.

Lessons carried over from Microduck (pollen-robotics/microduck_rl, microduck_standup_env_cfg.py):
- no penalty on jerky or effortful motion while the skill is being discovered: the action-rate and
  torque penalties ramp in only after `penalty_start` iterations;
- a lying-flat start gives no gradient until the roll completes, so floor starts are tilted part way;
- rewards are measured from the lowest pose, so lying or sitting earns nothing for "stand".

Requires the shell collision model (skills/shell.py; SNU_GOM_SHELL points at the private shell files).
"""

import math

import numpy as np
import torch
from isaaclab.utils.math import quat_apply, quat_from_euler_xyz, quat_mul

from snu_gom_walk.env import GomEnv
from snu_gom_walk.model import ARM_JOINTS, LEG_JOINTS, ROOT

STARTS = ("standing", "sitting", "back", "belly", "left_side", "right_side")
# Start mixes by training iteration (Microduck ground_state_mix): (iteration, probabilities over STARTS).
STAGES_SIT = ((0, (0.5, 0.5, 0, 0, 0, 0)),)
STAGES_FLOOR = (
    (0, (0.40, 0.60, 0.00, 0.00, 0.00, 0.00)),
    (600, (0.25, 0.35, 0.00, 0.30, 0.05, 0.05)),
    (1500, (0.20, 0.25, 0.15, 0.25, 0.075, 0.075)),
    (2500, (0.15, 0.20, 0.30, 0.25, 0.05, 0.05)),
)
SIT_POSE_DEG = {"hip": 95.0, "knee": 5.0, "ankle": 20.0}  # teddy-bear sit: legs straight out front, bottom and paws down


class GomSitStandEnv(GomEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        cfg.task = "sitstand"
        cfg.action_space = len(LEG_JOINTS) + 2 + len(ARM_JOINTS)
        cfg.observation_space = 3 + 3 + 1 + 2 * cfg.action_space + cfg.action_space
        cfg.relaxed_termination = False
        super().__init__(cfg, render_mode, **kwargs)
        self.act_ids = list(self.leg_ids) + list(self.neck_ids[:2]) + list(self.arm_ids)
        n = len(self.act_ids)
        self.actions = torch.zeros(self.num_envs, n, device=self.device)
        self.previous_actions = self.actions.clone()
        self.last_raw_actions = torch.zeros(self.num_envs, n, device=self.device)
        # wide leg scales (sitting needs ~80-100 deg of hip and knee), neck +-0.5 rad, arms +-1 rad
        self.scales = torch.tensor([0.3, 0.35, 1.2, 1.2, 0.8] * 2 + [0.6, 0.5] + [1.0] * len(self.arm_ids), device=self.device)
        self.knee_left, self.knee_right = self.knee_columns  # knee columns within the leg block of act_ids
        speeds = list(self.leg_speed_limits.tolist()) + [6.0, 6.0] + [6.0] * len(self.arm_ids)
        self.act_speed_limits = torch.tensor(speeds, device=self.device)
        self.command = torch.zeros(self.num_envs, device=self.device)  # 0 stand, 1 sit
        self.flip_timer = torch.zeros(self.num_envs, device=self.device)
        self.since_flip = torch.zeros(self.num_envs, device=self.device)
        self.start_kind = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.previous_height = torch.zeros(self.num_envs, device=self.device)
        self.base_contact_ids, base_names = self.contacts.find_bodies(["base_.*"], preserve_order=True)
        self.head_contact_ids, _ = self.contacts.find_bodies(["head_link"], preserve_order=True)
        if len(self.base_contact_ids) != 1:
            raise ValueError(f"Expected one torso body, found {base_names}")
        self.weight = self.robot_mass * 9.81
        self._build_sit_starts()
        self.low_height = float(self.sit_heights.mean())  # base height when sitting: the "lowest" baseline
        self.iteration = 0

    # ---- scene: add the shell collision hulls to the sim-only URDF before the robot is created
    def _setup_scene(self):
        from pathlib import Path

        from skills.shell import shell_urdf

        source = Path(self.cfg.robot.spawn.asset_path)
        self.cfg.robot.spawn.asset_path = str(shell_urdf(source, ROOT / "assets/generated/shell"))
        usd = Path(self.cfg.robot.spawn.usd_dir)
        self.cfg.robot.spawn.usd_dir = str(usd.with_name(usd.name + "_shell"))
        clone = self.scene.clone_environments

        def filtered_clone(*args, **kwargs):  # filter on the source robot, then clone it
            from skills.shell import shell_filter_pairs

            print("SHELL_FILTER torso =", shell_filter_pairs(self.scene.stage, "/World/envs/env_0/Robot"), flush=True)
            return clone(*args, **kwargs)

        self.scene.clone_environments = filtered_clone
        super()._setup_scene()
        self.scene.clone_environments = clone

    def _build_sit_starts(self):
        """Sitting start poses and the base height that puts their lowest point on the floor (CPU kinematics)."""
        from skills.kinematics import Robot
        from skills.shell import _collision_points, build_hulls, shell_dir, PART_LINKS

        urdf = self.cfg.robot.spawn.asset_path
        robot = Robot(urdf)
        points = _collision_points(urdf)
        for name, vertices in build_hulls(shell_dir()).items():
            link = PART_LINKS[name]
            points[link] = np.vstack([points.get(link, np.zeros((0, 3))), vertices])
        names = self.robot.joint_names
        feet = [l for l in points if l.endswith("_foot_link")]
        rows, heights, leans = [], [], []
        rng = np.random.default_rng(0)
        for attempt in range(5000):
            if len(rows) == 64:
                break
            hip = math.radians(SIT_POSE_DEG["hip"] + rng.uniform(-10, 5))
            knee = math.radians(SIT_POSE_DEG["knee"] + rng.uniform(-5, 20))
            ankle = math.radians(SIT_POSE_DEG["ankle"] + rng.uniform(-20, 20))
            q = {name: 0.0 for name in names}
            for side, sign in (("left", 1.0), ("right", -1.0)):
                q[f"{side}_hip_pitch_joint"] = hip
                q[f"{side}_knee_pitch_joint"] = sign * knee
                q[f"{side}_ankle_pitch_joint"] = ankle
            for name in q:
                low, high = robot.limits[name]
                q[name] = min(max(q[name], low), high)
            best = None
            for lean in np.radians(np.arange(-30.0, 15.1, 1.0)):  # lean that puts the bottom and the paws down together
                frames = robot.frames(q, _pitch(lean))
                low = {l: (p @ frames[l][:3, :3].T + frames[l][:3, 3])[:, 2].min() for l, p in points.items() if l in frames}
                body = min(v for l, v in low.items() if l not in feet)
                paws = min(low[l] for l in feet)
                gap = abs(body - paws)
                if best is None or gap < best[0]:
                    best = (gap, lean, frames["base_link"][2, 3] - min(body, paws) + 0.004)
            if best[0] > 0.008:
                continue
            rows.append([q[name] for name in names])
            heights.append(best[2])
            leans.append(best[1])
        if len(rows) < 16:
            raise ValueError(f"Only {len(rows)} sitting poses put the bottom and paws down together")
        self.sit_joints = torch.tensor(rows, device=self.device, dtype=torch.float)
        self.sit_heights = torch.tensor(heights, device=self.device, dtype=torch.float)
        self.sit_leans = torch.tensor(leans, device=self.device, dtype=torch.float)
        nominal = {n: 0.0 for n in names}
        for side, sign in (("left", 1.0), ("right", -1.0)):
            nominal[f"{side}_hip_pitch_joint"] = math.radians(SIT_POSE_DEG["hip"])
            nominal[f"{side}_knee_pitch_joint"] = sign * math.radians(SIT_POSE_DEG["knee"])
            nominal[f"{side}_ankle_pitch_joint"] = math.radians(SIT_POSE_DEG["ankle"])
        self.sit_nominal = torch.tensor([nominal[n] for n in names], device=self.device)[self.leg_ids]

    # ---- actions
    def _pre_physics_step(self, actions):
        if self.randomizing and self.cfg.randomize_disturbances:  # one-step action delay on a random subset
            delayed = torch.where(self.delay_mask[:, None], self.last_raw_actions, actions)
            self.last_raw_actions = actions.clone()
            actions = delayed
        self.previous_actions.copy_(self.actions)
        neutral = self.robot.data.default_joint_pos[:, self.act_ids]
        desired = neutral + actions.clamp(-1, 1) * self.scales
        limits = self.robot.data.soft_joint_pos_limits[:, self.act_ids]
        desired = torch.clamp(desired, limits[..., 0], limits[..., 1])
        desired[:, self.knee_left] = desired[:, self.knee_left].clamp_min(0.0)  # knees only on their natural side
        desired[:, self.knee_right] = desired[:, self.knee_right].clamp_max(0.0)
        previous = self.targets[:, self.act_ids]
        step = self.act_speed_limits * self.step_dt
        self.targets[:, self.act_ids] = previous + torch.clamp(desired - previous, -step, step)
        self.actions = (self.targets[:, self.act_ids] - neutral) / self.scales
        # command flips every 3-5 s (training); evaluation sets its own schedule
        self.since_flip += self.step_dt
        if not self.cfg.evaluation:
            self.flip_timer -= self.step_dt
            due = (self.flip_timer <= 0).nonzero(as_tuple=False).squeeze(-1)
            if len(due):
                self.command[due] = 1 - self.command[due]
                self.flip_timer[due] = 3.0 + 2.0 * torch.rand(len(due), device=self.device)
                self.since_flip[due] = 0
        elif getattr(self.cfg, "sit_schedule", None):
            t = self.episode_length_buf * self.step_dt
            command = torch.zeros_like(self.command)
            for start, value in self.cfg.sit_schedule:
                command = torch.where(t >= start, torch.full_like(command, float(value)), command)
            self.since_flip = torch.where(command != self.command, torch.zeros_like(self.since_flip), self.since_flip)
            self.command = command

    # ---- observations
    def _get_observations(self):
        data = self.robot.data
        policy = torch.cat([
            data.root_ang_vel_b * 0.25,
            data.projected_gravity_b,
            self.command[:, None],
            data.joint_pos[:, self.act_ids] - data.default_joint_pos[:, self.act_ids],
            data.joint_vel[:, self.act_ids] * 0.25,
            self.actions,
        ], dim=-1)
        if self.randomizing and self.cfg.randomize_disturbances:
            n = len(self.act_ids)
            scale = torch.tensor([0.05] * 3 + [0.03] * 3 + [0.0] + [0.01] * n + [0.15] * n + [0.0] * n, device=self.device)
            policy = policy + (torch.rand_like(policy) * 2 - 1) * scale
        contacts, heights = self.foot_state()
        forces = self.contacts.data.net_forces_w
        critic = torch.cat([
            policy, data.root_lin_vel_b, data.root_pos_w[:, 2:3] - self.scene.env_origins[:, 2:3], contacts.float(), heights,
            torch.linalg.vector_norm(forces[:, self.base_contact_ids], dim=-1) / self.weight,
            torch.linalg.vector_norm(forces[:, self.head_contact_ids], dim=-1) / self.weight,
            data.applied_torque[:, self.act_ids],
        ], dim=-1)
        return {"policy": policy, "critic": critic}

    # ---- rewards
    def height(self):
        return self.robot.data.root_pos_w[:, 2] - self.scene.env_origins[:, 2]

    def standing_mask(self):
        upright = -self.robot.data.projected_gravity_b[:, 2]
        return (upright > 0.95) & (self.height() > 0.9 * self.stance_height)

    def sitting_mask(self):
        """Sitting: torso within 35 deg of upright, near the sitting height (only reachable seated), not moving."""
        data = self.robot.data
        upright = -data.projected_gravity_b[:, 2]
        still = torch.linalg.vector_norm(data.root_lin_vel_w, dim=-1) < 0.1
        return (upright > math.cos(math.radians(35))) & (self.height() < self.low_height + 0.025) & still

    def _get_rewards(self):
        data = self.robot.data
        height = self.height()
        upright = -data.projected_gravity_b[:, 2]
        contacts, _ = self.foot_state()
        standing = self.standing_mask().float()
        sitting = self.sitting_mask().float()
        stand = (self.command < 0.5).float()
        sit = 1.0 - stand
        forces = self.contacts.data.net_forces_w
        base_force = torch.linalg.vector_norm(forces[:, self.base_contact_ids], dim=-1).squeeze(-1)
        head_force = torch.linalg.vector_norm(forces[:, self.head_contact_ids], dim=-1).squeeze(-1)
        legs = data.joint_pos[:, self.leg_ids]
        stand_error = (legs - data.default_joint_pos[:, self.leg_ids]).square().mean(dim=-1)
        sit_error = (legs - self.sit_nominal).square().mean(dim=-1)
        progress = ((height - self.low_height) / (self.stance_height - self.low_height)).clamp(0, 1.1)
        rise = ((height - self.previous_height) / self.step_dt).clamp(-0.5, 0.5)
        load = data.applied_torque[:, self.leg_ids].abs() / self.leg_effort_limits
        ramp = min(1.0, max(0.1, (self.iteration - getattr(self.cfg, "penalty_start", 500)) / 1000.0 + 0.1)) if not self.cfg.evaluation else 1.0
        # Height counts only while the torso is fairly upright (0 beyond 60 deg of tilt): lying on the back puts the
        # torso higher than sitting does, and without this gate lying earned part of both height rewards (sit_a, floor_a).
        gate = ((upright - 0.5) / 0.5).clamp(0, 1)
        terms = {
            # stand command
            "stand_upright": 2.0 * upright.clamp(0, 1).square() * stand,
            "stand_height": 3.0 * progress * gate * stand,
            "stand_rise": 2.0 * rise * stand * (height < 0.9 * self.stance_height).float(),
            "stand_pose": 3.0 * torch.exp(-stand_error / 0.02) * standing * stand,
            "stand_feet": 1.0 * (contacts.sum(dim=-1) == 2).float() * standing * stand,
            "stand_still": -0.05 * data.root_ang_vel_b.square().sum(dim=-1) * standing * stand,
            # sit command
            "sit_down": 3.0 * (1.0 - progress.clamp(0, 1)) * gate * sit,
            "sit_seated": 4.0 * sitting * sit,
            "sit_upright": 1.0 * upright.clamp(0, 1).square() * sit,
            "sit_pose": 2.0 * torch.exp(-sit_error / 0.05) * sitting * sit,
            "sit_still": -0.05 * data.root_ang_vel_b.square().sum(dim=-1) * sitting * sit,
            # both: land softly, keep the head off the floor, spare the motors
            "soft_landing": -0.5 * ((base_force - 2.0 * self.weight) / self.weight).clamp_min(0).square(),
            "head_floor": -1.0 * (head_force > 1.0).float(),
            "action_rate": -0.1 * ramp * (self.actions - self.previous_actions).square().sum(dim=-1),
            "effort": -0.02 * ramp * data.applied_torque[:, self.act_ids].square().sum(dim=-1),
            "saturation": -0.2 * ((load - 0.8) / 0.2).clamp_min(0).square().sum(dim=-1),
        }
        self.previous_height = height.clone()
        reward = sum(terms.values()) * self.step_dt
        settled = self.since_flip > 2.5
        log = {f"Reward/{name}": value.mean() for name, value in terms.items()}
        log["Metrics/penalty_ramp"] = torch.tensor(ramp, device=self.device)
        log["Metrics/upright_fraction"] = (upright > 0.8).float().mean()
        stand_done = settled & (stand > 0)
        sit_done = settled & (sit > 0)
        if stand_done.any():
            log["Metrics/standing_after_stand_cmd"] = standing[stand_done].mean()
        if sit_done.any():
            log["Metrics/sitting_after_sit_cmd"] = sitting[sit_done].mean()
        for k, kind in enumerate(STARTS):
            mask = (self.start_kind == k) & stand_done
            if mask.any():
                log[f"Metrics/standing_from_{kind}"] = standing[mask].mean()
        self.extras["log"] = log
        self.last_metrics = {"standing": standing.detach(), "sitting": sitting.detach(), "height": height.detach(),
                             "upright": upright.detach(), "head_force": head_force.detach()}
        return reward

    def _get_dones(self):
        invalid = ~torch.isfinite(self.robot.data.root_state_w).all(dim=-1)
        invalid |= ~torch.isfinite(self.robot.data.joint_pos).all(dim=-1)
        # A robot that started standing or sitting and tips past 72 deg ends its episode. Without this, one early
        # fall left it lying for the rest of a 12 s episode, nearly all experience was lying down, and sit_a-c never
        # learned to stand. Robots that start lying keep their whole episode to get up.
        upright = -self.robot.data.projected_gravity_b[:, 2]
        started_up = self.start_kind <= STARTS.index("sitting")
        fallen = started_up & (upright < 0.3) & (self.episode_length_buf > 5)
        if not self.cfg.evaluation:
            invalid |= fallen
        timeout = self.episode_length_buf >= self.max_episode_length - 1
        self.last_terminal = {"fallen": (invalid | fallen).detach().clone(), "position": self.robot.data.root_pos_w.detach().clone()}
        return invalid, timeout

    # ---- resets
    def start_mix(self):
        stages = STAGES_FLOOR if getattr(self.cfg, "floor_starts", False) else STAGES_SIT
        mix = stages[0][1]
        for start, probabilities in stages:
            if self.iteration >= start:
                mix = probabilities
        return torch.tensor(mix, device=self.device)

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        n = len(env_ids)
        # iteration = env steps / steps per PPO update (24); kept here so curricula follow training progress
        self.iteration = int(self.common_step_counter // 24)
        kind = torch.multinomial(self.start_mix(), n, replacement=True)
        if self.cfg.evaluation and getattr(self.cfg, "sit_start", None) in STARTS:
            kind[:] = STARTS.index(self.cfg.sit_start)
        self.start_kind[env_ids] = kind
        root = self.robot.data.default_root_state[env_ids].clone()
        root[:, :3] += self.scene.env_origins[env_ids]
        positions = self.robot.data.default_joint_pos[env_ids].clone()
        yaw = (torch.rand(n, device=self.device) * 2 - 1) * math.pi if not self.cfg.evaluation else torch.zeros(n, device=self.device)
        heading = quat_from_euler_xyz(torch.zeros_like(yaw), torch.zeros_like(yaw), yaw)
        # sitting
        sitting = kind == STARTS.index("sitting")
        pick = torch.randint(0, len(self.sit_heights), (n,), device=self.device)
        lean = self.sit_leans[pick]
        tilt = quat_from_euler_xyz(torch.zeros_like(lean), lean, torch.zeros_like(lean))
        sit_root = root.clone()
        sit_root[:, 3:7] = quat_mul(heading, tilt)
        sit_root[:, 2] = self.scene.env_origins[env_ids, 2] + self.sit_heights[pick]
        root = torch.where(sitting[:, None], sit_root, root)
        positions = torch.where(sitting[:, None], self.sit_joints[pick], positions)
        # lying: on the back / belly / a side, tilted part way (0.5-1.0 x 90 deg) so rolling has a gradient
        lying = kind >= STARTS.index("back")
        half = math.pi / 2 * (0.5 + 0.5 * torch.rand(n, device=self.device))
        roll = torch.zeros(n, device=self.device)
        pitch = torch.zeros(n, device=self.device)
        pitch = torch.where(kind == STARTS.index("back"), -half, pitch)
        pitch = torch.where(kind == STARTS.index("belly"), half, pitch)
        roll = torch.where(kind == STARTS.index("left_side"), half, roll)
        roll = torch.where(kind == STARTS.index("right_side"), -half, roll)
        lie_root = root.clone()
        lie_root[:, 3:7] = quat_mul(heading, quat_from_euler_xyz(roll, pitch, torch.zeros_like(roll)))
        lie_root[:, 2] = self.scene.env_origins[env_ids, 2] + 0.17  # dropped, settles in the first ~0.4 s
        root = torch.where(lying[:, None], lie_root, root)
        upright = ~(sitting | lying)
        root[upright, 3:7] = heading[upright]
        if not self.cfg.evaluation:
            noise = (torch.rand_like(positions[:, self.act_ids]) * 2 - 1) * 0.3
            positions[:, self.act_ids] += noise * lying[:, None] + 0.25 * noise * sitting[:, None]
        limits = self.robot.data.soft_joint_pos_limits[env_ids]
        positions = torch.clamp(positions, limits[..., 0], limits[..., 1])
        self.robot.write_root_pose_to_sim(root[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(torch.zeros_like(root[:, 7:]), env_ids)
        self.robot.write_joint_state_to_sim(positions, torch.zeros_like(positions), env_ids=env_ids)
        self.targets[env_ids] = positions
        self.robot.set_joint_position_target(positions, env_ids=env_ids)
        self.actions[env_ids] = ((positions[:, self.act_ids] - self.robot.data.default_joint_pos[env_ids][:, self.act_ids])
                                 / self.scales).clamp(-1, 1)
        self.previous_actions[env_ids] = self.actions[env_ids]
        self.last_raw_actions[env_ids] = self.actions[env_ids]
        # first command: sitters and lying robots are asked to stand 70% of the time, standing robots to sit
        on_floor = (sitting | lying).float()
        ask_stand = torch.rand(n, device=self.device) < 0.7
        self.command[env_ids] = torch.where(on_floor > 0, (~ask_stand).float(), ask_stand.float())
        if self.cfg.evaluation:
            self.command[env_ids] = 0.0
        self.flip_timer[env_ids] = 4.0 + 2.0 * torch.rand(n, device=self.device)
        self.since_flip[env_ids] = 0
        self.previous_height[env_ids] = root[:, 2] - self.scene.env_origins[env_ids, 2]


def _pitch(angle):
    from skills.kinematics import pitch_y

    return pitch_y(angle)
