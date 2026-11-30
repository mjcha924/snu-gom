"""Get-up-after-fall task: start lying on the back, front or a side and stand up to the stance pose.

A separate policy (BD-X also trains separate standing/walking/episodic policies). The policy also controls
the two shoulders (12 actions) because pushing with the arms is part of getting up. Episodes never end on
contact or tilt; only invalid states end early.
"""

import math

import torch
from isaaclab.utils.math import quat_from_euler_xyz, quat_mul

from .env import GomEnv
from .model import ARM_JOINTS, LEG_JOINTS

POSES = ("back", "front", "left_side", "right_side", "standing")
LYING_HEIGHT = 0.11  # base height when lying on the back/front (measured, thick torso + head)


class GomGetupEnv(GomEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        cfg.task = "getup"
        cfg.action_space = len(LEG_JOINTS) + len(ARM_JOINTS)
        cfg.observation_space = 3 + 3 + 2 * (len(LEG_JOINTS) + 2 + len(ARM_JOINTS)) + cfg.action_space
        cfg.relaxed_termination = False
        if getattr(cfg, "getup_strong", False):  # near-datasheet stall torques for short bursts
            cfg.effort_overrides = {n: (0.8 if "hip_pitch" in n or "knee" in n else 0.45) for n in LEG_JOINTS}
        if ARM_JOINTS:
            arms = cfg.robot.actuators["arms"]
            arms.stiffness, arms.damping = 4.0, 0.08
            arms.velocity_limit_sim = {n: 6.0 for n in ARM_JOINTS}
            if getattr(cfg, "getup_strong", False):
                arms.effort_limit_sim = {n: 0.45 for n in ARM_JOINTS}
        super().__init__(cfg, render_mode, **kwargs)
        self.act_ids = list(self.leg_ids) + list(self.arm_ids)
        self.view_ids = list(self.obs_ids) + list(self.arm_ids)
        n = len(self.act_ids)
        self.actions = torch.zeros(self.num_envs, n, device=self.device)
        self.previous_actions = self.actions.clone()
        self.scales = torch.tensor([0.3, 0.35, 1.0, 1.0, 0.45] * 2 + [1.0] * len(self.arm_ids), device=self.device)
        speeds = list(self.leg_speed_limits.tolist()) + [6.0] * len(self.arm_ids)
        self.act_speed_limits = torch.tensor(speeds, device=self.device)
        self.previous_height = torch.zeros(self.num_envs, device=self.device)
        self.pose_kind = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        # Reverse curriculum (cfg.getup_curriculum): start tilted by tilt_level x 90 deg, pivoted about the
        # feet (a robot caught mid-fall); raise tilt_level by 0.05 whenever more than cfg.getup_advance (default 50%) of tilted starts end standing.
        self.tilt_level = 0.15 if getattr(cfg, "getup_curriculum", False) else 1.0
        self.start_tilt = torch.zeros(self.num_envs, device=self.device)

    def _pre_physics_step(self, actions):
        self.previous_actions.copy_(self.actions)
        neutral = self.robot.data.default_joint_pos[:, self.act_ids]
        desired = neutral + actions.clamp(-1, 1) * self.scales
        limits = self.robot.data.soft_joint_pos_limits[:, self.act_ids]
        desired = torch.clamp(desired, limits[..., 0], limits[..., 1])
        previous = self.targets[:, self.act_ids]
        step = self.act_speed_limits * self.step_dt
        self.targets[:, self.act_ids] = previous + torch.clamp(desired - previous, -step, step)
        self.actions = (self.targets[:, self.act_ids] - neutral) / self.scales

    def _get_observations(self):
        data = self.robot.data
        policy = torch.cat([
            data.root_ang_vel_b * 0.25,
            data.projected_gravity_b,
            data.joint_pos[:, self.view_ids] - data.default_joint_pos[:, self.view_ids],
            data.joint_vel[:, self.view_ids] * 0.25,
            self.actions,
        ], dim=-1)
        contacts, heights = self.foot_state()
        critic = torch.cat([
            policy, data.root_lin_vel_b, data.root_pos_w[:, 2:3], contacts.float(), heights,
            data.applied_torque[:, self.act_ids],
        ], dim=-1)
        return {"policy": policy, "critic": critic}

    def standing_mask(self):
        upright = -self.robot.data.projected_gravity_b[:, 2]
        height = self.robot.data.root_pos_w[:, 2]
        return (upright > 0.95) & (height > 0.9 * self.stance_height)

    def _get_rewards(self):
        data = self.robot.data
        height = data.root_pos_w[:, 2]
        upright = -data.projected_gravity_b[:, 2]
        contacts, _ = self.foot_state()
        standing = self.standing_mask().float()
        pose_error = (data.joint_pos[:, self.act_ids] - data.default_joint_pos[:, self.act_ids]).square().mean(dim=-1)
        load = data.applied_torque[:, self.leg_ids].abs() / self.leg_effort_limits
        terms = {
            # Lying on its thick torso already puts the base at ~0.11 m (2/3 of stance height) and cos(tilt) at 0,
            # so measure both from the lying baseline: lying earns nothing, standing earns everything.
            "upright": 2.0 * upright.clamp(0, 1).square(),
            "height": 3.0 * ((height - LYING_HEIGHT) / (self.stance_height - LYING_HEIGHT)).clamp(0, 1.1),
            "rise": 2.0 * ((height - self.previous_height) / self.step_dt).clamp(-0.5, 0.5),
            "stand_pose": 3.0 * torch.exp(-pose_error / 0.02) * standing,
            "feet_down": 1.0 * (contacts.sum(dim=-1) == 2).float() * standing,
            "still": -0.05 * data.root_ang_vel_b.square().sum(dim=-1) * standing,
            "action_rate": -0.1 * (self.actions - self.previous_actions).square().sum(dim=-1),
            "effort": -0.02 * data.applied_torque.square().sum(dim=-1),
            "saturation": -0.2 * ((load - 0.8) / 0.2).clamp_min(0).square().sum(dim=-1),
            "slam": -0.02 * data.root_lin_vel_b[:, 2].clamp_max(0).square(),
        }
        self.previous_height = height.clone()
        reward = sum(terms.values()) * self.step_dt
        self.extras["log"] = {f"Reward/{name}": value.mean() for name, value in terms.items()}
        self.extras["log"]["Metrics/standing_fraction"] = standing.mean()
        self.extras["log"]["Metrics/base_height"] = height.mean()
        self.extras["log"]["Metrics/tilt_level"] = torch.tensor(self.tilt_level, device=self.device)
        for k, kind in enumerate(POSES[:4]):
            mask = self.pose_kind == k
            if mask.any():
                self.extras["log"][f"Metrics/standing_from_{kind}"] = standing[mask].mean()
        self.last_metrics = {"standing": standing.detach(), "height": height.detach(), "upright": upright.detach()}
        return reward

    def _get_dones(self):
        invalid = ~torch.isfinite(self.robot.data.root_state_w).all(dim=-1)
        invalid |= ~torch.isfinite(self.robot.data.joint_pos).all(dim=-1)
        timeout = self.episode_length_buf >= self.max_episode_length - 1
        self.last_terminal = {"fallen": invalid.detach().clone(), "position": self.robot.data.root_pos_w.detach().clone()}
        return invalid, timeout

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        n = len(env_ids)
        kind = torch.randint(0, len(POSES), (n,), device=self.device)
        if self.cfg.evaluation and getattr(self.cfg, "getup_pose", None) in POSES:
            kind[:] = POSES.index(self.cfg.getup_pose)
        if getattr(self.cfg, "getup_curriculum", False) and not self.cfg.evaluation:
            ended = (self.pose_kind[env_ids] < 4) & (self.episode_length_buf[env_ids] > 10)
            if ended.sum() >= 32:
                success = self.standing_mask()[env_ids][ended].float().mean()
                if success > getattr(self.cfg, "getup_advance", 0.5):
                    self.tilt_level = min(1.0, self.tilt_level + 0.05)
        self.pose_kind[env_ids] = kind
        half = math.pi / 2 * (self.tilt_level * (0.5 + 0.5 * torch.rand(n, device=self.device)))
        roll = torch.zeros(n, device=self.device)
        pitch = torch.zeros(n, device=self.device)
        pitch = torch.where(kind == 0, -half, pitch)  # on its back
        pitch = torch.where(kind == 1, half, pitch)  # face down
        roll = torch.where(kind == 2, half, roll)
        roll = torch.where(kind == 3, -half, roll)
        yaw = (torch.rand(n, device=self.device) * 2 - 1) * math.pi
        lying = kind < 4
        rotation = quat_from_euler_xyz(roll, pitch, torch.zeros_like(yaw))
        heading = quat_from_euler_xyz(torch.zeros_like(yaw), torch.zeros_like(yaw), yaw)
        root = self.robot.data.default_root_state[env_ids].clone()
        root[:, 3:7] = quat_mul(heading, rotation)
        root[:, :3] += self.scene.env_origins[env_ids]
        if self.tilt_level < 1.0:
            # Pivot about the feet: the base stays stance_height from the soles along the tilted body axis.
            up = torch.stack([torch.sin(pitch), -torch.sin(roll) * torch.cos(pitch), torch.cos(roll) * torch.cos(pitch)], -1)
            from isaaclab.utils.math import quat_apply
            up = quat_apply(heading, up)
            base = self.scene.env_origins[env_ids] + up * self.stance_height
            base[:, 2] = base[:, 2].clamp_min(self.scene.env_origins[env_ids][:, 2] + 0.12)
            root[lying, :3] = base[lying]
        else:
            root[lying, 2] = self.scene.env_origins[env_ids][lying, 2] + 0.16  # dropped from ~16 cm, settles
        self.robot.write_root_pose_to_sim(root[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(torch.zeros_like(root[:, 7:]), env_ids)
        positions = self.robot.data.default_joint_pos[env_ids].clone()
        if not self.cfg.evaluation:
            noise = (torch.rand_like(positions[:, self.act_ids]) * 2 - 1) * 0.4
            positions[:, self.act_ids] += noise * lying[:, None]
        limits = self.robot.data.soft_joint_pos_limits[env_ids]
        positions = torch.clamp(positions, limits[..., 0], limits[..., 1])
        self.robot.write_joint_state_to_sim(positions, torch.zeros_like(positions), env_ids=env_ids)
        self.targets[env_ids] = positions
        self.robot.set_joint_position_target(positions, env_ids=env_ids)
        self.actions[env_ids] = 0
        self.previous_actions[env_ids] = 0
        self.previous_height[env_ids] = root[:, 2] - self.scene.env_origins[env_ids][:, 2]
