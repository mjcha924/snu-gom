"""Protective fall: when a push is too big to recover from, go down in a way that spares the head and motors.

Meant to take over from the walk or stand policy when a fall is detected (on hardware: tilt or tilt rate
past a threshold). Each episode starts standing with a sudden push of 0.4-1.0 m/s in a random direction,
plus up to 15 deg of tilt the same way; the policy controls legs, neck and arms (as skills/sitstand.py).

Rewards: keep the head off the floor and land it softly when it does touch; land the torso softly; keep
motors away from stall torque and speed; come to rest. Nothing rewards a particular landing pose, so
the policy may sit down, crouch or put the arms out, whichever spares the head and motors most. If the
push turns out recoverable, staying up is fine too (no impacts at all).
"""

import math

import torch
from isaaclab.utils.math import quat_from_euler_xyz, quat_mul

from skills.sitstand import GomSitStandEnv
from snu_gom_walk.env import GomEnv


class GomFallEnv(GomSitStandEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self.command[:] = 0.0
        self.peak_head = torch.zeros(self.num_envs, device=self.device)
        self.peak_base = torch.zeros(self.num_envs, device=self.device)
        self.push_speed = torch.zeros(self.num_envs, device=self.device)
        self.no_load = torch.tensor([8.48 if ("hip_pitch" in n or "knee" in n) else 10.8
                                     for n in self.robot.joint_names], device=self.device)[self.act_ids]
        self.stall = torch.tensor([0.93 if ("hip_pitch" in n or "knee" in n) else 0.537
                                   for n in self.robot.joint_names], device=self.device)[self.act_ids]

    def _pre_physics_step(self, actions):
        super()._pre_physics_step(actions)
        self.command[:] = 0.0  # no sit/stand command in this task; the observation slot stays 0

    def _get_dones(self):  # falling is the task: episodes always run their full 3 s
        invalid = ~torch.isfinite(self.robot.data.root_state_w).all(dim=-1)
        invalid |= ~torch.isfinite(self.robot.data.joint_pos).all(dim=-1)
        timeout = self.episode_length_buf >= self.max_episode_length - 1
        self.last_terminal = {"fallen": invalid.detach().clone(), "position": self.robot.data.root_pos_w.detach().clone()}
        return invalid, timeout

    def contact_peaks(self):
        history = self.contacts.data.net_forces_w_history  # (envs, history, bodies, 3)
        head = torch.linalg.vector_norm(history[:, :, self.head_contact_ids], dim=-1).amax(dim=(1, 2))
        base = torch.linalg.vector_norm(history[:, :, self.base_contact_ids], dim=-1).amax(dim=(1, 2))
        return head, base

    def _get_rewards(self):
        data = self.robot.data
        head, base = self.contact_peaks()
        self.peak_head = torch.maximum(self.peak_head, head)
        self.peak_base = torch.maximum(self.peak_base, base)
        load = data.applied_torque[:, self.act_ids].abs() / self.stall
        speed = data.joint_vel[:, self.act_ids].abs() / self.no_load
        t = self.episode_length_buf * self.step_dt
        moving = torch.linalg.vector_norm(data.root_lin_vel_w, dim=-1) + 0.1 * torch.linalg.vector_norm(data.root_ang_vel_w, dim=-1)
        w = getattr(self.cfg, "fall_weights", None) or {}
        terms = {
            "head_touch": -w.get("head_touch", 1.0) * (head > 1.0).float(),
            "head_impact": -w.get("head_impact", 2.0) * (head / self.weight).square(),
            "torso_impact": -1.0 * ((base - 2.0 * self.weight) / self.weight).clamp_min(0).square(),
            "motor_torque": -w.get("motor_torque", 0.5) * ((load - w.get("load_free", 0.8)) / 0.2).clamp_min(0).square().sum(dim=-1),
            "motor_speed": -0.5 * ((speed - 0.8) / 0.2).clamp_min(0).square().sum(dim=-1),
            "at_rest": 1.0 * torch.exp(-moving.square() / 0.01) * (t > 1.5).float(),
            "action_rate": -0.05 * (self.actions - self.previous_actions).square().sum(dim=-1),
        }
        reward = sum(terms.values()) * self.step_dt
        upright = -data.projected_gravity_b[:, 2]
        log = {f"Reward/{name}": value.mean() for name, value in terms.items()}
        log["Metrics/head_touching"] = (head > 1.0).float().mean()
        log["Metrics/upright_fraction"] = (upright > 0.9).float().mean()
        done = self.episode_length_buf >= self.max_episode_length - 2
        if done.any():
            log["Metrics/peak_head_force_x_weight"] = (self.peak_head[done] / self.weight).mean()
            log["Metrics/peak_torso_force_x_weight"] = (self.peak_base[done] / self.weight).mean()
            log["Metrics/head_touched_episodes"] = (self.peak_head[done] > 1.0).float().mean()
        self.extras["log"] = log
        self.last_metrics = {"head_force": head.detach(), "base_force": base.detach(), "upright": upright.detach(),
                             "height": self.height().detach(), "load": load.max(dim=-1).values.detach(),
                             "speed": speed.max(dim=-1).values.detach(),
                             "standing": self.standing_mask().float().detach(), "sitting": self.sitting_mask().float().detach()}
        return reward

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        GomEnv._reset_idx(self, env_ids)  # standing at the stance pose
        n = len(env_ids)
        self.iteration = int(self.common_step_counter // 24)
        fixed = getattr(self.cfg, "fall_push", None) if self.cfg.evaluation else None
        angle = torch.rand(n, device=self.device) * 2 * math.pi
        if fixed is not None:
            size = torch.full((n,), fixed[0], device=self.device)
            angle = torch.full((n,), math.radians(fixed[1]), device=self.device)
        else:
            size = 0.4 + 0.6 * torch.rand(n, device=self.device)
        tilt = math.radians(15) * torch.rand(n, device=self.device) * (fixed is None)
        # tilt toward the push: a push along +x pitches the top forward (positive pitch about +y)
        roll = -tilt * angle.sin()
        pitch = tilt * angle.cos()
        root = self.robot.data.default_root_state[env_ids].clone()
        root[:, :3] += self.scene.env_origins[env_ids]
        root[:, 3:7] = quat_mul(root[:, 3:7], quat_from_euler_xyz(roll, pitch, torch.zeros_like(roll)))
        velocity = torch.zeros(n, 6, device=self.device)
        velocity[:, 0] = size * angle.cos()
        velocity[:, 1] = size * angle.sin()
        self.robot.write_root_pose_to_sim(root[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(velocity, env_ids)
        positions = self.robot.data.default_joint_pos[env_ids].clone()
        self.robot.write_joint_state_to_sim(positions, torch.zeros_like(positions), env_ids=env_ids)
        self.targets[env_ids] = positions
        self.robot.set_joint_position_target(positions, env_ids=env_ids)
        self.actions[env_ids] = 0
        self.previous_actions[env_ids] = 0
        self.last_raw_actions[env_ids] = 0
        self.command[env_ids] = 0
        self.since_flip[env_ids] = 0
        self.flip_timer[env_ids] = 1e9
        self.start_kind[env_ids] = 0
        self.previous_height[env_ids] = root[:, 2] - self.scene.env_origins[env_ids, 2]
        self.peak_head[env_ids] = 0
        self.peak_base[env_ids] = 0
        self.push_speed[env_ids] = size
