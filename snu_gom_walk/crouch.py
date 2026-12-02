"""Crouch task: follow a commanded body drop with both feet planted, then stand back up.

The baseline joint targets come from crouch_reference.crouch_table(). The policy (10 leg joints, same observations as
walking) adds corrections on top. commands[:, 1] carries the current drop in metres; commands[:, 0] stays 0 so nothing
steps or swings an arm.
"""

import torch

from .crouch_reference import crouch_table
from .env import GomEnv


class GomCrouchEnv(GomEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        cfg.task = "crouch"
        cfg.relaxed_termination = True  # the standing height limit (0.10 m) is too close to the bottom of the crouch
        grid, table, leans = crouch_table(cfg.stance_knee, getattr(cfg, "crouch_max_drop", 0.06))
        super().__init__(cfg, render_mode, **kwargs)
        self.max_drop = float(grid[-1])
        self.crouch_rows = torch.tensor(table, dtype=torch.float32, device=self.device)
        self.lean_rows = torch.tensor(leans, dtype=torch.float32, device=self.device)
        self.drop = torch.zeros(self.num_envs, device=self.device)
        self.drop_goal = torch.zeros(self.num_envs, device=self.device)
        self.drop_rate = torch.full((self.num_envs,), 0.04, device=self.device)
        self.hold_timer = torch.ones(self.num_envs, device=self.device)
        self.scales = torch.tensor([0.10, 0.15, 0.25, 0.25, 0.25] * 2, device=self.device)

    def stepping(self):
        return torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def reference_positions(self):
        if not hasattr(self, "crouch_rows"):
            return self.robot.data.default_joint_pos[:, self.leg_ids]
        x = (self.drop / self.max_drop).clamp(0, 1) * (len(self.crouch_rows) - 1)
        low = x.floor().long().clamp_max(len(self.crouch_rows) - 2)
        return torch.lerp(self.crouch_rows[low], self.crouch_rows[low + 1], (x - low)[:, None])

    def target_lean(self):
        x = (self.drop / self.max_drop).clamp(0, 1) * (len(self.lean_rows) - 1)
        low = x.floor().long().clamp_max(len(self.lean_rows) - 2)
        return torch.lerp(self.lean_rows[low], self.lean_rows[low + 1], x - low)

    def _update_drop(self):
        if self.cfg.evaluation:  # command_schedule rows: [time, drop in metres]
            t = self.episode_length_buf * self.step_dt
            for start, goal in (self.cfg.command_schedule or [[1.0, self.max_drop], [5.0, 0.0]]):
                self.drop_goal = torch.where(t >= start, torch.full_like(t, min(goal, self.max_drop), dtype=torch.float32), self.drop_goal)
        else:
            arrived = (self.drop - self.drop_goal).abs() < 1e-5
            self.hold_timer -= self.step_dt * arrived
            ids = (arrived & (self.hold_timer <= 0)).nonzero(as_tuple=False).squeeze(-1)
            if len(ids):
                u = torch.rand(len(ids), device=self.device)
                goal = torch.where(u < 0.3, 0.0, torch.where(u > 0.7, 1.0, torch.rand(len(ids), device=self.device)))
                self.drop_goal[ids] = goal * self.max_drop
                self.drop_rate[ids] = 0.02 + 0.05 * torch.rand(len(ids), device=self.device)
                self.hold_timer[ids] = 0.5 + 2.0 * torch.rand(len(ids), device=self.device)
        step = self.drop_rate * self.step_dt
        self.drop = self.drop + torch.minimum(torch.maximum(self.drop_goal - self.drop, -step), step)
        self.commands[:, 0] = 0
        self.commands[:, 1] = self.drop
        self.commands[:, 2] = 0

    def _pre_physics_step(self, actions):
        self._update_drop()
        super()._pre_physics_step(actions)

    def _get_rewards(self):
        data = self.robot.data
        contacts, _ = self.foot_state()
        # projected gravity x is sin(pitch), + = nose down
        tilt = (data.projected_gravity_b[:, 0] - self.target_lean().sin()).square() + data.projected_gravity_b[:, 1].square()
        error = data.root_pos_w[:, 2] - (self.stance_height - self.drop)
        slip = (data.body_lin_vel_w[:, self.foot_ids, :2].square().sum(dim=-1) * contacts).sum(dim=-1)
        load = data.applied_torque[:, self.leg_ids].abs() / self.leg_effort_limits
        excess = ((load - self.cfg.saturation_threshold) / (1 - self.cfg.saturation_threshold)).clamp_min(0)
        terms = {
            "alive": torch.ones_like(error),
            "height": 4.0 * torch.exp(-(error / 0.008).square()) - 100.0 * error.square(),
            "level": 2.0 * torch.exp(-tilt / 0.01),
            "feet_down": 1.0 * (contacts.sum(dim=-1) == 2).float(),
            "still": -1.0 * data.root_lin_vel_b[:, :2].square().sum(dim=-1) - 0.05 * data.root_ang_vel_b.square().sum(dim=-1),
            "slip": -50.0 * slip,
            "action_rate": -self.cfg.action_rate_weight * (self.actions - self.previous_actions).square().sum(dim=-1),
            "effort": -0.05 * data.applied_torque[:, self.leg_ids].square().sum(dim=-1),
            "saturation": -max(self.cfg.saturation_penalty, 0.0) * excess.square().sum(dim=-1),
        }
        reward = sum(terms.values()) * self.step_dt - 2.0 * self.reset_terminated.float()
        self.episode_returns += reward
        self.extras["log"] = {f"Reward/{name}": value.mean() for name, value in terms.items()}
        self.extras["log"]["Metrics/height_error_mm"] = 1000 * error.abs().mean()
        deep = self.drop > 0.8 * self.max_drop
        if deep.any():
            self.extras["log"]["Metrics/deep_height_error_mm"] = 1000 * error[deep].abs().mean()
            self.extras["log"]["Metrics/deep_peak_load"] = load[deep].max(dim=-1).values.mean()
        self.last_metrics = {"height_error": error.detach(), "drop": self.drop.detach().clone()}
        return reward

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        if hasattr(self, "drop"):
            ids = self.robot._ALL_INDICES if env_ids is None else env_ids
            self.drop[ids] = 0
            self.drop_goal[ids] = 0
            self.hold_timer[ids] = 0.3 + torch.rand(len(ids), device=self.device)
