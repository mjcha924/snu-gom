"""Play a scripted greeting in simulation: the crouch policy balances while expressions/motions.py moves arms, head and height.

Standing only:   python -u scripts/express.py --motion wave --crouch policies/paw-crouch-v1/model.pt --out reports/express/wave
Walk, greet, walk: add --walk policies/paw-stride-v1/model.pt
"""
import argparse
import json
import math
import sys
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime

sys.path.insert(0, str(ROOT))
from expressions.motions import NEEDS_BARE_ARM, MOTIONS, duration, pose  # noqa: E402

SETTLE = 1.0  # s of standing under the crouch policy before and after the motion


def main():
    kit = configure_runtime("record")
    from isaaclab.app import AppLauncher

    ap = argparse.ArgumentParser()
    ap.add_argument("--motion", choices=sorted(MOTIONS), required=True)
    ap.add_argument("--crouch", type=Path, required=True)
    ap.add_argument("--walk", type=Path, help="walking policy for before and after; leave out to stand the whole time")
    ap.add_argument("--speed", type=float, default=0.17)
    ap.add_argument("--stand-seconds", type=float, default=2.0, help="walk policy stands this long after stopping before the handover")
    ap.add_argument("--walk-seconds", type=float, default=3.0)
    ap.add_argument("--blend", type=float, default=0.0, help="seconds to cross-fade joint targets at each policy switch (0 fell least)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--show-neck", action="store_true", help="diagnostic: let the policy see the scripted head offset (it then falls: "
                    "in training the neck pitch always mirrored the torso pitch)")
    ap.add_argument("--randomize-eval", action="store_true", help="random friction, mass, motor gain, noise and delay")
    AppLauncher.add_app_launcher_args(ap)
    args = ap.parse_args()
    args.headless, args.enable_cameras, args.kit_args = True, False, f"{kit} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import numpy as np
        import torch
        import warp
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.crouch_reference import crouch_table
        from snu_gom_walk.env import MODEL, GomEnv, GomEnvCfg
        from snu_gom_walk.model import MODEL_VERSION

        torch.set_num_threads(4)
        warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        crouch_saved = json.loads((args.crouch.resolve().parent / "config.json").read_text())
        walk_saved = json.loads((args.walk.resolve().parent / "config.json").read_text()) if args.walk else None
        saved = walk_saved or crouch_saved
        for config in filter(None, (walk_saved, crouch_saved)):
            if config["model_hashes"] != MODEL["hashes"]:
                raise ValueError("Saved robot model differs; set SNU_GOM_MODEL to the model the policies were trained on")
        if walk_saved:
            for key in ("stance_knee", "action_filter"):
                if walk_saved["settings"].get(key) != crouch_saved["settings"].get(key):
                    raise ValueError(f"walk and crouch policies differ in {key}")

        class ExpressEnv(GomEnv):
            """GomEnv that can present itself to the walk or the crouch policy, with scripted arm and head offsets on top."""

            def __init__(self, cfg, **kwargs):
                grid, table, _ = crouch_table(cfg.stance_knee, crouch_saved["settings"]["crouch_max_drop"])
                self._crouching, self.expression = False, None
                super().__init__(cfg, None, **kwargs)
                self.rows = torch.tensor(table, dtype=torch.float32, device=self.device)
                self.max_drop = float(grid[-1])
                self.drop = 0.0
                self.walk_scales = self.scales.clone()
                self.crouch_scales = torch.tensor([0.10, 0.15, 0.25, 0.25, 0.25] * 2, device=self.device)

            def stepping(self):
                return torch.zeros(self.num_envs, dtype=torch.bool, device=self.device) if self._crouching else super().stepping()

            def reference_positions(self):
                if not self._crouching:
                    return super().reference_positions()
                x = min(self.drop / self.max_drop, 1.0) * (len(self.rows) - 1)
                low = min(int(x), len(self.rows) - 2)
                return torch.lerp(self.rows[low], self.rows[low + 1], x - low).expand(self.num_envs, -1)

            def view(self, crouching):  # show the same state to the other policy, with the last action re-expressed
                self._crouching = crouching
                self.scales = self.crouch_scales if crouching else self.walk_scales
                self.actions = (self.targets[:, self.leg_ids] - self.reference_positions()) / self.scales

            def switch(self, crouching):
                self.drop = 0.0
                self.view(crouching)
                self.commands[:] = 0
                self.heading_mode[:] = False
                self.turn_mode[:] = False
                if not crouching:
                    self.schedule_index[:] = -1

            def target_of(self, policy, crouching):
                self.view(crouching)
                return self.reference_positions() + policy(wrapped.get_observations()).clamp(-1, 1) * self.scales

            def _pre_physics_step(self, actions):
                if self._crouching:
                    self.drop = min(self.expression["drop"] / 1000, self.max_drop) if self.expression else 0.0
                super()._pre_physics_step(actions)
                if self._crouching:
                    self.heading_mode[:] = False
                    self.commands[:] = 0
                    self.commands[:, 1] = self.drop

            def head_targets(self):
                base = super().head_targets()
                if not self.expression:
                    return base
                offset = torch.tensor([math.radians(self.expression["yaw"]), math.radians(self.expression["pitch"])], device=self.device)
                return torch.clamp(base + offset / self.neck_signs[:2], self.neck_limits[:2, 0], self.neck_limits[:2, 1])

            def _get_observations(self):
                out = super()._get_observations()
                if self.expression and not args.show_neck:  # hide the scripted head offset and its speed: ang vel 3, gravity 3, commands 3, joint pos 12 (neck last 2), joint vel 12
                    dt = 1e-3
                    ahead = pose(args.motion, self.expression_time + dt)
                    offset = torch.tensor([math.radians(self.expression[k]) for k in ("yaw", "pitch")], device=self.device) / self.neck_signs[:2]
                    speed = torch.tensor([math.radians(ahead[k] - self.expression[k]) / dt for k in ("yaw", "pitch")], device=self.device) / self.neck_signs[:2]
                    for obs in (out["policy"], out["critic"]):
                        obs[:, 19:21] -= offset
                        obs[:, 31:33] -= 0.25 * speed
                return out

            def arm_positions(self):
                base = super().arm_positions()
                if not self.expression:
                    return base
                forward = torch.tensor([math.radians(self.expression["left"]), math.radians(self.expression["right"])], device=self.device)
                return base + forward * torch.as_tensor(self.arm_signs, device=self.device, dtype=forward.dtype)

        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        cfg.task, cfg.relaxed_termination = "walk", True
        cfg.evaluation, cfg.randomize_in_evaluation = True, args.randomize_eval
        cfg.scene_layout, cfg.carpet = "flat", None
        walk_s = args.walk_seconds if walk_saved else 0.0
        start = walk_s + (args.stand_seconds if walk_saved else 0.0)  # stop walking, stand, then hand over
        begin = start + (args.blend if walk_saved else 0.0) + SETTLE
        end = begin + duration(args.motion)
        back = end + SETTLE
        total = back + (args.blend + walk_s + 2.0 if walk_saved else 0.0)
        if walk_saved:
            cfg.command_schedule = [[0.0, args.speed, None], [walk_s, 0.0, 0.0], [back + 0.5, args.speed, None], [back + 0.5 + walk_s, 0.0, 0.0]]
        else:
            cfg.command_schedule = [[0.0, 0.0, 0.0]]
        cfg.scene.num_envs, cfg.sim.device, cfg.episode_length_s, cfg.seed = args.envs, args.device, total + 2, args.seed
        configure_asset_cache(cfg, MODEL)
        env = ExpressEnv(cfg)
        if args.motion in NEEDS_BARE_ARM:  # simulation only: the URDF keeps its +-60 deg shoulder placeholder
            limits = torch.tensor([-math.radians(110), math.radians(110)], device=env.device).expand(env.num_envs, len(env.arm_ids), 2)
            env.robot.write_joint_position_limit_to_sim(limits, joint_ids=env.arm_ids)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)

        def load(config, path):
            runner = OnPolicyRunner(wrapped, config["agent"], log_dir=None, device=args.device)
            runner.load(str(path.resolve()))
            return runner.get_inference_policy()

        crouch = load(crouch_saved, args.crouch)
        walk = load(walk_saved, args.walk) if walk_saved else None
        obs, _ = wrapped.reset()
        if not walk_saved:
            env.switch(True)
            obs = wrapped.get_observations()
        record = {k: [] for k in ("time", "root_pos", "root_quat", "joint_pos", "joint_vel", "torque", "target", "contacts", "command")}
        fell = torch.full((args.envs,), -1.0, device=env.device)
        tilt_max = torch.zeros(args.envs, device=env.device)
        lifted = torch.zeros(args.envs, device=env.device)
        arm_error, heights = [], []
        for i in range(round(total / env.step_dt)):
            t = i * env.step_dt
            if walk_saved and abs(t - start) < 1e-3:
                env.switch(True)
                obs = wrapped.get_observations()
            if walk_saved and abs(t - back) < 1e-3:
                env.switch(False)
                obs = wrapped.get_observations()
            env.expression = pose(args.motion, t - begin) if begin <= t < end else None
            env.expression_time = t - begin
            since = min([t - s for s in (start, back) if walk_saved and t >= s - 1e-6] + [99.0])
            with torch.no_grad():
                if args.blend and since < args.blend:
                    new = env._crouching
                    w = min(1.0, (since + env.step_dt) / args.blend)
                    from_walk, from_crouch = env.target_of(walk, False), env.target_of(crouch, True)
                    goal = (1 - w) * (from_walk if new else from_crouch) + w * (from_crouch if new else from_walk)
                    env.view(new)
                    env.scales = torch.full_like(env.scales, 2.0)  # wide scale, so the blended target is never clipped
                    obs, _, _, _ = wrapped.step((goal - env.reference_positions()) / env.scales)
                    env.view(new)
                    obs = wrapped.get_observations()
                else:
                    obs, _, _, _ = wrapped.step((crouch if env._crouching else walk)(obs))
            new_falls = (env.last_terminal["fallen"] & (fell < 0)).nonzero().flatten()
            fell[new_falls] = t
            for j in new_falls.tolist()[:3]:  # why: body touch, height or tilt, as in GomEnv._get_dones
                force = env.last_terminal["body_contact_forces"][j, env.nonfoot_ids].norm(dim=-1)
                print(f"FELL t={t:.2f} height {env.last_terminal['position'][j, 2]:.3f} m, {force.max():.1f} N on {env.contacts.body_names[env.nonfoot_ids[int(force.argmax())]]}", flush=True)
            data, ok = env.robot.data, fell < 0
            if begin <= t < end:
                tilt = torch.rad2deg(torch.atan2(data.projected_gravity_b[:, 1], -data.projected_gravity_b[:, 2]).abs())
                tilt_max = torch.maximum(tilt_max, tilt * ok)
                lifted += (env.foot_state()[0].sum(dim=-1) < 2).float() * ok * env.step_dt
                arm_error.append((data.joint_pos[0, env.arm_ids] - env.targets[0, env.arm_ids]).abs().max().item())
                heights.append(data.root_pos_w[0, 2].item())
            if ok[0]:
                record["time"].append(t + env.step_dt)
                record["root_pos"].append((data.root_pos_w[0] - env.scene.env_origins[0]).cpu().numpy())
                for key, value in (("root_quat", data.root_quat_w), ("joint_pos", data.joint_pos), ("joint_vel", data.joint_vel),
                                   ("torque", data.applied_torque), ("target", data.joint_pos_target)):
                    record[key].append(value[0].cpu().numpy())
                record["contacts"].append(env.foot_state()[0][0].cpu().numpy())
                record["command"].append(env.commands[0].cpu().numpy().copy())
        args.out.mkdir(parents=True, exist_ok=True)
        tag = "rand" if args.randomize_eval else "nominal"
        np.savez_compressed(args.out / f"episode_{tag}.npz", joint_names=np.array(env.robot.joint_names),
                            effort_limits=np.zeros(len(env.robot.joint_names)), model_version=MODEL_VERSION,
                            motion=args.motion, motion_start=begin, motion_end=end, **{k: np.array(v) for k, v in record.items()})
        ok = fell < 0
        result = {
            "motion": args.motion, "walked": bool(walk_saved), "randomized": args.randomize_eval, "envs": args.envs,
            "survived": int(ok.sum()), "fell_at_s": sorted(round(float(v), 2) for v in fell[~ok]), "motion_window_s": [begin, round(end, 2)],
            "max_roll_deg_mean_worst": [round(tilt_max[ok].mean().item(), 1), round(tilt_max[ok].max().item(), 1)] if ok.any() else None,
            "one_foot_up_s_mean": round(lifted[ok].mean().item(), 2) if ok.any() else None,
            "arm_error_deg_max_env0": round(math.degrees(max(arm_error)), 1), "height_range_mm_env0": round(1000 * (max(heights) - min(heights)), 1),
        }
        (args.out / f"result_{tag}.json").write_text(json.dumps(result, indent=2) + "\n")
        print("EXPRESS", json.dumps(result), flush=True)
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
