"""Walk -> stop -> crouch -> stand -> walk by swapping two saved policies in one simulation (no training code changes).

Run from the repository root:
  SNU_GOM_MODEL=v2_direct_rom python -u tools/skill_switch.py --walk policies/rom-walk-v1/model.pt \
      --crouch policies/crouch-v1/model.pt --out out/switch --envs 256 --randomize-eval --blend 1.0

--blend cross-fades the two policies' joint targets at each switch. Without it about half of the randomized robots fall
forward at the first switch; with 1.0 s they stay up (see docs/experiments/crouch-v1.md)."""
import argparse, json, sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd() / "scripts"))
from runtime import ROOT, close_app, configure_asset_cache, configure_runtime  # noqa: E402

def main():
    kit = configure_runtime("record")
    from isaaclab.app import AppLauncher
    ap = argparse.ArgumentParser()
    ap.add_argument("--walk", type=Path, required=True); ap.add_argument("--crouch", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True); ap.add_argument("--envs", type=int, default=16)
    ap.add_argument("--speed", type=float, default=0.13); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--randomize-eval", action="store_true")
    ap.add_argument("--blend", type=float, default=0.0, help="seconds over which the two policies' joint targets are cross-faded at each switch")
    ap.add_argument("--hold", action="store_true", help="diagnostic: switch to the crouch policy but stay standing")
    ap.add_argument("--still", action="store_true", help="diagnostic: crouch policy from the first step, walking settings")
    AppLauncher.add_app_launcher_args(ap); args = ap.parse_args()
    args.headless = True; args.enable_cameras = False; args.kit_args = f"{kit} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import numpy as np, torch, warp
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.crouch_reference import crouch_table
        from snu_gom_walk.env import GomEnv, GomEnvCfg, MODEL
        from snu_gom_walk.model import MODEL_VERSION
        torch.set_num_threads(4); warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        ws = json.loads((args.walk.resolve().parent / "config.json").read_text())
        cs = json.loads((args.crouch.resolve().parent / "config.json").read_text())
        assert ws["settings"]["stance_knee"] == cs["settings"]["stance_knee"]
        assert ws["settings"].get("action_filter") == cs["settings"].get("action_filter")
        print("walk trained on", ws["robot_model"], "| crouch on", cs["robot_model"], "| testing on", MODEL_VERSION, flush=True)

        class SkillEnv(GomEnv):
            def __init__(self, cfg, **kw):
                grid, table, _ = crouch_table(cfg.stance_knee, cs["settings"]["crouch_max_drop"])
                self._crouching = False
                super().__init__(cfg, None, **kw)
                self.rows = torch.tensor(table, dtype=torch.float32, device=self.device); self.max_drop = float(grid[-1])
                self.drop = torch.zeros(self.num_envs, device=self.device); self.goal = 0.0
                self.walk_scales = self.scales.clone()
                self.crouch_scales = torch.tensor([0.10, 0.15, 0.25, 0.25, 0.25] * 2, device=self.device)
            def stepping(self):
                return torch.zeros(self.num_envs, dtype=torch.bool, device=self.device) if self._crouching else super().stepping()
            def reference_positions(self):
                if not self._crouching:
                    return super().reference_positions()
                x = (self.drop / self.max_drop).clamp(0, 1) * (len(self.rows) - 1); lo = x.floor().long().clamp_max(len(self.rows) - 2)
                return torch.lerp(self.rows[lo], self.rows[lo + 1], (x - lo)[:, None])
            def switch(self, crouching):  # keep joint targets, re-express the last action for the new policy
                self._crouching = crouching; self.drop[:] = 0; self.goal = 0.0
                self.scales = self.crouch_scales if crouching else self.walk_scales
                self.commands[:] = 0; self.heading_mode[:] = False; self.turn_mode[:] = False
                self.actions = (self.targets[:, self.leg_ids] - self.reference_positions()) / self.scales
                if not crouching: self.schedule_index[:] = -1
            def mode(self, crouching):  # view the same state as the walk or the crouch policy sees it
                self._crouching = crouching; self.scales = self.crouch_scales if crouching else self.walk_scales
                self.actions = (self.targets[:, self.leg_ids] - self.reference_positions()) / self.scales
            def target_of(self, policy, crouching):
                self.mode(crouching); a = policy(wrapped.get_observations()).clamp(-1, 1)
                return self.reference_positions() + a * self.scales
            def _get_dones(self):
                out = super()._get_dones(); d = self.robot.data
                f = self.contacts.data.net_forces_w[:, self.nonfoot_ids].norm(dim=-1)
                self.why = (d.root_pos_w[:, 2].clone(), -d.projected_gravity_b[:, 2].clone(), f.max(dim=-1).values.clone(), f.argmax(dim=-1).clone(), d.projected_gravity_b[:, :2].clone()); return out
            def _pre_physics_step(self, actions):
                if self._crouching:
                    step = 0.04 * self.step_dt; self.drop += (self.goal - self.drop).clamp(-step, step)
                super()._pre_physics_step(actions)
                if self._crouching:
                    self.heading_mode[:] = False; self.commands[:] = 0; self.commands[:, 1] = self.drop

        cfg = GomEnvCfg()
        for k, v in ws["settings"].items(): setattr(cfg, k, v)
        cfg.evaluation = True; cfg.randomize_in_evaluation = args.randomize_eval; cfg.scene_layout = "flat"; cfg.carpet = None
        cfg.command_schedule = [[0.0, args.speed, None], [6.0, 0.0, 0.0], [15.0, args.speed, None], [21.0, 0.0, 0.0]]
        cfg.scene.num_envs = args.envs; cfg.sim.device = args.device; cfg.episode_length_s = 25.0; cfg.seed = args.seed
        configure_asset_cache(cfg, MODEL)
        env = SkillEnv(cfg); wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        def load(saved, path):
            r = OnPolicyRunner(wrapped, saved["agent"], log_dir=None, device=args.device); r.load(str(path.resolve())); return r.get_inference_policy()
        walk, crouch = load(ws, args.walk), load(cs, args.crouch)
        obs, _ = wrapped.reset()
        rec = {k: [] for k in ["time", "root_pos", "root_quat", "joint_pos", "joint_vel", "torque", "target", "contacts", "command"]}
        if args.still: env.switch(True); obs = wrapped.get_observations()
        fell = torch.full((args.envs,), -1.0, device=env.device); zs = []
        for i in range(round(24 / env.step_dt)):
            t = i * env.step_dt
            if abs(t - 7.96) < 1e-3:
                fp = env.robot.data.body_pos_w[:, env.foot_ids, :2]; foot0 = 1000 * (fp[:, 0] - fp[:, 1])
            if abs(t - 8.0) < 1e-3: env.switch(True); obs = wrapped.get_observations()
            if abs(t - 8.5) < 1e-3 and not args.hold: env.goal = env.max_drop
            if abs(t - 12.0) < 1e-3: env.goal = 0.0
            if abs(t - 14.5) < 1e-3: env.switch(False); obs = wrapped.get_observations()
            since = min([t - s for s in (8.0, 14.5) if t >= s - 1e-6] + [99.0])
            with torch.no_grad():
                if args.blend and since < args.blend:
                    new = env._crouching; w = min(1.0, (since + env.step_dt) / args.blend)
                    tw, tc = env.target_of(walk, False), env.target_of(crouch, True)
                    goal = (1 - w) * (tw if new else tc) + w * (tc if new else tw)
                    env.mode(new); env.scales = torch.full_like(env.scales, 2.0)  # wide scale: the blended target is never clipped
                    act = (goal - env.reference_positions()) / env.scales
                    obs, _, dones, _ = wrapped.step(act)
                    env.mode(new); obs = wrapped.get_observations()
                else:
                    obs, _, dones, _ = wrapped.step((crouch if env._crouching else walk)(obs))
            f = env.last_terminal["fallen"] & (fell < 0); fell[f] = t
            for j in f.nonzero().flatten().tolist()[:6]:
                if t > 8: h, u, n, b, g = env.why; print(f"WHY t={t:.2f} height {h[j]:.3f} upright {u[j]:.2f} tilt x/y {g[j,0]:.2f}/{g[j,1]:.2f} nonfoot {n[j]:.1f} N on {env.contacts.body_names[env.nonfoot_ids[b[j]]]}", flush=True)
            d = env.robot.data; zs.append(d.root_pos_w[:, 2].clone())
            if fell[0] < 0:
                rec["time"].append(t + env.step_dt); rec["root_pos"].append((d.root_pos_w[0] - env.scene.env_origins[0]).cpu().numpy())
                for k, v in (("root_quat", d.root_quat_w), ("joint_pos", d.joint_pos), ("joint_vel", d.joint_vel), ("torque", d.applied_torque), ("target", d.joint_pos_target)): rec[k].append(v[0].cpu().numpy())
                rec["contacts"].append(env.foot_state()[0][0].cpu().numpy()); rec["command"].append(env.commands[0].cpu().numpy().copy())
        args.out.mkdir(parents=True, exist_ok=True); tag = "rand" if args.randomize_eval else "nominal"
        np.savez_compressed(args.out / f"episode_{tag}.npz", joint_names=np.array(env.robot.joint_names), effort_limits=np.zeros(len(env.robot.joint_names)), model_version=MODEL_VERSION, **{k: np.array(v) for k, v in rec.items()})
        if args.randomize_eval:
            dm = env.delay_mask; kp = torch.zeros(args.envs, device=env.device)
            for act in env.robot.actuators.values():
                if hasattr(act, "kp"): kp = act.kp[:, 0]
            bad = fell >= 0
            print(f"FALLS delay: {int((bad & dm).sum())}/{int(dm.sum())}, no delay: {int((bad & ~dm).sum())}/{int((~dm).sum())}; mean P gain fell {kp[bad].mean().item():.0f} ok {kp[~bad].mean().item():.0f}", flush=True)
            print("FOOT x/y offset L-R before crouch (mm), fell vs ok:", foot0[bad].mean(0).tolist(), foot0[~bad].mean(0).tolist(), "abs x", foot0[bad, 0].abs().mean().item(), foot0[~bad, 0].abs().mean().item(), flush=True)
        z = torch.stack(zs); ok = fell < 0; x = env.robot.data.root_pos_w[:, 0] - env.scene.env_origins[:, 0]
        drop = z[round(7.9 / env.step_dt)] - z[round(11.5 / env.step_dt)]
        print(f"SWITCH {tag}: survived {int(ok.sum())}/{args.envs}; fell at {sorted(round(float(v), 2) for v in fell[~ok])}; drop mm (survivors) {1000 * drop[ok].mean().item():.1f}; x end {x[ok].mean().item():.2f} m", flush=True)
    finally:
        close_app(launcher)

if __name__ == "__main__":
    main()
