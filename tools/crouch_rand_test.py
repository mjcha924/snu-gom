"""Crouch-only survival over many randomized robots: python -u tools/crouch_rand_test.py --checkpoint <model.pt> [--envs 128] [--no-disturbances] [--no-random]"""
import argparse, json, sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd() / "scripts"))
from runtime import ROOT, close_app, configure_asset_cache, configure_runtime  # noqa: E402

def main():
    kit = configure_runtime("record")
    from isaaclab.app import AppLauncher
    ap = argparse.ArgumentParser(); ap.add_argument("--checkpoint", type=Path, required=True); ap.add_argument("--envs", type=int, default=128)
    ap.add_argument("--no-disturbances", action="store_true"); ap.add_argument("--no-random", action="store_true")
    AppLauncher.add_app_launcher_args(ap); args = ap.parse_args()
    args.headless = True; args.enable_cameras = False; args.kit_args = f"{kit} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import torch, warp
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.env import GomEnvCfg, MODEL
        from snu_gom_walk.crouch import GomCrouchEnv
        torch.set_num_threads(4); warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        saved = json.loads((args.checkpoint.resolve().parent / "config.json").read_text())
        cfg = GomEnvCfg()
        for k, v in saved["settings"].items(): setattr(cfg, k, v)
        cfg.evaluation = True; cfg.randomize_in_evaluation = not args.no_random
        if args.no_disturbances: cfg.randomize_disturbances = False
        cfg.scene.num_envs = args.envs; cfg.sim.device = args.device; cfg.episode_length_s = 13.0
        cfg.command_schedule = [[0.0, 0.0], [3.0, 1.0], [7.0, 0.0]]
        configure_asset_cache(cfg, MODEL)
        env = GomCrouchEnv(cfg); w = RslRlVecEnvWrapper(env, clip_actions=1.0)
        r = OnPolicyRunner(w, saved["agent"], log_dir=None, device=args.device); r.load(str(args.checkpoint.resolve())); pol = r.get_inference_policy()
        obs, _ = w.reset(); fell = torch.full((args.envs,), -1.0, device=env.device)
        for i in range(round(11 / env.step_dt)):
            with torch.no_grad(): obs, _, _, _ = w.step(pol(obs))
            f = env.last_terminal["fallen"] & (fell < 0); fell[f] = i * env.step_dt
        bad = fell >= 0; fr = env.robot.root_physx_view.get_material_properties()[:, :, 0].mean(1).to(env.device)
        dm = env.delay_mask
        t = sorted(round(float(v), 1) for v in fell[bad])
        print(f"CROUCH random={not args.no_random} disturbances={not args.no_disturbances}: survived {int((~bad).sum())}/{args.envs}; delay fell {int((bad & dm).sum())}/{int(dm.sum())}, no delay {int((bad & ~dm).sum())}/{int((~dm).sum())}; friction fell {fr[bad].mean().item():.2f} ok {fr[~bad].mean().item():.2f}; fall times {t}", flush=True)
    finally:
        close_app(launcher)
if __name__ == "__main__": main()
