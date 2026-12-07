"""Record a training-environment episode for deploy/replay.py: sensor readings, policy input, action, joint targets.

Runs the policy in the same Isaac Lab environment it was trained in (evaluation settings, no randomization), one robot,
and saves every control step to deploy/replays/<scenario>.npz. Then compares the runtime against it.

    python deploy/check_replay.py --scenario walk          # paw-stride-v2: walk, turn 90 deg, walk while turning, stop
    python deploy/check_replay.py --scenario all

SNU_GOM_MODEL=v2_direct_paw; sitdown and fall also need SNU_GOM_SHELL (the private shell collision files).
"""

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from runtime import close_app, configure_asset_cache, configure_runtime  # noqa: E402

SCENARIOS = {
    "walk": {"policy": "paw-stride-v2", "seconds": 12.0,
             "schedule": [[0.0, 0.17, None], [3.0, 0.0, "turn:90"], [7.5, 0.12, 0.3], [10.5, 0.0, 0.0]]},
    "crouch": {"policy": "paw-crouch-v1", "seconds": 7.0, "schedule": [[1.0, 0.06], [5.0, 0.0]]},
    "sitdown": {"policy": "paw-sitdown-v1", "seconds": 4.0, "schedule": [[0, 1]]},
    "fall": {"policy": "paw-fall-v1", "seconds": 3.0, "push": [0.8, 0.0]},
}


def main():
    kit = configure_runtime("check_replay")
    from isaaclab.app import AppLauncher

    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", choices=sorted(SCENARIOS) + ["all"], required=True)
    ap.add_argument("--out", type=Path, default=ROOT / "deploy/replays")
    AppLauncher.add_app_launcher_args(ap)
    args = ap.parse_args()
    args.headless, args.kit_args = True, f"{kit} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import numpy as np
        import torch
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.env import MODEL, GomEnvCfg

        names = sorted(SCENARIOS) if args.scenario == "all" else [args.scenario]
        if len(names) > 1:
            raise SystemExit("Isaac Lab runs one environment per process: run each scenario separately")
        name = names[0]
        scenario = SCENARIOS[name]
        folder = ROOT / "policies" / scenario["policy"]
        saved = json.loads((folder / "config.json").read_text())
        if saved["model_hashes"] != MODEL["hashes"]:
            raise ValueError("Saved robot model differs; set SNU_GOM_MODEL to the model the policy was trained on")
        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        cfg.evaluation, cfg.randomize_in_evaluation = True, False
        cfg.scene_layout, cfg.carpet = "flat", None
        cfg.scene.num_envs, cfg.sim.device, cfg.episode_length_s, cfg.seed = 1, args.device, scenario["seconds"] + 2, 0
        task = saved["settings"]["task"]
        configure_asset_cache(cfg, MODEL)
        if task == "walk":
            from snu_gom_walk.env import GomEnv

            cfg.command_schedule = scenario["schedule"]
            env = GomEnv(cfg)
        elif task == "crouch":
            from snu_gom_walk.crouch import GomCrouchEnv

            cfg.command_schedule = scenario["schedule"]
            env = GomCrouchEnv(cfg)
        elif task == "sitstand":
            from skills.sitstand import GomSitStandEnv

            cfg.sit_start, cfg.sit_schedule = "standing", scenario["schedule"]
            env = GomSitStandEnv(cfg)
        else:
            from skills.fall import GomFallEnv

            cfg.fall_push = scenario["push"]
            env = GomFallEnv(cfg)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        runner = OnPolicyRunner(wrapped, saved["agent"], log_dir=None, device=args.device)
        runner.load(str(folder / "model.pt"))
        policy = runner.get_inference_policy()
        obs, _ = wrapped.reset()
        data = env.robot.data
        record = {k: [] for k in ("obs", "action", "targets", "joint_pos", "joint_vel", "quat", "ang_vel", "gravity",
                                  "schedule_index", "drop_goal")}
        init = {"init_targets": env.targets[0].cpu().numpy().copy(), "init_commands": env.commands[0].cpu().numpy().copy()}
        for _ in range(round(scenario["seconds"] / env.step_dt)):
            record["joint_pos"].append(data.joint_pos[0].cpu().numpy().copy())
            record["joint_vel"].append(data.joint_vel[0].cpu().numpy().copy())
            record["quat"].append(data.root_quat_w[0].cpu().numpy().copy())
            record["ang_vel"].append(data.root_ang_vel_b[0].cpu().numpy().copy())
            record["gravity"].append(data.projected_gravity_b[0].cpu().numpy().copy())
            record["obs"].append(obs["policy"][0].cpu().numpy().copy())
            with torch.inference_mode():
                action = policy(obs)
                record["action"].append(action[0].cpu().numpy().copy())
                obs, _, dones, _ = wrapped.step(action)
            record["targets"].append(env.targets[0].cpu().numpy().copy())
            record["schedule_index"].append(int(env.schedule_index[0]))
            record["drop_goal"].append(float(env.drop_goal[0]) if hasattr(env, "drop_goal") else 0.0)
            if bool(dones[0]):
                raise RuntimeError("episode ended early (fall or reset): the recording would mix two episodes")
        args.out.mkdir(parents=True, exist_ok=True)
        path = args.out / f"{name}.npz"
        np.savez_compressed(path, policy=scenario["policy"], joint_names=np.array(env.robot.joint_names),
                            schedule=json.dumps(scenario.get("schedule", [])), dt=env.step_dt, **init,
                            **{k: np.array(v, dtype=np.float32 if k not in ("schedule_index",) else np.int64) for k, v in record.items()})
        print("RECORDED", path, flush=True)
        sys.path.insert(0, str(ROOT / "deploy"))
        from replay import compare

        print("REPLAY", json.dumps(compare(path)), flush=True)
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
