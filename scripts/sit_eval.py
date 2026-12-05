"""Evaluate the sit/stand skill (skills/sitstand.py) and record robot 0 for video.

    python scripts/sit_eval.py --checkpoint reports/runs/<run>/model.pt --start sitting --schedule "[[0,0]]" --out DIR
    python scripts/sit_eval.py --hold --start sitting --out DIR       # no policy: hold the start pose (physics check)

--schedule: [[t_start, command], ...] with command 0 = stand, 1 = sit. Prints one SIT_EVAL json line.
"""

import argparse
import json
import math
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime


def main():
    kit = configure_runtime("sit_eval")
    from isaaclab.app import AppLauncher

    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", type=Path)
    ap.add_argument("--hold", action="store_true", help="no policy: keep the start pose targets")
    ap.add_argument("--start", default="sitting")
    ap.add_argument("--schedule", default="[[0, 0]]")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--randomize-eval", action="store_true")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--task", choices=["sitstand", "fall"], default="sitstand")
    ap.add_argument("--push", type=float, nargs=2, metavar=("SPEED", "DEG"), help="fall: push speed m/s and direction (0 = forward, 90 = left)")
    ap.add_argument("--save-final", type=Path, help="save every robot's final pose (root height, orientation, joints) to this npz")
    AppLauncher.add_app_launcher_args(ap)
    args = ap.parse_args()
    args.headless = True
    args.kit_args = kit
    launcher = AppLauncher(args)
    try:
        import numpy as np
        import torch
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from skills.sitstand import GomSitStandEnv
        from snu_gom_walk.env import MODEL, GomEnvCfg
        from snu_gom_walk.model import MODEL_VERSION

        if args.checkpoint:
            saved = json.loads((args.checkpoint.resolve().parent / "config.json").read_text())
            if saved["model_hashes"] != MODEL["hashes"]:
                raise ValueError("Saved robot model differs; set SNU_GOM_MODEL to the model the policy was trained on")
            settings = saved["settings"]
        else:
            settings = json.loads((ROOT / "skills/default_settings.json").read_text())
        cfg = GomEnvCfg()
        for key, value in settings.items():
            setattr(cfg, key, value)
        cfg.evaluation, cfg.randomize_in_evaluation = True, args.randomize_eval
        cfg.scene_layout, cfg.carpet = "flat", None
        cfg.sit_start, cfg.sit_schedule = args.start, json.loads(args.schedule)
        cfg.scene.num_envs, cfg.sim.device, cfg.episode_length_s, cfg.seed = args.envs, args.device, args.seconds + 1, args.seed
        configure_asset_cache(cfg, MODEL)
        if args.task == "fall":
            from skills.fall import GomFallEnv

            cfg.fall_push = args.push or [0.8, 0.0]
            env = GomFallEnv(cfg)
        else:
            env = GomSitStandEnv(cfg)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        policy = None
        if args.checkpoint:
            runner = OnPolicyRunner(wrapped, saved["agent"], log_dir=None, device=args.device)
            runner.load(str(args.checkpoint.resolve()))
            policy = runner.get_inference_policy()
        obs, _ = wrapped.reset()
        start_joints = env.robot.data.joint_pos.clone()
        if args.debug:
            from skills.kinematics import Robot, pitch_y
            from isaaclab.utils.math import euler_xyz_from_quat
            data = env.robot.data
            robot = Robot(env.cfg.robot.spawn.asset_path)
            q = {name: float(v) for name, v in zip(env.robot.joint_names, data.joint_pos[0].tolist())}
            roll, pitch, yaw = euler_xyz_from_quat(data.root_quat_w[:1])
            frames = robot.frames(q, pitch_y(float(pitch)))
            origin = (data.root_pos_w[0] - env.scene.env_origins[0]).tolist()
            print("DEBUG root", [round(v, 4) for v in origin], "rpy", float(roll), float(pitch), float(yaw))
            for i, name in enumerate(env.robot.body_names):
                sim = (data.body_pos_w[0, i] - env.scene.env_origins[0]).tolist()
                fk = (frames[name][:3, 3] + [0, 0, origin[2]] - frames["base_reference"][:3, 3]).tolist() if name in frames else None
                print("DEBUG", name, [round(v, 4) for v in sim], [round(v, 4) for v in fk] if fk else None)
        steps = int(args.seconds / env.step_dt)
        record = {k: [] for k in ("time", "root_pos", "root_quat", "joint_pos", "joint_vel", "torque", "target", "command",
                                  "contacts", "base_force", "head_force")}
        n = env.num_envs
        stood_at = torch.full((n,), -1.0, device=env.device)
        sat_at = torch.full((n,), -1.0, device=env.device)
        peak_base = torch.zeros(n, device=env.device)
        head_hits = torch.zeros(n, device=env.device)
        peak_load = torch.zeros(n, device=env.device)
        last_flip = 0.0
        effort = torch.tensor([0.93 if ("hip_pitch" in j or "knee" in j) else 0.537 for j in env.robot.joint_names], device=env.device)
        for step in range(steps):
            t = step * env.step_dt
            with torch.inference_mode():
                actions = env.actions.clone() if args.hold or policy is None else policy(obs)
                obs, _, _, _ = wrapped.step(actions)
            m = env.last_metrics
            data = env.robot.data
            if float(env.since_flip[0]) < env.step_dt * 1.5:
                last_flip = t
            forces = env.contacts.data.net_forces_w
            base = torch.linalg.vector_norm(forces[:, env.base_contact_ids], dim=-1).squeeze(-1)
            head = torch.linalg.vector_norm(forces[:, env.head_contact_ids], dim=-1).squeeze(-1)
            peak_base = torch.maximum(peak_base, base)
            head_hits += (head > 1.0).float() * env.step_dt
            peak_load = torch.maximum(peak_load, (data.applied_torque.abs() / effort).max(dim=-1).values)
            standing_now = m["standing"] > 0
            sitting_now = m["sitting"] > 0
            stand_cmd = env.command < 0.5
            stood_at = torch.where((stood_at < 0) & standing_now & stand_cmd, torch.full_like(stood_at, t - last_flip), stood_at)
            sat_at = torch.where((sat_at < 0) & sitting_now & ~stand_cmd, torch.full_like(sat_at, t - last_flip), sat_at)
            if float(env.since_flip[0]) < env.step_dt * 1.5 and step > 0:  # new command: time the next transition
                stood_at[:] = torch.where(stand_cmd, torch.full_like(stood_at, -1.0), stood_at)
                sat_at[:] = torch.where(~stand_cmd, torch.full_like(sat_at, -1.0), sat_at)
            record["time"].append(t + env.step_dt)
            record["root_pos"].append((data.root_pos_w[0] - env.scene.env_origins[0]).cpu().numpy())
            for key, value in (("root_quat", data.root_quat_w), ("joint_pos", data.joint_pos), ("joint_vel", data.joint_vel),
                               ("torque", data.applied_torque), ("target", data.joint_pos_target)):
                record[key].append(value[0].cpu().numpy())
            record["command"].append(float(env.command[0]))
            record["contacts"].append(env.foot_state()[0][0].cpu().numpy())
            record["base_force"].append(float(base[0]))
            record["head_force"].append(float(head[0]))
        if args.save_final:
            data = env.robot.data
            args.save_final.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(args.save_final, joint_names=np.array(env.robot.joint_names),
                                height=(data.root_pos_w[:, 2] - env.scene.env_origins[:, 2]).cpu().numpy(),
                                quat=data.root_quat_w.cpu().numpy(), joint_pos=data.joint_pos.cpu().numpy(),
                                speed=torch.linalg.vector_norm(data.root_lin_vel_w, dim=-1).cpu().numpy(),
                                start_joint_pos=start_joints.cpu().numpy(), standing=m["standing"].cpu().numpy())
        final_cmd_stand = bool(env.command[0] < 0.5)
        ended = m["standing"] if final_cmd_stand else m["sitting"]
        args.out.mkdir(parents=True, exist_ok=True)
        tag = "rand" if args.randomize_eval else "nominal"
        np.savez_compressed(args.out / f"episode_{tag}.npz", joint_names=np.array(env.robot.joint_names),
                            effort_limits=effort.cpu().numpy(), model_version=MODEL_VERSION, **{k: np.array(v) for k, v in record.items()})
        done = stood_at if final_cmd_stand else sat_at
        ok = done >= 0
        result = {
            "start": args.start, "schedule": json.loads(args.schedule), "policy": str(args.checkpoint) if args.checkpoint else "hold",
            "randomized": args.randomize_eval, "envs": n,
            "final_command": "stand" if final_cmd_stand else "sit",
            "reached_final_pose": int(ok.sum()), "holding_at_end": int((ended > 0).sum()),
            "time_to_reach_s_median": round(float(done[ok].median()), 2) if ok.any() else None,
            "peak_seat_force_x_weight_median": round(float((peak_base / env.weight).median()), 2),
            "head_floor_contact_s_mean": round(float(head_hits.mean()), 2),
            "peak_motor_load_median": round(float(peak_load.median()), 2),
            "height_end_mm_env0": round(float(m["height"][0]) * 1000),
            "sit_height_mm": round(env.low_height * 1000), "stance_height_mm": round(env.stance_height * 1000),
        }
        if args.task == "fall":
            result = {
                "task": "fall", "push_m_s_deg": cfg.fall_push, "policy": result["policy"], "randomized": args.randomize_eval,
                "envs": n, "head_touched": int((env.peak_head > 1.0).sum()),
                "peak_head_force_x_weight_median": round(float((env.peak_head / env.weight).median()), 2),
                "peak_head_force_x_weight_max": round(float((env.peak_head / env.weight).max()), 2),
                "peak_torso_force_x_weight_median": round(float((env.peak_base / env.weight).median()), 2),
                "peak_motor_load_median": round(float(peak_load.median()), 2),
                "upright_at_end": int((m["upright"] > 0.9).sum()),
            }
        print("SIT_EVAL " + json.dumps(result), flush=True)
        (args.out / f"result_{tag}.json").write_text(json.dumps(result, indent=1))
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
