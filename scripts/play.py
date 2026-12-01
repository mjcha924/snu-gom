"""Evaluate a saved policy and optionally render a headless checkpoint video."""

import argparse
import math
import json
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime
from train import source_hashes


def main():
    kit_args = configure_runtime("playback")
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--allow-model-change", action="store_true",
                        help="evaluate on the current robot model (SNU_GOM_MODEL) even if the policy was trained on another")
    parser.add_argument("--allow-source-change", action="store_true", help="run on newer code (defaults must be unchanged)")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--stop-at", type=float)
    parser.add_argument("--scene", choices=["flat", "home"])
    parser.add_argument("--schedule", help='steer_commands policies: JSON [[t_start, forward, yaw or null = hold heading], ...]')
    parser.add_argument("--heading-trim", type=float, default=0.0, help="steer policies: degrees added to the held heading")
    parser.add_argument("--tag", default="", help="suffix for the review folder name")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.seconds <= 0 or args.episodes < 1:
        parser.error("Duration and episode count must be positive")
    args.headless = True
    args.enable_cameras = args.video
    args.kit_args = f"{kit_args} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import imageio.v2 as imageio
        import numpy as np
        from PIL import Image, ImageDraw, ImageFont
        import torch
        import warp
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.env import GomEnv, GomEnvCfg, MODEL

        torch.set_num_threads(4)
        warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        checkpoint = args.checkpoint.resolve()
        saved = json.loads((checkpoint.parent / "config.json").read_text())
        model_ok = saved["model_hashes"] == MODEL["hashes"] or args.allow_model_change
        source_ok = saved["source_hashes"] == source_hashes() or args.allow_source_change
        if not (model_ok and source_ok):
            raise ValueError("Saved model/source hash differs; playback cannot silently use edited defaults")
        if saved["model_hashes"] != MODEL["hashes"]:
            print(f"CROSS_MODEL: policy trained on {saved.get('versions', {}).get('model', '?')} evaluated on {MODEL['model_version']}", flush=True)
        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        cfg.evaluation = True
        if args.schedule:
            cfg.command_schedule = json.loads(args.schedule)
        cfg.heading_trim = math.radians(args.heading_trim)
        if args.scene:
            cfg.scene_layout = args.scene
        cfg.scene.num_envs = 1
        cfg.sim.device = args.device
        cfg.episode_length_s = args.seconds + 1
        cfg.viewer.eye = (0.65, -0.7, 0.4)
        cfg.viewer.lookat = (0.0, 0.0, 0.18)
        if cfg.scene_layout == "home":
            cfg.viewer.eye = (-0.6, -1.1, 0.55)
            cfg.viewer.lookat = (0.3, 0.25, 0.22)
        cfg.viewer.resolution = (640, 480)
        configure_asset_cache(cfg, MODEL)
        env = GomEnv(cfg, render_mode="rgb_array" if args.video else None)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        runner = OnPolicyRunner(wrapped, saved["agent"], log_dir=None, device=args.device)
        runner.load(str(checkpoint))
        policy = runner.get_inference_policy()
        output = checkpoint.parent / f"review_{checkpoint.stem}_{cfg.scene_layout}{'_stop' if args.stop_at is not None else ''}_{args.seconds:g}s_{args.episodes}ep{'_' + args.tag if args.tag else ''}"
        output.mkdir(exist_ok=True)
        results = []
        frames = []
        video_font = ImageFont.truetype("DejaVuSans.ttf", 16) if args.video else None
        for episode in range(args.episodes):
            observations, _ = wrapped.reset()
            if episode:
                offsets = (torch.rand_like(env.robot.data.joint_pos) - 0.5) * 0.01
                env.robot.write_joint_state_to_sim(env.robot.data.default_joint_pos + offsets, torch.zeros_like(offsets))
                observations = wrapped.get_observations()
            samples = []
            for step in range(round(args.seconds / env.step_dt)):
                if args.stop_at is not None and step * env.step_dt >= args.stop_at:
                    env.commands.zero_()
                    observations = wrapped.get_observations()
                with torch.no_grad():
                    observations, rewards, dones, extras = wrapped.step(policy(observations))
                sample = {
                    "time": (step + 1) * env.step_dt,
                    "position": env.last_terminal["position"][0].tolist(),
                    "velocity": env.last_terminal["velocity"][0].tolist(),
                    "upright": float(env.last_metrics["upright"][0]),
                    "contacts": env.last_metrics["contacts"][0].tolist(),
                    "sole_heights": env.last_metrics["sole_heights"][0].tolist(),
                    "fallen": bool(env.last_terminal["fallen"][0]),
                    "quaternion": env.last_terminal["quaternion"][0].tolist(),
                    "foot_positions": env.last_terminal["foot_positions"][0].tolist(),
                    "peak_joint_speed": float(env.last_terminal["joint_velocities"][0].abs().max()),
                    "peak_torque": float(env.last_terminal["torques"][0].abs().max()),
                    "qualified_touchdowns": env.last_metrics["qualified_touchdowns"][0].tolist(),
                    "alternating_touchdown": bool(env.last_metrics["alternating_touchdowns"][0]),
                }
                samples.append(sample)
                if args.video and episode == 0 and step % 2 == 0 and not dones.any():
                    position = sample["position"]
                    env.sim.set_camera_view(
                        (position[0] + cfg.viewer.eye[0], position[1] + cfg.viewer.eye[1], cfg.viewer.eye[2]),
                        (position[0] + cfg.viewer.lookat[0], position[1] + cfg.viewer.lookat[1], cfg.viewer.lookat[2]),
                    )
                    frame = Image.fromarray(env.render())
                    draw = ImageDraw.Draw(frame)
                    draw.rectangle((0, 0, 640, 54), fill=(24, 32, 45))
                    draw.text((12, 6), f"SNU-GOM | {checkpoint.parent.name} | {cfg.scene_layout}", font=video_font, fill="white")
                    draw.text((12, 30), f"Saved-policy evaluation | t={sample['time']:.1f}s | not validated walking", font=video_font, fill=(208, 221, 236))
                    frames.append(np.array(frame))
                if dones.any():
                    break
            contact_array = np.array([sample["contacts"] for sample in samples], dtype=bool)
            height_array = np.array([sample["sole_heights"] for sample in samples])
            clear_steps = [0, 0]
            previous_landings = [None, None]
            strides = [[], []]
            for sample_index in range(len(samples)):
                for foot_index in range(2):
                    if samples[sample_index]["qualified_touchdowns"][foot_index]:
                        clear_steps[foot_index] += 1
                        landing = np.array(samples[sample_index]["foot_positions"][foot_index][:2])
                        if previous_landings[foot_index] is not None:
                            strides[foot_index].append((landing - previous_landings[foot_index]).tolist())
                        previous_landings[foot_index] = landing
            quaternions = np.array([sample["quaternion"] for sample in samples])
            yaw = np.unwrap(np.arctan2(
                2 * (quaternions[:, 0] * quaternions[:, 3] + quaternions[:, 1] * quaternions[:, 2]),
                1 - 2 * (quaternions[:, 2] ** 2 + quaternions[:, 3] ** 2),
            ))
            results.append({
                "episode": episode,
                "survived": not any(sample["fallen"] for sample in samples),
                "duration": samples[-1]["time"],
                "forward_distance": samples[-1]["position"][0],
                "lateral_distance": samples[-1]["position"][1],
                "mean_speed": float(np.mean([sample["velocity"][0] for sample in samples])),
                "clear_touchdowns_left_right": clear_steps,
                "alternating_touchdowns": sum(sample["alternating_touchdown"] for sample in samples),
                "same_foot_stride_xy_left_right": strides,
                "heading_change_degrees": float(np.degrees(yaw[-1] - yaw[0])),
                "heading_degrees_timeline": [[samples[i]["time"], float(np.degrees(yaw[i]))] for i in range(0, len(samples), 25)],
                "peak_joint_speed": max(sample["peak_joint_speed"] for sample in samples),
                "peak_torque": max(sample["peak_torque"] for sample in samples),
                "max_sole_height_left_right": height_array.max(axis=0).tolist(),
                "both_feet_contact_fraction": float(contact_array.all(axis=1).mean()),
                "speed_mae": float(np.mean([
                    abs(sample["velocity"][0] - (0.0 if args.stop_at is not None and sample["time"] > args.stop_at else cfg.speed))
                    for sample in samples if sample["time"] > min(2.0, samples[-1]["time"] / 2)
                ])),
                "samples": samples,
            })
            print(f"TRIAL {episode}: survived={results[-1]['survived']} duration={results[-1]['duration']:.2f}s forward={results[-1]['forward_distance']:.4f}m clear_touchdowns={clear_steps}", flush=True)
        summary = [{key: value for key, value in result.items() if key != "samples"} for result in results]
        (output / "evaluation.json").write_text(json.dumps({"checkpoint": str(checkpoint), "scene_layout": cfg.scene_layout, "episodes": results}, indent=2) + "\n")
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if frames:
            imageio.mimsave(output / "rollout.mp4", frames, fps=25)
            gif_frames = [Image.fromarray(frame).quantize(colors=128, method=Image.Quantize.FASTOCTREE) for frame in frames[::2]]
            gif_frames[0].save(output / "rollout.gif", save_all=True, append_images=gif_frames[1:], duration=80, loop=0, optimize=False)
            imageio.imwrite(output / "preview.png", frames[len(frames) // 2])
        print(json.dumps(summary, indent=2), flush=True)
        print(f"REVIEW_DIRECTORY={output}", flush=True)
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
