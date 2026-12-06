"""Sim-to-real stress test for a walk policy: one Isaac launch, one robot error per group of robots.

Every robot walks the same route (walk 0.17 m/s holding heading, turn 90 deg, walk again, stop; see SCHEDULE). Each group gets one
error at one size, everything else ideal; the "combined" groups get several moderate errors at once, as a built robot
would. Reports per group: robots still standing at the end, walking speed, heading error after the turn, sideways
drift, and how jerky the leg commands are.

    SNU_GOM_MODEL=v2_direct_paw python scripts/stress_test.py --checkpoint policies/paw-stride-v1/model.pt

Error sizes are chosen to bracket what a hand-built robot plausibly has; they are not measurements.
"""

import argparse
import json
import math
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime

SPEED = 0.17
# Home scene: walks onto the 6 mm rug, turns left on it, walks off its side edge and stops about 0.25 m short of the
# nearest table leg (at x 1.07, y 0.84 m; a robot that drifts into it counts as fallen).
SCHEDULE = [[0.0, SPEED, None], [4.0, 0.0, "turn:90"], [7.0, SPEED, None], [10.5, 0.0, 0.0]]
SECONDS = 12.0
PUSH_AT = 3.0

# group name -> {error: value}. Errors: latency_ms, joint_offset_deg, imu_tilt_deg, gyro_bias (rad/s per axis),
# strength (torque factor, all motors), kp (firmware P gain; trained 2400-4000), voltage (V; trained 4.5-5.25),
# friction (robot material static friction; PhysX averages it with the floor's), torso_mass_g, noise (x the training
# sensor noise), push (m/s at PUSH_AT while walking, direction spread over the group), imu_gain (attitude filter gain
# per 20 ms step, 1 = raw accelerometer), jitter_ms (extra per-step command delay, up to), stale (missed-read chance).
GROUPS = {"ideal": {}}
GROUPS.update({f"delay {v} ms": {"latency_ms": v} for v in (10, 20, 30, 40, 50, 60)})
GROUPS.update({f"joint zero ±{v}°": {"joint_offset_deg": v} for v in (1, 2, 3, 4, 5)})
GROUPS.update({f"IMU tilt {v}°": {"imu_tilt_deg": v} for v in (2, 4, 6, 8)})
GROUPS.update({f"gyro bias {v} rad/s": {"gyro_bias": v} for v in (0.05, 0.1, 0.2)})
GROUPS.update({f"motor strength ×{v}": {"strength": v} for v in (0.9, 0.8, 0.7, 0.6)})
GROUPS.update({f"P gain {v}": {"kp": v} for v in (1600, 2000, 4800, 6400)})
GROUPS.update({f"supply {v} V": {"voltage": v} for v in (4.6, 4.2, 3.8)})
GROUPS.update({f"foot friction {v}": {"friction": v} for v in (0.6, 0.45, 0.3, 0.2)})
GROUPS.update({f"torso +{v} g": {"torso_mass_g": v} for v in (50, 100, 150, 200)})
GROUPS.update({f"sensor noise ×{v}": {"noise": v} for v in (1, 2, 4)})
GROUPS.update({f"push {v} m/s": {"push": v} for v in (0.2, 0.3, 0.4, 0.5, 0.6)})
GROUPS.update({f"IMU filter gain {v}": {"imu_gain": v} for v in (1.0, 0.3, 0.05, 0.02)})
GROUPS.update({f"delay 20 ms + jitter {v} ms": {"latency_ms": 20, "jitter_ms": v} for v in (10, 20)})
GROUPS.update({f"stale reads {v:.0%}": {"stale": v} for v in (0.05, 0.15)})
GROUPS["combined mild"] = {"latency_ms": 10, "joint_offset_deg": 1, "imu_tilt_deg": 1, "gyro_bias": 0.01, "strength": 0.95,
                           "friction": 0.8, "torso_mass_g": 30, "noise": 1}
GROUPS["combined moderate"] = {"latency_ms": 20, "joint_offset_deg": 2, "imu_tilt_deg": 2, "gyro_bias": 0.03, "strength": 0.85,
                               "kp": 2400, "voltage": 4.7, "friction": 0.6, "torso_mass_g": 60, "noise": 1}
GROUPS["combined harsh"] = {"latency_ms": 30, "joint_offset_deg": 3, "imu_tilt_deg": 3, "gyro_bias": 0.05, "strength": 0.75,
                            "kp": 2000, "voltage": 4.5, "friction": 0.45, "torso_mass_g": 100, "noise": 2}
# The moderate robot with a filtered IMU, timing jitter and missed reads on top (added for s2r_c).
GROUPS["combined moderate + IMU/timing"] = {**GROUPS["combined moderate"], "imu_gain": 0.1, "jitter_ms": 10, "stale": 0.03}


def main():
    kit_args = configure_runtime("playback")
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--robots-per-group", type=int, default=16)
    parser.add_argument("--groups", help="comma-separated group-name prefixes to run (default: all)")
    parser.add_argument("--output", type=Path, help="JSON results (default: next to the checkpoint)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--schedule", help="JSON route instead of SCHEDULE, e.g. '[[0,0.08,0.25]]' (walk while turning)")
    parser.add_argument("--seconds", type=float, default=SECONDS)
    parser.add_argument("--bumps", type=float, nargs="?", const=5.0, metavar="MAX_MM",
                        help="low boxes on the floor, 1 mm to MAX_MM (default 5) high")
    parser.add_argument("--bumps-count", type=int, default=150,
                        help="with --bumps: how many (training uses 40; at 150 the route crosses several)")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    args.headless = True
    args.kit_args = f"{kit_args} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import numpy as np
        import torch
        import warp
        from isaaclab.utils.math import quat_from_angle_axis
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        from snu_gom_walk.env import GomEnv, GomEnvCfg, MODEL

        torch.set_num_threads(4)
        torch.manual_seed(args.seed)
        warp.config.kernel_cache_dir = str(ROOT / ".cache/warp")
        checkpoint = args.checkpoint.resolve()
        saved = json.loads((checkpoint.parent / "config.json").read_text())
        if saved["model_hashes"] != MODEL["hashes"]:
            raise ValueError("policy was trained on another robot model (check SNU_GOM_MODEL)")
        groups = GROUPS
        if args.groups:
            wanted = [g.strip() for g in args.groups.split(",")]
            groups = {k: v for k, v in GROUPS.items() if k == "ideal" or any(k.startswith(w) for w in wanted)}
        per = args.robots_per_group
        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        cfg.evaluation = True
        cfg.floor_bumps = None if args.bumps is None else {
            "count": args.bumps_count, "height": [0.001, args.bumps / 1000], "size": [0.04, 0.25], "evaluation": True}
        if args.bumps is not None:
            cfg.carpet = None  # the rug would cover the bumps on the route (4 of them lie on it at 150)
        cfg.randomize_in_evaluation = False
        schedule = json.loads(args.schedule) if args.schedule else SCHEDULE
        cfg.command_schedule = schedule
        cfg.scene.num_envs = per * len(groups)
        cfg.sim.device = args.device
        cfg.episode_length_s = args.seconds + 1
        configure_asset_cache(cfg, MODEL)
        env = GomEnv(cfg)
        wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
        runner = OnPolicyRunner(wrapped, saved["agent"], log_dir=None, device=args.device)
        runner.load(str(checkpoint))
        policy = runner.get_inference_policy()

        n, dev = env.num_envs, env.device
        group_of = torch.arange(n, device=dev) // per
        slot = (torch.arange(n, device=dev) % per).float()
        spread = 2 * math.pi * slot / per  # directions spread evenly over a group
        pushes = torch.zeros(n, device=dev)
        env.sensor_noise = True
        env.noise_gain[:] = 0.0
        view = env.robot.root_physx_view
        materials, masses = view.get_material_properties(), view.get_masses()
        torso_ids = env.robot.find_bodies("base_.*")[0]
        motors = list(env.robot.actuators.values())
        for g, errors in enumerate(groups.values()):
            ids = (group_of == g).nonzero().squeeze(-1)
            cpu = ids.cpu()
            for name, value in errors.items():
                if name == "latency_ms":
                    env.latency_steps[ids] = round(value / (1000 * env.physics_dt))
                elif name == "joint_offset_deg":
                    env.joint_offsets[ids] = (torch.rand(len(ids), env.joint_offsets.shape[1], device=dev) * 2 - 1) * math.radians(value)
                elif name == "imu_tilt_deg":
                    axis = torch.stack((spread[ids].cos(), spread[ids].sin(), torch.zeros_like(spread[ids])), -1)
                    env.imu_quat[ids] = quat_from_angle_axis(torch.full((len(ids),), math.radians(value), device=dev), axis)
                elif name == "gyro_bias":
                    env.gyro_bias[ids] = torch.sign(torch.rand(len(ids), 3, device=dev) - 0.5) * value
                elif name == "strength":
                    for motor in motors:
                        motor.strength[ids] = value
                elif name == "kp":
                    for motor in motors:
                        motor.kp[ids] = value
                elif name == "voltage":
                    for motor in motors:
                        motor.voltage[ids] = value
                elif name == "friction":
                    materials[cpu, :, 0], materials[cpu, :, 1] = value, 0.9 * value
                elif name == "torso_mass_g":
                    for body in torso_ids:
                        masses[cpu, body] += value / 1000 / len(torso_ids)
                elif name == "noise":
                    env.noise_gain[ids] = value
                elif name == "push":
                    pushes[ids] = value
                elif name == "imu_gain":
                    env.imu_gain[ids] = value
                elif name == "jitter_ms":
                    env.jitter_steps[ids] = round(value / (1000 * env.physics_dt))
                elif name == "stale":
                    env.stale_probability[ids] = value
                else:
                    raise ValueError(name)
        everyone = torch.arange(n, dtype=torch.int32)
        view.set_material_properties(materials, everyone)
        view.set_masses(masses, everyone)

        observations, _ = wrapped.reset()
        origins = env.scene.env_origins
        steps = round(args.seconds / env.step_dt)
        alive = torch.ones(n, dtype=torch.bool, device=dev)
        fell_at = torch.full((n,), float("nan"), device=dev)
        fell_where = torch.full((n, 2), float("nan"), device=dev)
        speed_sum = torch.zeros(n, device=dev)
        speed_count = 0
        jitter = torch.zeros(n, device=dev)
        start_yaw = None
        drift_y = torch.zeros(n, device=dev)
        previous = env.actions.clone()

        def yaw():
            q = env.robot.data.root_quat_w
            return torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))

        for step in range(steps):
            t = step * env.step_dt
            if abs(t - PUSH_AT) < env.step_dt / 2 and (pushes > 0).any():
                ids = (pushes > 0).nonzero().squeeze(-1)
                velocity = env.robot.data.root_vel_w[ids].clone()
                velocity[:, 0] += pushes[ids] * spread[ids].cos()
                velocity[:, 1] += pushes[ids] * spread[ids].sin()
                env.robot.write_root_velocity_to_sim(velocity, ids)
            if start_yaw is None:
                start_yaw = yaw().clone()
                last_yaw, turned_total = start_yaw.clone(), torch.zeros(n, device=dev)
            with torch.no_grad():
                observations, _, dones, extras = wrapped.step(policy(observations))
            fallen = dones.bool() & ~extras["time_outs"].bool()
            newly = fallen & alive
            fell_at[newly] = t + env.step_dt
            fell_where[newly] = (env.last_terminal["position"][newly, :2] - origins[newly, :2])
            alive &= ~fallen
            now = yaw()
            turned_total += torch.where(alive, torch.remainder(now - last_yaw + math.pi, 2 * math.pi) - math.pi, torch.zeros_like(now))
            last_yaw = now
            change = (env.actions - previous).abs().mean(-1)
            previous = env.actions.clone()
            jitter += change * alive
            t = (step + 1) * env.step_dt
            if 1.5 <= t < 4.0 or 8.0 <= t < 10.5:
                speed_sum += env.robot.data.root_lin_vel_b[:, 0]
                speed_count += 1
            if abs(t - 4.0) < env.step_dt / 2:
                drift_y = (env.robot.data.root_pos_w[:, 1] - origins[:, 1]).clone()
        heading_error = torch.rad2deg(torch.remainder(yaw() - start_yaw - math.pi / 2 + math.pi, 2 * math.pi) - math.pi)

        rows = []
        for g, (name, errors) in enumerate(groups.items()):
            m = group_of == g
            ok = m & alive
            k = int(ok.sum())
            pick = lambda x: x[ok].cpu().numpy()
            rows.append({
                "group": name, "errors": errors, "robots": per, "standing": k,
                "first_fall_s": float(np.nanmin(fell_at[m].cpu().numpy())) if k < per else None,
                "falls": [[round(float(fell_at[i]), 2)] + [round(float(v), 3) for v in fell_where[i]]
                          for i in (m & ~alive).nonzero().squeeze(-1).tolist()],
                "speed": float(pick(speed_sum / speed_count).mean()) if k else None,
                "heading_error_deg": float(np.abs(pick(heading_error)).mean()) if k else None,
                "drift_mm": float(1000 * np.abs(pick(drift_y)).mean()) if k else None,
                "jitter": float(pick(jitter / steps).mean()) if k else None,
                "turn_rate_deg_s": float(pick(torch.rad2deg(turned_total) / args.seconds).mean()) if k else None,
            })
        print(f"{'group':26s} {'standing':>9s} {'speed':>7s} {'turn err':>9s} {'drift':>8s} {'jitter':>7s} {'yaw rate':>9s}")
        for r in rows:
            fmt = lambda v, f: "-" if v is None else f.format(v)
            print(f"{r['group']:26s} {r['standing']:>4d}/{r['robots']:<4d} {fmt(r['speed'], '{:.3f}'):>7s} "
                  f"{fmt(r['heading_error_deg'], '{:.1f}°'):>9s} {fmt(r['drift_mm'], '{:.0f} mm'):>8s} {fmt(r['jitter'], '{:.4f}'):>7s}"
                  f" {fmt(r['turn_rate_deg_s'], '{:+.1f}°/s'):>9s}",
                  flush=True)
        output = args.output or checkpoint.parent / f"stress_{checkpoint.stem}.json"
        output.write_text(json.dumps({"checkpoint": str(checkpoint), "schedule": schedule, "seconds": args.seconds,
                                      "push_at": PUSH_AT, "bumps_mm": args.bumps,
                                      "bumps_count": args.bumps_count if args.bumps else None, "groups": rows}, indent=2) + "\n")
        print(f"STRESS_RESULTS={output}", flush=True)
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
