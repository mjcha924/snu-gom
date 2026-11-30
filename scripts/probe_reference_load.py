"""Play the scripted support gait with ZERO policy output and measure how much each foot is unloaded.

Answers: does the reference itself shift enough weight onto the stance foot for the swing foot to lift?
Settings come from a run's config.json (stance, reference, effort limits, paw mass); no policy is loaded.

  python -u scripts/probe_reference_load.py --run runs/v2_walk_guided_lift_b --headless
  python -u scripts/probe_reference_load.py --run runs/v2_walk_guided_lift_b --paw-mass 0.035 --headless
"""

import argparse
import json
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime


def main():
    kit_args = configure_runtime("reference_load")
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True, help="run directory whose config.json settings to use")
    parser.add_argument("--paw-collision", choices=["box", "mesh"])
    parser.add_argument("--paw-mass", type=float, help="override the run's paw shell mass (kg)")
    parser.add_argument("--cycles", type=int, default=3)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if not args.run.resolve().is_relative_to(ROOT):
        parser.error("Run must be inside the workspace")
    args.headless = True
    args.kit_args = f"{kit_args} {args.kit_args}"
    launcher = AppLauncher(args)
    try:
        import numpy as np
        import torch
        from snu_gom_walk.env import GomEnv, GomEnvCfg, MODEL

        saved = json.loads((args.run / "config.json").read_text())
        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        if args.paw_mass is not None:
            cfg.paw_shell_mass = args.paw_mass
        if args.paw_collision:
            cfg.paw_collision = args.paw_collision
        cfg.evaluation = True
        cfg.scene.num_envs = 1
        cfg.sim.device = args.device
        seconds = 2.0 + args.cycles * cfg.gait_period  # 2 s reference ramp, then full cycles
        cfg.episode_length_s = seconds + 1
        configure_asset_cache(cfg, MODEL)
        env = GomEnv(cfg)
        env.reset()
        weight = env.robot_mass * 9.81
        masses = env.robot.root_physx_view.get_masses()[0].to(env.device)
        zero = torch.zeros(1, 10, device=env.device)
        rows = []
        for step in range(round(seconds / env.step_dt)):
            env.step(zero)
            t = (step + 1) * env.step_dt
            ramp = min(1.0, float(env.episode_length_buf[0]) * env.step_dt / 2.0)
            desired = (env.reference_values(env.reference_heights) * ramp)[0]
            forces = env.contacts.data.net_forces_w[0, env.contact_foot_ids, 2].clamp_min(0)
            corners = env.foot_corners_world()[0, ..., 2]
            com = (env.robot.data.body_com_pos_w[0] * masses[:, None]).sum(0) / masses.sum()
            feet = env.robot.data.body_pos_w[0, env.foot_ids]
            rows.append({
                "t": t, "ramp": ramp, "desired": desired.tolist(), "load": (forces / weight).tolist(),
                "sole_min": corners.min(-1).values.tolist(),
                "sole_mean4": corners.topk(4, dim=-1, largest=False).values.mean(-1).tolist(),
                "com_y_minus_feet_mid": float(com[1] - feet[:, 1].mean()),
                "feet_half_width": float((feet[0, 1] - feet[1, 1]).abs() / 2),
                "fallen": bool(env.last_terminal["fallen"][0]),
            })
        first_fall = next((i for i, r in enumerate(rows) if r["fallen"]), len(rows))
        full = rows[:first_fall]  # the env auto-resets after a fall; only the first attempt is meaningful
        report = {"run": str(args.run), "robot_mass_kg": env.robot_mass, "paw_shell_mass": cfg.paw_shell_mass,
                  "fell": first_fall < len(rows),
                  "first_fall_s": rows[first_fall]["t"] if first_fall < len(rows) else None, "feet": {}}
        for i, name in enumerate(["left", "right"]):
            swing = [r for r in full if r["desired"][i] > 0.002]
            if not swing:
                report["feet"][name] = "no swing phase in reference"
                continue
            report["feet"][name] = {
                "reference_peak_lift_mm": 1000 * max(r["desired"][i] for r in swing),
                "swing_steps_before_fall": len(swing),
                "min_load_during_swing": min(r["load"][i] for r in swing),
                "mean_load_during_swing": float(np.mean([r["load"][i] for r in swing])),
                "fraction_of_swing_fully_unloaded": float(np.mean([r["load"][i] < 0.02 for r in swing])),
                "max_sole_min_mm": 1000 * max(r["sole_min"][i] for r in swing),
                "max_sole_mean4_mm": 1000 * max(r["sole_mean4"][i] for r in swing),
            }
        com = [r["com_y_minus_feet_mid"] for r in full]
        report["com_lateral_shift_mm"] = {"min": 1000 * min(com), "max": 1000 * max(com),
                                          "feet_half_width_mm": 1000 * float(np.mean([r["feet_half_width"] for r in full]))}
        tag = (f"_paw{args.paw_mass:g}" if args.paw_mass is not None else "") + (f"_{args.paw_collision}" if args.paw_collision else "")
        out = args.run / f"reference_load{tag}.json"
        out.write_text(json.dumps({"summary": report, "trace": rows}, indent=1))
        print("REFERENCE_LOAD", json.dumps(report, indent=1), flush=True)
        env.close()
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
