"""Can SNU-GOM (no ankle roll) statically move its weight onto one foot and lift the other?

One robot per hip-roll tilt amplitude, no policy. Both hip rolls turn the same way (the only way
to lean the body over a foot while the soles stay flat), held, then the lighter leg folds up
(deeper crouch on that leg only) to try to lift its foot. Uses a run's settings (stance, effort limits).

  python -u scripts/probe_weight_shift.py --run runs/v2_stand_guided --headless
  python -u scripts/probe_weight_shift.py --run runs/v2_stand_guided --hip-roll-effort 0.30 --headless
"""

import argparse
import json
from pathlib import Path

from runtime import ROOT, close_app, configure_asset_cache, configure_runtime

AMPLITUDES = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.34]  # rad; hip roll limit is +/-0.349
SETTLE, RAMP, HOLD, FOLD, HOLD2 = 1.0, 3.0, 2.0, 1.5, 2.5
FOLD_FACTOR = 0.8  # swing leg pitch joints go to (1 + FOLD_FACTOR) x their stance offsets


def main():
    kit_args = configure_runtime("weight_shift")
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--hip-roll-effort", type=float, help="sim-only hip roll effort limit (N·m)")
    parser.add_argument("--paw-collision", choices=["box", "mesh"])
    parser.add_argument("--paw-mass", type=float)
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
        from snu_gom_walk.model import LEG_JOINTS

        saved = json.loads((args.run / "config.json").read_text())
        cfg = GomEnvCfg()
        for key, value in saved["settings"].items():
            setattr(cfg, key, value)
        cfg.task = "stand"
        cfg.reference_assistance = False
        if args.paw_mass is not None:
            cfg.paw_shell_mass = args.paw_mass
        if args.paw_collision:
            cfg.paw_collision = args.paw_collision
        if args.hip_roll_effort is not None:
            overrides = dict(cfg.effort_overrides or {})
            overrides.update({f"{s}_hip_roll_joint": args.hip_roll_effort for s in ("left", "right")})
            cfg.effort_overrides = overrides
        cfg.evaluation = True
        cfg.scene.num_envs = len(AMPLITUDES)
        cfg.sim.device = args.device
        total = SETTLE + RAMP + HOLD + FOLD + HOLD2
        cfg.episode_length_s = total + 2
        configure_asset_cache(cfg, MODEL)
        env = GomEnv(cfg)
        env.reset()
        n, dev = env.num_envs, env.device
        env.scales[[1, 6]] = 0.36  # let actions reach the hip roll joint limit
        amp = torch.tensor(AMPLITUDES, device=dev)
        neutral = env.robot.data.default_joint_pos[:, env.leg_ids].clone()  # stance pose
        pitch_ids = {"left": [2, 3, 4], "right": [7, 8, 9]}
        roll_ids = [1, 6]
        weight = env.robot_mass * 9.81
        masses = env.robot.root_physx_view.get_masses()[0].to(dev)
        limits = env.leg_effort_limits
        fell_at = torch.full((n,), float("nan"))
        swing = torch.full((n,), -1, dtype=torch.long, device=dev)
        trace = []
        steps = round(total / env.step_dt)
        for step in range(steps):
            t = step * env.step_dt
            target = neutral.clone()
            tilt = amp * min(1.0, max(0.0, (t - SETTLE) / RAMP))
            target[:, roll_ids] += tilt[:, None]
            forces = env.contacts.data.net_forces_w[:, env.contact_foot_ids, 2].clamp_min(0) / weight
            if t >= SETTLE + RAMP + HOLD and (swing < 0).all():
                swing = forces.argmin(dim=-1)  # lighter foot at the end of the hold
            if (swing >= 0).all():
                fold = FOLD_FACTOR * min(1.0, (t - SETTLE - RAMP - HOLD) / FOLD)
                for k in range(n):
                    ids = pitch_ids["left" if swing[k] == 0 else "right"]
                    target[k, ids] = neutral[k, ids] * (1 + fold)
            actions = ((target - env.reference_positions()) / env.scales).clamp(-1, 1)
            env.step(actions)
            done = env.last_terminal["fallen"].cpu()
            fell_at = torch.where(done & fell_at.isnan(), torch.tensor(t), fell_at)
            corners = env.foot_corners_world()[..., 2]
            com = (env.robot.data.body_com_pos_w * masses[None, :, None]).sum(1) / masses.sum()
            feet_y = env.robot.data.body_pos_w[:, env.foot_ids, 1]
            torque = (env.robot.data.applied_torque[:, env.leg_ids].abs() / limits)[:, roll_ids].amax(-1)
            nonfoot = env.contacts.data.net_forces_w[:, env.nonfoot_ids].norm(dim=-1)
            worst = nonfoot.argmax(dim=-1)
            trace.append({"t": t, "upright": (-env.robot.data.projected_gravity_b[:, 2]).tolist(),
                          "height": env.robot.data.root_pos_w[:, 2].tolist(),
                          "nonfoot_max": nonfoot.amax(-1).tolist(),
                          "nonfoot_body": [env.contacts.body_names[env.nonfoot_ids[i]] for i in worst.tolist()], "load": forces.tolist(), "sole_min": corners.amin(-1).tolist(),
                          "com_y": (com[:, 1] - feet_y.mean(-1)).tolist(), "roll_load": torque.tolist(),
                          "roll_pos": env.robot.data.joint_pos[:, env.leg_ids][:, roll_ids].tolist()})
        report = []
        for k, a in enumerate(AMPLITUDES):
            alive = lambda r: np.isnan(fell_at[k]) or r["t"] < fell_at[k]
            hold = [r for r in trace if SETTLE + RAMP <= r["t"] < SETTLE + RAMP + HOLD and alive(r)]
            one = [r for r in trace if r["t"] >= SETTLE + RAMP + HOLD + FOLD and alive(r)]
            s = int(swing[k])
            com_hold = [abs(r["com_y"][k]) for r in hold]
            report.append({
                "tilt_deg": round(np.degrees(a), 1),
                "fell_at_s": None if np.isnan(fell_at[k]) else round(float(fell_at[k]), 2),
                "lighter_foot": ["left", "right"][s],
                "hold_min_load_lighter": round(min(min(r["load"][k]) for r in hold), 3) if hold else None,
                "hold_com_shift_mm": round(1000 * (max(com_hold) - abs(trace[round(SETTLE / env.step_dt)]["com_y"][k])), 1) if hold else None,
                "hold_roll_torque_frac_max": round(max(r["roll_load"][k] for r in hold), 2) if hold else None,
                "one_leg_seconds": round(len(one) * env.step_dt, 2),
                "one_leg_max_lift_mm": round(1000 * max(r["sole_min"][k][s] for r in one), 1) if one else None,
                "one_leg_min_load_swing": round(min(r["load"][k][s] for r in one), 3) if one else None,
                "one_leg_roll_torque_frac_max": round(max(r["roll_load"][k] for r in one), 2) if one else None,
            })
        tag = (f"_roll{args.hip_roll_effort:g}" if args.hip_roll_effort else "") + (f"_paw{args.paw_mass:g}" if args.paw_mass else "") + (f"_{args.paw_collision}" if args.paw_collision else "")
        out = args.run / f"weight_shift{tag}.json"
        out.write_text(json.dumps({"report": report, "hip_roll_effort": float(limits[1]), "trace": trace}, indent=1))
        print("WEIGHT_SHIFT hip roll limit %.2f N·m" % float(limits[1]), flush=True)
        for row in report:
            print(json.dumps(row), flush=True)
        env.close()
    finally:
        close_app(launcher)


if __name__ == "__main__":
    main()
