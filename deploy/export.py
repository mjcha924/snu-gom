"""Turn trained policy folders into bundles the robot runtime loads (deploy/gom_runtime, numpy only).

    python deploy/export.py                       # every policy in DEFAULT_POLICIES
    python deploy/export.py policies/paw-crouch-v1

Each bundle (deploy/bundles/<policy>/) holds:
  spec.json    everything the runtime needs besides the network: joint names, the default pose, how each input is
               scaled, how outputs become joint targets, limits, speed limits, and the scripted head, arms, steering
               and crouch table that ran around the policy in training. All of it is computed here from the
               policy's config.json and the robot model, so nothing is copied by hand.
  weights.npz  the actor network (input normalizer and layers), plus a few test inputs with the outputs torch gave.

Run this again after retraining, or after any change to the robot model, the joint limits or the training
environment code it mirrors. Settings the runtime does not implement stop the export instead of being ignored.
Needs torch and the repository's robot model (no Isaac Sim).
"""

import argparse
import ast
import hashlib
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "deploy/bundles"
DEFAULT_POLICIES = ["paw-stride-v2", "paw-stride-v1", "paw-crouch-v1", "paw-sitdown-v1", "paw-fall-v1"]
# Measured corrections that run outside a policy: turn-in-place rate -> yaw-rate command (controls/turn_rate*.py).
TURN_RATE_TABLES = {"paw-stride-v2": "controls.turn_rate_stride_v2", "paw-stride-v1": "controls.turn_rate"}
SPEC_VERSION = 1


def env_defaults():
    """Literal defaults of GomEnvCfg, read from the source (importing it needs Isaac Lab)."""
    tree = ast.parse((ROOT / "snu_gom_walk/env.py").read_text())
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "GomEnvCfg")
    out = {}
    for node in cls.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            try:
                out[node.targets[0].id] = ast.literal_eval(node.value)
            except ValueError:
                pass
    return out


def unsupported(settings, checks):
    bad = [f"{key}={settings.get(key)!r}" for key, ok in checks.items() if not ok(settings.get(key))]
    if bad:
        raise NotImplementedError("deploy runtime does not implement: " + ", ".join(bad))


def network(model_path, jit_path, rng):
    import torch

    state = torch.load(model_path, map_location="cpu", weights_only=False)["actor_state_dict"]
    jit = torch.jit.load(str(jit_path), map_location="cpu")
    eps = float(getattr(jit.obs_normalizer, "eps", 1e-2))
    out = {"obs_mean": state["obs_normalizer._mean"][0].numpy(), "obs_std": state["obs_normalizer._std"][0].numpy(),
           "obs_eps": np.array(eps)}
    layers = sorted({int(k.split(".")[1]) for k in state if k.startswith("mlp.") and k.endswith(".weight")})
    for i, index in enumerate(layers):
        out[f"w{i}"] = state[f"mlp.{index}.weight"].numpy()
        out[f"b{i}"] = state[f"mlp.{index}.bias"].numpy()
    out["layers"] = np.array(len(layers))
    size = out["w0"].shape[1]
    check = (out["obs_mean"] + out["obs_std"] * rng.standard_normal((8, size))).astype(np.float32)
    with torch.no_grad():
        out["check_obs"], out["check_out"] = check, jit(torch.from_numpy(check)).numpy()
    return out


def run_numpy(weights, obs):
    x = (obs - weights["obs_mean"]) / (weights["obs_std"] + weights["obs_eps"])
    for i in range(int(weights["layers"])):
        x = x @ weights[f"w{i}"].T + weights[f"b{i}"]
        if i < int(weights["layers"]) - 1:
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
    return x


def export(policy_dir, out_root=OUT):
    policy_dir = Path(policy_dir).resolve()
    saved = json.loads((policy_dir / "config.json").read_text())
    if os.environ.get("SNU_GOM_MODEL", saved["robot_model"]) != saved["robot_model"]:
        raise ValueError(f"SNU_GOM_MODEL is set to another model than {saved['robot_model']}")
    os.environ["SNU_GOM_MODEL"] = saved["robot_model"]
    sys.path.insert(0, str(ROOT))
    from snu_gom_walk.bam import XC330_JOINTS
    from snu_gom_walk.model import ALL_JOINTS, ARM_JOINTS, LEG_JOINTS, arm_forward_signs, audit_model, stance_configuration

    model = audit_model()
    if model["hashes"] != saved["model_hashes"]:
        raise ValueError(f"{policy_dir.name}: the robot model changed since training; retrain or check out the old model")
    s = {**env_defaults(), **saved["settings"]}
    task = s["task"]
    dt = 0.002 * 10  # sim dt x decimation (GomEnvCfg)
    default, _, _ = stance_configuration(s["stance_knee"], model)
    limits = {name: [model["joints"][name]["lower"], model["joints"][name]["upper"]] for name in model["joints"]}
    if s.get("speed_overrides"):
        leg_speed = [float(s["speed_overrides"][n]) for n in LEG_JOINTS]
    elif s["actuator_model"] == "hardware":
        leg_speed = [0.8 * (8.48 if n in XC330_JOINTS else 10.8) for n in LEG_JOINTS]
    else:
        leg_speed = [model["joints"][n]["velocity"] for n in LEG_JOINTS]
    neck = ["neck_yaw_joint", "neck_pitch_joint"]
    neck_signs = [-1.0 if model["joints"]["neck_yaw_joint"]["axis_at_neutral"][2] < 0 else 1.0,
                  1.0 if model["joints"]["neck_pitch_joint"]["axis_at_neutral"][1] > 0 else -1.0]
    spec = {
        "spec_version": SPEC_VERSION, "policy": policy_dir.name, "task": task, "robot_model": saved["robot_model"],
        "model_hash": hashlib.sha256(json.dumps(model["hashes"], sort_keys=True).encode()).hexdigest()[:16],
        "control_dt": dt, "default_pose": default, "limits": limits,
        "motors": {"position_p_gain": s.get("bam_kp"), "position_p_gain_trained_range": s.get("bam_kp_range"),
                   "supply_voltage": s.get("bam_voltage"), "xc330_joints": XC330_JOINTS,
                   "note": "Dynamixel position mode, firmware P gain as trained, I and D gain 0 (the simulated motor model)"},
    }
    common = {"reference_assistance": lambda v: not v, "neck_roll": lambda v: not v, "heading_hold": lambda v: not v,
              "lateral_hold": lambda v: not v}
    if task in ("walk", "crouch"):
        unsupported(s, {**common, "head_controller": lambda v: v in ("v1", "smooth"),
                        "head_style": lambda v: v in ("stabilize", "waddle"),
                        "natural_arms": lambda v: v or not ARM_JOINTS or not s["arm_swing_amplitude"]})
        if task == "walk" and s["turn_by_angle"]:
            unsupported(s, {"smooth_turns": lambda v: v, "turn_style": lambda v: v == "steps"})
        crouch = task == "crouch"
        steer = bool(s["steer_commands"]) and not crouch
        spec["observation"] = [
            {"kind": "ang_vel", "scale": 0.25}, {"kind": "gravity"},
            {"kind": "commands", "scale": [10.0, 10.0, 1.0] if s["steer_commands"] else [10.0] * 3},
            {"kind": "joint_pos", "joints": ALL_JOINTS}, {"kind": "joint_vel", "joints": ALL_JOINTS, "scale": 0.25},
            {"kind": "last_action"}, {"kind": "clock"},
        ]
        knee = s["knee_min_flex"]
        spec["action"] = {
            "kind": "reference_offset", "joints": LEG_JOINTS,
            "scales": [0.10, 0.15, 0.25, 0.25, 0.25] * 2 if crouch else [0.15, 0.32, 0.65, 0.95, 0.40] * 2,
            "filter": s["action_filter"], "speed_limits": leg_speed,
            "knee_min_flex": None if knee is None else {"left_knee_pitch_joint": knee, "right_knee_pitch_joint": -knee},
        }
        spec["gait"] = {"period": s["gait_period"], "stepping": not crouch}
        amplitude = 0.0
        if ARM_JOINTS and s["arm_swing_amplitude"] > 0:
            amplitude = min(s["arm_swing_amplitude"], 0.9 * 6.0 * s["gait_period"] / (2 * math.pi))
        spec["arms"] = {"joints": ARM_JOINTS, "amplitude": amplitude, "forward_signs": arm_forward_signs(),
                        "swing_start": [0.60, 0.10], "full_at_speed": 0.1, "ease_s": 0.2}
        spec["head"] = None if not s["head_stabilization"] else {
            "joints": neck, "signs": neck_signs, "limits": [limits[n] for n in neck], "controller": s["head_controller"],
            "style": s["head_style"], "waddle_yaw": s["head_waddle_yaw"], "nod_deg": s["head_nod_deg"],
            "cancel": s["head_cancel"], "yaw_cap": s["head_yaw_cap"], "bandwidth_hz": s["head_bandwidth_hz"],
            "rate_limit": s["head_rate_limit"], "steer_commands": steer, "turn_by_angle": bool(s["turn_by_angle"]) and steer,
        }
        spec["steering"] = None if not steer else {
            "heading_gain": s["steer_heading_gain"], "rate_cap": s["steer_rate_cap"], "turn_by_angle": bool(s["turn_by_angle"]),
            "turn_step_deg": s["turn_step_deg"], "first_step_deg": 30.0, "turn_settle_deg": s["turn_settle_deg"],
            "turn_command_cap": s["turn_command_cap"], "stepping_yaw": 0.05, "stepping_speed": 0.005,
            "trained_speed": s["speed"], "turn_rate_table": None,
        }
        if policy_dir.name in TURN_RATE_TABLES:
            import importlib

            table = importlib.import_module(TURN_RATE_TABLES[policy_dir.name])
            spec["steering"]["turn_rate_table"] = {"command": table.COMMAND.tolist(), "measured": table.MEASURED.tolist()}
        if crouch:
            from snu_gom_walk.crouch_reference import crouch_table

            grid, table, leans = crouch_table(s["stance_knee"], s.get("crouch_max_drop", 0.06))
            spec["crouch"] = {"max_drop": float(grid[-1]), "rows": table.tolist(), "default_rate": 0.04,
                              "trained_rates": [0.02, 0.07]}
    elif task in ("sitstand", "fall"):
        unsupported(s, common)
        act = LEG_JOINTS + neck + ARM_JOINTS
        legacy = s.get("sit_leg_scale") or 1.6
        scales = [0.3, 0.35, legacy, legacy, 0.8] * 2 + [0.6, 0.5] + [1.0] * len(ARM_JOINTS)
        up, down = list(scales), list(scales)
        if s.get("skill_actions") == "full_pitch":
            for i, name in enumerate(act):
                if "hip_pitch" in name or "knee" in name or "ankle" in name:
                    up[i] = max(limits[name][1] - default[name], 0.05)
                    down[i] = max(default[name] - limits[name][0], 0.05)
        spec["observation"] = [
            {"kind": "ang_vel", "scale": 0.25}, {"kind": "gravity"}, {"kind": "sit_command"},
            {"kind": "joint_pos", "joints": act}, {"kind": "joint_vel", "joints": act, "scale": 0.25}, {"kind": "last_action"},
        ]
        spec["action"] = {
            "kind": "split_scale", "joints": act, "scale_up": up, "scale_down": down, "filter": None,
            "speed_limits": leg_speed + [6.0, 6.0] + [6.0] * len(ARM_JOINTS),
            "knee_min_flex": {"left_knee_pitch_joint": 0.0, "right_knee_pitch_joint": -0.0},
        }
        spec["sit_command"] = 0.0 if task == "fall" else {"sit": 1.0, "stand": 0.0}.get(s.get("sit_mode"), None)
        if spec["sit_command"] is None:
            raise NotImplementedError("sit/stand policies trained on both commands need a command input; export sit or stand policies")
        if task == "fall":
            spec["episode_s"] = 3.0
    else:
        raise NotImplementedError(f"task {task!r}")

    weights = network(policy_dir / "model.pt", policy_dir / "policy_jit.pt", np.random.default_rng(0))
    np.testing.assert_allclose(run_numpy(weights, weights["check_obs"]), weights["check_out"], atol=1e-4)
    sizes = {"ang_vel": 3, "gravity": 3, "commands": 3, "sit_command": 1, "clock": 2, "last_action": len(spec["action"]["joints"])}
    size = sum(len(b["joints"]) if "joints" in b else sizes[b["kind"]] for b in spec["observation"])
    if size != weights["w0"].shape[1] or weights[f"w{int(weights['layers']) - 1}"].shape[0] != len(spec["action"]["joints"]):
        raise ValueError(f"{policy_dir.name}: spec has {size} inputs, network {weights['w0'].shape[1]}")
    out = Path(out_root) / policy_dir.name
    out.mkdir(parents=True, exist_ok=True)
    (out / "spec.json").write_text(json.dumps(spec, indent=1) + "\n")
    np.savez_compressed(out / "weights.npz", **weights)
    return out


def export_expressions(out_root=OUT):
    sys.path.insert(0, str(ROOT))
    from expressions import motions

    data = {"channels": list(motions.CHANNELS), "motions": motions.MOTIONS, "needs_bare_arm": list(motions.NEEDS_BARE_ARM),
            "bare_arm_deg": motions.BARE_ARM, "shell_safe_arm_deg": motions.SHELL_SAFE_ARM}
    Path(out_root).mkdir(parents=True, exist_ok=True)
    (Path(out_root) / "expressions.json").write_text(json.dumps(data, indent=1) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("policies", nargs="*", type=Path)
    args = ap.parse_args()
    for path in args.policies or [ROOT / "policies" / name for name in DEFAULT_POLICIES]:
        print("exported", export(path).relative_to(ROOT))
    export_expressions()
    print("exported deploy/bundles/expressions.json")


if __name__ == "__main__":
    main()
