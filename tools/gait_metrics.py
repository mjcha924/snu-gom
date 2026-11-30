"""Gait smoothness metrics from a record_rollout.py episode (.npz): torso roll/pitch, sideways sway,
head stability (torso + neck, world frame), cadence. Optionally split at a stop time.

  python tools/gait_metrics.py <episode.npz> [--stop-at 6] [--json out.json]

Episodes come from a per-step rollout recorder (root pose, joint positions/velocities/targets, foot
contacts at 50 Hz); joint order is taken from joint_names.
"""

import argparse
import json

import numpy as np
from scipy.spatial.transform import Rotation as R


def window_metrics(d, sel, dt):
    q = d["root_quat"][sel]  # w x y z
    rpy = R.from_quat(np.column_stack([q[:, 1], q[:, 2], q[:, 3], q[:, 0]])).as_euler("xyz")
    roll, pitch, yaw = np.unwrap(rpy, axis=0).T
    names = list(d["joint_names"])
    legs = [i for i, n in enumerate(names) if any(k in n for k in ("hip", "knee", "ankle"))]
    neck_yaw = d["joint_pos"][sel, names.index("neck_yaw_joint")]
    neck_pitch = d["joint_pos"][sel, names.index("neck_pitch_joint")]
    head_pitch = pitch + neck_pitch  # neck pitch axis ~ +y
    head_yaw = yaw - neck_yaw  # neck yaw axis is -z
    pos = d["root_pos"][sel]
    t = np.arange(len(pos)) * dt
    detrend = lambda x: x - np.polyval(np.polyfit(t, x, 1), t)
    c = d["contacts"][sel].astype(int)
    touchdowns = int(((c[1:] == 1) & (c[:-1] == 0)).sum())
    duration = len(pos) * dt
    p2p = lambda x: float(np.degrees(np.ptp(x)))
    rms = lambda x: float(np.degrees(np.sqrt(np.mean(detrend(x) ** 2))))
    return {
        "seconds": round(duration, 2),
        "forward_m": round(float(pos[-1, 0] - pos[0, 0]), 3),
        "speed_mps": round(float((pos[-1, 0] - pos[0, 0]) / duration), 3),
        "torso_roll_rms_deg": round(rms(roll), 2), "torso_roll_p2p_deg": round(p2p(detrend(roll)), 2),
        "torso_pitch_rms_deg": round(rms(pitch), 2),
        "head_pitch_rms_deg": round(rms(head_pitch), 2), "head_yaw_rms_deg": round(rms(head_yaw), 2),
        "head_roll_rms_deg": round(rms(roll + d["joint_pos"][sel, names.index("neck_roll_joint")]), 2)
        if "neck_roll_joint" in names else round(rms(roll), 2),  # no neck roll joint: the head rolls with the torso
        "torso_yaw_rms_deg": round(rms(yaw), 2),
        "lateral_sway_rms_mm": round(float(np.sqrt(np.mean(detrend(pos[:, 1]) ** 2)) * 1000), 1),
        "base_height_rms_mm": round(float(np.std(pos[:, 2]) * 1000), 2),
        "touchdowns_per_s": round(touchdowns / duration, 2),
        "both_feet_down": round(float((c.sum(1) == 2).mean()), 3),
        "leg_joint_speed_rms": round(float(np.sqrt(np.mean(d["joint_vel"][sel][:, legs] ** 2))), 3),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("npz")
    ap.add_argument("--stop-at", type=float)
    ap.add_argument("--settle", type=float, default=1.0, help="skip this many seconds at the start")
    ap.add_argument("--json")
    a = ap.parse_args()
    d = dict(np.load(a.npz))
    dt = float(d["time"][1] - d["time"][0])
    t = d["time"]
    out = {}
    if a.stop_at is None:
        out["walking"] = window_metrics(d, t >= a.settle, dt)
    else:
        out["walking"] = window_metrics(d, (t >= a.settle) & (t < a.stop_at), dt)
        out["stopped_after_1s"] = window_metrics(d, t >= a.stop_at + 1.0, dt)
    print(json.dumps(out, indent=1))
    if a.json:
        open(a.json, "w").write(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
