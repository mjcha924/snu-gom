"""Compare the robot runtime with a recorded training-environment episode (deploy/check_replay.py writes them).

For every control step the runtime gets the same sensor readings the simulated policy saw. It must build the same
policy input, the network must give the same action, and the same action must give the same joint targets.
The episode's command changes (walk schedule, crouch depth) are taken from the recording. numpy only.

    python deploy/replay.py deploy/replays/*.npz
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gom_runtime.bundle import Bundle  # noqa: E402
from gom_runtime.scripted import HeadState  # noqa: E402
from gom_runtime.sensors import Sensors  # noqa: E402
from gom_runtime.skills import GaitSkill, Shared, make_skill  # noqa: E402

BUNDLES = Path(__file__).resolve().parent / "bundles"


def yaw_request(value):
    if value is None:
        return None
    if isinstance(value, str):
        return ("turn", float(value.split(":")[1]))
    return float(value)


def compare(path, bundles=BUNDLES):
    d = np.load(path, allow_pickle=False)
    bundle = Bundle(Path(bundles) / str(d["policy"]))
    skill = make_skill(bundle)
    names = [str(n) for n in d["joint_names"]]
    shared = Shared(dict(zip(names, d["init_targets"].tolist())))
    shared.head = HeadState(0.0)
    skill.enter(shared)
    gait = isinstance(skill, GaitSkill)
    if gait:
        skill.commands[:] = d["init_commands"]
    rows = json.loads(str(d["schedule"]))
    previous = -1
    worst = {"obs": 0.0, "action": 0.0, "target": 0.0, "gravity": 0.0}
    where = {}
    for k in range(len(d["obs"])):
        sensors = Sensors(dict(zip(names, d["joint_pos"][k].tolist())), dict(zip(names, d["joint_vel"][k].tolist())),
                          d["ang_vel"][k].astype(float), d["quat"][k].astype(float))
        errors = {"gravity": np.abs(sensors.gravity - d["gravity"][k]).max()}
        if not gait:  # the environment switches the sit command on in its first step; the runtime sends it from the start
            skill.command = float(d["obs"][k][6])
        obs = skill.observe(sensors, shared)
        errors["obs"] = np.abs(obs - d["obs"][k]).max()
        errors["action"] = np.abs(skill.net(obs) - d["action"][k]).max()
        if gait and skill.steering and d["schedule_index"][k] != previous:
            previous = int(d["schedule_index"][k])
            row = rows[previous]
            skill.pending = (float(row[1]), yaw_request(row[2]))
        if gait and skill.crouch:
            skill.drop_goal = float(d["drop_goal"][k])
        skill.act(d["action"][k].astype(float), sensors, shared)
        shared.tick += 1
        errors["target"] = max(abs(shared.targets[n] - d["targets"][k][i]) for i, n in enumerate(names))
        for key, value in errors.items():
            if value > worst[key]:
                worst[key], where[key] = float(value), k
    return {"episode": Path(path).name, "policy": str(d["policy"]), "steps": len(d["obs"]), "worst": worst, "at_step": where}


def main():
    ok = True
    for path in sys.argv[1:]:
        report = compare(path)
        good = report["worst"]["obs"] < 1e-3 and report["worst"]["target"] < 1e-4 and report["worst"]["action"] < 1e-3
        ok &= good
        print("PASS" if good else "FAIL", json.dumps(report))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
