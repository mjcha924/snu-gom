"""CPU checks for the robot runtime in deploy/ (no Isaac Sim): bundles current, replays matching, controller handovers."""

import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEPLOY = ROOT / "deploy"
sys.path.insert(0, str(DEPLOY))

from gom_runtime import Controller, EchoIO, Settings, imu_to_torso  # noqa: E402
from gom_runtime.bundle import load_bundles  # noqa: E402
from gom_runtime.hardware import JointCalibration  # noqa: E402
from gom_runtime.scripted import Expressions  # noqa: E402
from gom_runtime.sensors import quaternion, rotation  # noqa: E402
from replay import compare  # noqa: E402


def tilted(degrees, axis=1):
    half = math.radians(degrees) / 2
    q = np.zeros(4)
    q[0], q[1 + axis] = math.cos(half), math.sin(half)
    return q


def assert_same(test, a, b, path="spec"):
    """Equal JSON values, floats to 1e-9 (another CPU may round the robot-model maths differently in the last bit)."""
    if isinstance(a, dict):
        test.assertEqual(set(a), set(b), path)
        for key in a:
            assert_same(test, a[key], b[key], f"{path}.{key}")
    elif isinstance(a, list):
        test.assertEqual(len(a), len(b), path)
        for i, (x, y) in enumerate(zip(a, b)):
            assert_same(test, x, y, f"{path}[{i}]")
    elif isinstance(a, float) or isinstance(b, float):
        test.assertAlmostEqual(a, b, delta=1e-9 * max(1.0, abs(a)), msg=path)
    else:
        test.assertEqual(a, b, path)


class BundleTests(unittest.TestCase):
    def test_numpy_network_matches_torch_at_export(self):
        bundles = load_bundles(DEPLOY / "bundles")
        self.assertGreaterEqual(len(bundles), 4)
        for name, bundle in bundles.items():
            with self.subTest(name):
                self.assertTrue(bundle.self_check())

    def test_bundles_are_current(self):
        """Re-export into a temporary folder: specs and weights must equal the committed bundles (run deploy/export.py)."""
        try:
            import torch  # noqa: F401
        except ImportError:
            self.skipTest("export needs torch")
        with tempfile.TemporaryDirectory() as tmp:
            code = ("import sys; sys.path.insert(0, 'deploy'); import export; from pathlib import Path\n"
                    f"[export.export(Path('policies') / name, Path({tmp!r})) for name in export.DEFAULT_POLICIES]\n"
                    f"export.export_expressions(Path({tmp!r}))")
            env = {**os.environ, "SNU_GOM_MODEL": "v2_direct_paw"}
            subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, check=True)
            self.assertEqual(json.loads((Path(tmp) / "expressions.json").read_text()),
                             json.loads((DEPLOY / "bundles/expressions.json").read_text()))
            for folder in sorted(Path(tmp).glob("*/spec.json")):
                name = folder.parent.name
                with self.subTest(name):
                    assert_same(self, json.loads(folder.read_text()), json.loads((DEPLOY / "bundles" / name / "spec.json").read_text()))
                    with np.load(folder.parent / "weights.npz") as new, np.load(DEPLOY / "bundles" / name / "weights.npz") as old:
                        for key in ("obs_mean", "obs_std", "w0", "b0", "w3", "b3"):
                            np.testing.assert_array_equal(new[key], old[key])


class ReplayTests(unittest.TestCase):
    def test_runtime_reproduces_training_environment(self):
        """deploy/replays: episodes recorded in Isaac Lab by deploy/check_replay.py."""
        episodes = sorted((DEPLOY / "replays").glob("*.npz"))
        self.assertEqual({p.stem for p in episodes}, {"walk", "crouch", "sitdown", "fall"})
        for path in episodes:
            with self.subTest(path.stem):
                worst = compare(path)["worst"]
                self.assertLess(worst["obs"], 1e-3)
                self.assertLess(worst["action"], 1e-3)
                self.assertLess(worst["target"], 1e-4)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.controller = Controller.from_folder(DEPLOY / "bundles")
        self.io = EchoIO(self.controller.start_pose())
        self.controller.start(self.io.read())

    def run_for(self, seconds, plan=None):
        c, plan = self.controller, dict(plan or {})
        start = c.time
        for i in range(round(seconds / c.dt)):
            t = round(start + i * c.dt, 2)
            if t in plan:
                plan[t]()
            before = dict(self.io.pose)
            targets = c.step(self.io.read())
            self.check(targets, before)
            self.io.write(targets)

    def check(self, targets, before):
        c = self.controller
        for joint, value in targets.items():
            self.assertTrue(math.isfinite(value), joint)
            low, high = c.limits[joint]
            self.assertTrue(low - 1e-9 <= value <= high + 1e-9, joint)
        skill = c.active
        if skill is not None:  # leg targets never move faster than the trained speed limits
            for joint, limit in zip(skill.joints, skill.speed):
                self.assertLessEqual(abs(targets[joint] - before[joint]), limit * c.dt + 1e-9, joint)

    def modes(self):
        return [message.split()[1] for _, message in self.controller.events if message.startswith("mode")]

    def test_greet_walk_turn_crouch_sit(self):
        c = self.controller
        self.run_for(26, {0.5: lambda: c.greet("wave"), 7.0: lambda: c.walk(0.15), 11.0: lambda: c.turn(90),
                          15.0: c.stop, 16.0: lambda: c.crouch(0.04), 20.0: c.sit})
        self.assertEqual(self.modes(), ["crouch", "walk", "crouch", "sit"])
        switch = [t for t, m in c.events if m == "mode crouch"][1]
        self.assertGreaterEqual(switch, 16.0 + Settings.stand_before_switch_s)  # stood still before the handover

    def test_fall_then_resume(self):
        c = self.controller
        self.run_for(1.0)
        self.io.quat = tilted(40)
        self.run_for(3.5)
        self.assertEqual(c.mode, "down")
        c.resume()
        self.run_for(0.2)
        self.assertEqual(c.mode, "down")  # still lying: resume waits for a person to stand it up
        self.io.quat = np.array([1.0, 0, 0, 0])
        c.resume()
        self.run_for(0.2)
        self.assertEqual(self.modes(), ["crouch", "fall", "down", "crouch"])

    def test_bare_arm_greetings_need_the_setting(self):
        with self.assertRaises(ValueError):
            self.controller.greet("wave_high")


class PartsTests(unittest.TestCase):
    def test_expressions_match_motions_module(self):
        sys.path.insert(0, str(ROOT))
        from expressions.motions import MOTIONS, duration, pose

        exported = Expressions(DEPLOY / "bundles/expressions.json")
        for name in MOTIONS:
            for t in np.linspace(-0.5, duration(name) + 0.5, 37):
                a, b = pose(name, t), exported.pose(name, t)
                self.assertTrue(all(abs(a[k] - b[k]) < 1e-12 for k in a), name)

    def test_turn_rate_table_matches_controls(self):
        sys.path.insert(0, str(ROOT))
        from controls import turn_rate, turn_rate_stride_v2
        from gom_runtime.scripted import turn_command_for

        for policy, module in (("paw-stride-v1", turn_rate), ("paw-stride-v2", turn_rate_stride_v2)):
            table = json.loads((DEPLOY / f"bundles/{policy}/spec.json").read_text())["steering"]["turn_rate_table"]
            for rate in np.linspace(-0.8, 0.8, 33):
                self.assertAlmostEqual(turn_command_for(rate, table), module.command_for(rate), places=12, msg=policy)

    def test_imu_mounting(self):
        mount = rotation(tilted(90, axis=2))  # IMU yawed 90 deg on the torso
        torso = tilted(20)  # torso pitched 20 deg
        imu_quat = quaternion(rotation(torso) @ mount)
        gyro, quat = imu_to_torso(mount.T @ np.array([0.1, 0.2, 0.3]), imu_quat, mount)
        np.testing.assert_allclose(gyro, [0.1, 0.2, 0.3], atol=1e-12)
        np.testing.assert_allclose(rotation(quat), rotation(torso), atol=1e-12)

    def test_example_calibration_is_refused(self):
        from gom_runtime import Calibration

        with self.assertRaises(ValueError):
            Calibration(DEPLOY / "calibration.example.json")
        data = json.loads((DEPLOY / "calibration.example.json").read_text())
        names = set(Controller.from_folder(DEPLOY / "bundles").limits)
        self.assertEqual(set(data["joints"]), names)

    def test_calibration_round_trip(self):
        joint = JointCalibration(id=3, zero_tick=2048, direction=-1, min_rad=-1.0, max_rad=1.5)
        for rad in (-0.7, 0.0, 1.2):
            self.assertAlmostEqual(joint.to_rad(joint.to_ticks(rad)), rad, delta=2 * math.pi / 4096)
        self.assertEqual(joint.to_ticks(3.0), joint.to_ticks(1.5))  # clamped to the measured travel


if __name__ == "__main__":
    unittest.main()
