"""Scripted v2 arm swing: direction, counter-phase with the legs, limits."""

import unittest

from snu_gom_walk.model import ARM_JOINTS, MODEL_VERSION, arm_forward_signs, audit_model

try:
    import torch
    from snu_gom_walk.arm_swing import arm_swing_targets, effective_amplitude, peak_rate_per_radian
    from snu_gom_walk.gait import gait_targets
except ImportError:
    torch = None


@unittest.skipIf(MODEL_VERSION != "v2", "arms exist only in v2")
class ArmSignTests(unittest.TestCase):
    def test_signs_read_from_urdf(self):
        # Mirrored shoulders: a positive angle swings the left arm forward and the right arm back.
        self.assertEqual(arm_forward_signs(), [1.0, -1.0])


@unittest.skipIf(torch is None or MODEL_VERSION != "v2", "PyTorch and the v2 model required")
class ArmSwingTests(unittest.TestCase):
    def setUp(self):
        self.model = audit_model()
        self.signs = arm_forward_signs()
        self.phase = torch.linspace(0, 1, 2401)[:-1]
        self.speed = torch.full_like(self.phase, 0.025)

    def test_each_arm_opposes_its_own_leg(self):
        swing = arm_swing_targets(self.phase, self.speed, 2.4, 0.25, self.signs)
        forward = swing * torch.tensor(self.signs)  # + = arm forward
        _, _, foot_x = gait_targets(self.phase, self.speed, 2.4, 0.0)
        half_excursion = 0.025 * 2.4 * 0.65 / 2
        for arm, same_side, opposite in [(0, 0, 1), (1, 1, 0)]:
            # Exactly the opposite foot's fore-aft profile...
            torch.testing.assert_close(forward[:, arm], 0.25 * foot_x[:, opposite] / half_excursion)
            # ...so it runs against the same-side leg (not a perfect mirror: 35 % swing / 65 % stance).
            correlation = torch.corrcoef(torch.stack([forward[:, arm], foot_x[:, same_side]]))[0, 1]
            self.assertLess(float(correlation), -0.8)
        self.assertAlmostEqual(float(forward.abs().max()), 0.25, places=3)

    def test_still_when_standing(self):
        swing = arm_swing_targets(self.phase, torch.zeros_like(self.phase), 2.4, 0.25, self.signs)
        self.assertEqual(float(swing.abs().max()), 0.0)

    def test_within_joint_and_velocity_limits(self):
        velocity = min(self.model["joints"][name]["velocity"] for name in ARM_JOINTS)
        for period in [1.2, 2.4, 4.0]:
            amplitude = effective_amplitude(0.25, period, velocity)
            swing = arm_swing_targets(self.phase, self.speed, period, amplitude, self.signs)
            rate = (torch.roll(swing, -1, dims=0) - swing).abs().max() * len(self.phase) / period
            self.assertLessEqual(float(rate), 0.9 * velocity + 1e-3, period)
            self.assertLessEqual(float(rate), amplitude * peak_rate_per_radian(period) + 1e-3)
            for index, name in enumerate(ARM_JOINTS):
                self.assertGreater(float(swing[:, index].min()), self.model["joints"][name]["lower"])
                self.assertLess(float(swing[:, index].max()), self.model["joints"][name]["upper"])


if __name__ == "__main__":
    unittest.main()
