import unittest

import numpy as np

from expressions.motions import (
    BARE_ARM, CHANNELS, MAX_ARM_RATE, MAX_DROP_RATE, MAX_HEAD_RATE, MOTIONS, NEEDS_BARE_ARM, SHELL_SAFE_ARM, duration, pose,
)


class ExpressionMotionTest(unittest.TestCase):
    def curve(self, name):
        t = np.arange(0, duration(name) + 0.02, 0.02)
        return np.array([[pose(name, x)[c] for c in CHANNELS] for x in t])

    def test_every_motion_starts_and_ends_at_rest(self):
        for name in MOTIONS:
            with self.subTest(name):
                curve = self.curve(name)
                np.testing.assert_allclose(curve[[0, -1]], 0, atol=1e-9)

    def test_high_arm_only_with_the_head_raised(self):
        for name in NEEDS_BARE_ARM:
            for t in np.arange(0, duration(name), 0.02):
                p = pose(name, t)
                if p["right"] > 90:
                    self.assertLessEqual(p["yaw"], -5, f"{name} t={t:.2f}")
                    self.assertLessEqual(p["pitch"], -20, f"{name} t={t:.2f}")

    def test_ranges_and_speeds(self):
        for name in MOTIONS:
            with self.subTest(name):
                curve = self.curve(name)
                rate = np.abs(np.diff(curve, axis=0)) / 0.02
                arm = BARE_ARM if name in NEEDS_BARE_ARM else SHELL_SAFE_ARM
                self.assertLessEqual(np.abs(curve[:, :2]).max(), arm + 1e-9)
                self.assertLessEqual(np.abs(curve[:, 2]).max(), 60.0)  # yaw: neck allows +-88, balance checked to 60 in simulation
                self.assertLessEqual(np.abs(curve[:, 3]).max(), 28.0)  # pitch: neck limit about +-29
                self.assertGreaterEqual(curve[:, 4].min(), -1e-9)
                self.assertLessEqual(curve[:, 4].max(), 50.0)
                self.assertLessEqual(rate[:, :2].max(), MAX_ARM_RATE)
                self.assertLessEqual(rate[:, 2:4].max(), MAX_HEAD_RATE)
                self.assertLessEqual(rate[:, 4].max(), MAX_DROP_RATE)


if __name__ == "__main__":
    unittest.main()
