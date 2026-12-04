import unittest

import numpy as np

from controls.turn_rate import COMMAND, MEASURED, command_for


class TurnRateTest(unittest.TestCase):
    def test_measured_points_map_back_to_their_commands(self):
        for command, measured in zip(COMMAND, MEASURED):
            self.assertAlmostEqual(command_for(measured), command, places=9)

    def test_monotonic_and_sign_preserving(self):
        rates = np.linspace(0.1, 0.7, 25)
        left = [command_for(r) for r in rates]
        right = [command_for(-r) for r in rates]
        self.assertTrue(np.all(np.diff(left) >= 0) and min(left) > 0)
        self.assertTrue(np.all(np.diff(right) <= 0) and max(right) < 0)
        self.assertEqual(command_for(0.0), 0.0)


if __name__ == "__main__":
    unittest.main()
