import unittest

import numpy as np

from controls import turn_rate, turn_rate_stride_v2

TABLES = {"paw-stride-v1": turn_rate, "paw-stride-v2": turn_rate_stride_v2}


class TurnRateTest(unittest.TestCase):
    def test_measured_points_map_back_to_their_commands(self):
        for name, table in TABLES.items():
            for command, measured in zip(table.COMMAND, table.MEASURED):
                self.assertAlmostEqual(table.command_for(measured), command, places=9, msg=name)

    def test_monotonic_and_sign_preserving(self):
        rates = np.linspace(0.1, 0.7, 25)
        for name, table in TABLES.items():
            left = [table.command_for(r) for r in rates]
            right = [table.command_for(-r) for r in rates]
            self.assertTrue(np.all(np.diff(left) >= 0) and min(left) > 0, name)
            self.assertTrue(np.all(np.diff(right) <= 0) and max(right) < 0, name)
            self.assertEqual(table.command_for(0.0), 0.0)


if __name__ == "__main__":
    unittest.main()
