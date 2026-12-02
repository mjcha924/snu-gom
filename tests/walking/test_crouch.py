import unittest

import numpy as np

from snu_gom_walk.crouch_reference import MODEL, _balance, _link_inertials, crouch_pose, crouch_table
from snu_gom_walk.model import ALL_JOINTS, ARM_JOINTS, LEG_JOINTS, stance_configuration


class CrouchReferenceTest(unittest.TestCase):
    def test_starts_at_the_walking_stance(self):
        positions, _, _ = stance_configuration(0.45, MODEL)
        _, table, _ = crouch_table(0.45)
        np.testing.assert_allclose(table[0], [positions[n] for n in LEG_JOINTS], atol=1e-9)

    def test_path_is_flat_balanced_and_inside_limits(self):
        grid, table, leans = crouch_table(0.45)
        inertials = _link_inertials()
        height0, offset0, box_height = _balance(crouch_pose(0.225, 0.45), inertials)
        for drop, row, lean in zip(grid, table, leans):
            positions = {**{n: 0.0 for n in ALL_JOINTS + ARM_JOINTS}, **dict(zip(LEG_JOINTS, row))}
            height, offset, tilt = _balance(positions, inertials, lean)
            self.assertLess(abs(height0 - height - drop), 1e-3)
            self.assertLess(abs(offset - offset0), 2e-3)
            self.assertLess(abs(tilt - box_height), 1e-3)  # foot corners are a 3D box: constant extent = flat foot
            for n in LEG_JOINTS:
                self.assertTrue(MODEL["joints"][n]["lower"] < positions[n] < MODEL["joints"][n]["upper"], n)


if __name__ == "__main__":
    unittest.main()
