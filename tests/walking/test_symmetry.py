"""CPU checks for the left-right mirror used by the symmetry loss."""

import unittest

import torch

from snu_gom_walk import symmetry
from snu_gom_walk.model import LEG_JOINTS, audit_model, stance_configuration


class SymmetryTest(unittest.TestCase):
    def test_mirror_twice_is_identity(self):
        for tail, size in ((False, 45), (True, 63)):
            index, sign = symmetry._vector_layout(tail)
            x = torch.randn(5, size)
            self.assertEqual(len(index), size)
            torch.testing.assert_close(symmetry._apply(symmetry._apply(x, index, sign), index, sign), x)

    def test_stance_is_its_own_mirror(self):
        positions, _, _ = stance_configuration(0.45, audit_model())
        stance = torch.tensor([positions[name] for name in LEG_JOINTS])
        torch.testing.assert_close(symmetry._apply(stance, *symmetry.mirror_table(LEG_JOINTS)), stance)


if __name__ == "__main__":
    unittest.main()
