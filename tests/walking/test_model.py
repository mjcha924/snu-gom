"""CPU checks for the supplied detailed robot, independent of the legacy proxy."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from snu_gom_walk.model import ALL_JOINTS, ARM_JOINTS, FOOT_LINKS, LEG_JOINTS, MODEL_VERSION, ROOT, URDF, audit_model

# Per model version (SNU_GOM_MODEL): mass, bodies, visual meshes, collision boxes, initial height range.
# The direct models use convex-hull collision meshes for the belly and both paws; every other collision is a box.
DIRECT = dict(mass=1.24520366967, bodies=15, meshes=123, collisions=40, height=(0.16, 0.19), hulls={
    "belly_fixed_collision_hull.stl", "left_cute_collision_hull.stl", "right_cute_collision_hull.stl"})
EXPECTED = {
    "v1": dict(mass=1.19250734231, bodies=13, meshes=79, collisions=29, height=(0.15, 0.18)),
    "v2": dict(mass=1.43720222191, bodies=15, meshes=87, collisions=39, height=(0.16, 0.19)),
    "v2_direct": DIRECT,
    "v2_direct_rom": DIRECT,
    "v2_direct_paw": {**DIRECT, "collisions": 38, "hulls": {"belly_fixed_collision_hull.stl"}},
}[MODEL_VERSION]


class DetailedRobotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = audit_model()
        cls.robot = ET.parse(URDF).getroot()

    def test_mass_and_joint_contract(self):
        self.assertAlmostEqual(self.model["mass_kg"], EXPECTED["mass"], places=8)
        self.assertEqual(len(LEG_JOINTS), 10)
        self.assertEqual(len(ALL_JOINTS), 12)
        self.assertEqual(len(ARM_JOINTS), 0 if MODEL_VERSION == "v1" else 2)
        self.assertEqual(set(self.model["joints"]), set(ALL_JOINTS + ARM_JOINTS))
        self.assertEqual(len(self.model["body_masses"]), EXPECTED["bodies"])

    def test_relative_meshes_are_self_contained(self):
        meshes = self.robot.findall("link/visual/geometry/mesh")
        self.assertEqual(len(meshes), EXPECTED["meshes"])
        for mesh in meshes:
            name = mesh.get("filename")
            self.assertFalse(Path(name).is_absolute())
            path = (URDF.parent / name).resolve()
            self.assertTrue(path.is_relative_to(ROOT / "snu_gom_description"))
            self.assertTrue(path.is_file(), str(path))
            self.assertIn(str(path.relative_to(ROOT)), self.model["hashes"])

    def test_provisional_limits_and_axes(self):
        for name, values in self.model["joints"].items():
            self.assertLess(values["lower"], values["upper"], name)
            self.assertAlmostEqual(values["effort"], 0.15)
            self.assertAlmostEqual(values["velocity"], 1.0)
            self.assertAlmostEqual(np.linalg.norm(values["axis_at_neutral"]), 1.0, places=5)
        left = self.model["joints"]["left_knee_pitch_joint"]["axis_at_neutral"]
        right = self.model["joints"]["right_knee_pitch_joint"]["axis_at_neutral"]
        self.assertLess(np.dot(left, right), -0.99)

    def test_primitive_collision_and_foot_contract(self):
        collisions = self.robot.findall("link/collision")
        self.assertEqual(len(collisions), EXPECTED["collisions"])
        hulls = [Path(c.find("geometry/mesh").get("filename")).name for c in collisions if c.find("geometry/box") is None]
        self.assertEqual(sorted(hulls), sorted(EXPECTED.get("hulls", set())))
        self.assertEqual(set(self.model["foot_corners"]), set(FOOT_LINKS))
        for corners in self.model["foot_corners"].values():
            self.assertEqual(np.array(corners).shape, (8, 3))
        self.assertGreater(self.model["initial_height"], EXPECTED["height"][0])
        self.assertLess(self.model["initial_height"], EXPECTED["height"][1])


if __name__ == "__main__":
    unittest.main()
