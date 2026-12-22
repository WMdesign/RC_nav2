from geometry import *
import unittest


class Geometry(unittest.TestCase):
    def test_T34_frames(self):
        t = forward(ET.parse(R / "robot.urdf"), [0, 0, 0])
        np.testing.assert_allclose(t["FL_thigh"][:3, 3], [0.25375, 0.15556949, -0.0005492148])
        np.testing.assert_allclose(
            pose(ET.fromstring('<origin rpy="0 0 1.570796326795"/>'))[:3, 0], [0, 1, 0], atol=1e-10
        )

    def test_T35_hull(self):
        s = contour(np.array([[1, 0], [0, 1], [-1, 0], [0, -1]]))
        self.assertAlmostEqual(s["inscribed_radius"], 2**-0.5)
        self.assertAlmostEqual(s["circumscribed_radius"], 1)

    def test_T36_offset(self):
        self.assertAlmostEqual(
            contour(np.array([[-2, -2], [2, -2], [2, 0.1], [-2, 0.1]]))["inscribed_radius"], 0.1
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
