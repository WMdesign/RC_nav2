import unittest, tempfile
from sample_field import *


class Field(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as d:
            cls.a, cls.rec = generate(Path(d))
            cls.f = read(Path(d) / "field.yaml")

    def test_T37_beams(self):
        b = [v for v in self.rec if v[0].startswith("limit_frame_beam")]
        self.assertEqual([v[8] for v in b], [0, 18, 17, 17])
        self.assertEqual([v[9] for v in b], [36, 36, 19, 19])

    def test_T38_ground(self):
        self.assertAlmostEqual(self.a["clearance"][20, 155], 0.29)
        self.assertEqual(self.a["elevation"][20, 155], 0)
        old = np.loadtxt(C / "maps/elevation.csv", delimiter=",")
        self.assertLess(np.nanmax(abs(self.a["elevation"] - old)), 1e-6)

    def test_T39_posts(self):
        measured = [
            np.mean(x["vertices"], axis=0) for x in self.f["objects"] if x["type"] == "polygon"
        ]
        np.testing.assert_allclose(
            measured, [[1.42, -1.6], [0.58, -1.6], [1.42, -2.44], [0.58, -2.44]]
        )

    def test_T47_grid(self):
        with tempfile.TemporaryDirectory() as d:
            for r in [0.05, 0.025, 0.02]:
                a, rows = generate(
                    Path(d), r, [-6.75, -2.6], [int(np.ceil(13.25 / r)), int(np.ceil(5.1 / r))]
                )
                self.assertEqual(len(rows), 760)
                self.assertAlmostEqual(a["elevation"][int(4.6 / r), int(8.75 / r)], 0.30)
                self.assertEqual(sum(int(v[9] or 0) > 0 for v in rows), 4)


if __name__ == "__main__":
    unittest.main(verbosity=2)
