from render import *
import unittest


class View(unittest.TestCase):
    def test_T50_immutable(self):
        v = np.arange(256, dtype="u1")
        a = v.copy()
        a.setflags(write=False)
        for k in ["Nav2", "gray", "viridis", "Bands"]:
            rgb = paint(a, k)
            self.assertEqual(len(np.unique(rgb[[0, 1, 253, 254, 255]], axis=0)), 5)
            np.testing.assert_array_equal(a, v)


if __name__ == "__main__":
    unittest.main(verbosity=2)
