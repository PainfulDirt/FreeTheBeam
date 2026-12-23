"""installer/ftb/presets.py: printer presets and the mount geometry (the
area the laser reaches must be what lidar.py computes)."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "klipper", "tests"))
from ftb import presets  # noqa: E402
import fake_klipper  # noqa: E402


class Geometry(unittest.TestCase):
    def test_laser_area_matches_plugin(self):
        for case in (fake_klipper.K1, fake_klipper.SMALL,
                     dict(axis_min=(0.0, 0.0), axis_max=(230.0, 225.0),
                          offset=(30.0, 20.0))):
            with self.subTest(case):
                L, log, objs = fake_klipper.make_lidar(**case)
                travel = (case["axis_min"][0], case["axis_max"][0],
                          case["axis_min"][1], case["axis_max"][1])
                got = presets.laser_area(travel, case["offset"],
                                         case.get("mesh_min"),
                                         case.get("mesh_max"))
                self.assertEqual(got, L._laser_area(3.0))

    def test_coverage(self):
        self.assertEqual(presets.coverage((0, 50, 0, 100), (0, 100, 0, 100)),
                         0.5)
        self.assertEqual(presets.coverage((5, 270, 5, 265), (5, 270, 5, 265)),
                         1.0)
        self.assertEqual(presets.coverage((10, 5, 0, 100), (0, 100, 0, 100)),
                         0.0)

    def test_scan_z_for(self):
        self.assertEqual(presets.scan_z_for(23.5), 3.0)
        self.assertEqual(presets.scan_z_for(20), 6.5)
        for bad in (0, -3, 26.0):
            with self.subTest(bad), self.assertRaises(ValueError):
                presets.scan_z_for(bad)

    def test_mount_warnings(self):
        self.assertEqual(presets.mount_warnings(3.0, 0.9), [])
        w = presets.mount_warnings(1.5, 0.9)
        self.assertTrue(w and "1.5" in w[0])
        self.assertTrue(presets.mount_warnings(12.0, 0.9))
        w = presets.mount_warnings(3.0, 0.4)
        self.assertTrue(w and "40 %" in w[0])


class Presets(unittest.TestCase):
    def test_k1max_values(self):
        p = presets.PRESETS["k1max"]
        self.assertEqual(p["mount"], {"x_offset": -36.0, "y_offset": -21.2,
                                      "x_dir": -1, "scan_z": 3.0})
        self.assertEqual(p["mesh_min"], (5.0, 5.0))
        self.assertEqual(p["mesh_max"], (270.0, 265.0))
        self.assertEqual(p["twist_y"], 145.0)
        self.assertEqual(p["ytwist_x"], (100.0, 200.0))
        self.assertEqual(p["touch"], "load_cell")

    def test_for_target(self):
        self.assertEqual(presets.for_target("k1")[0], "k1max")
        self.assertIn("generic", presets.for_target("k1"))
        self.assertEqual(presets.for_target("host")[0], "generic")
        self.assertIn("ender3v3se", presets.for_target("host"))


if __name__ == "__main__":
    unittest.main()
