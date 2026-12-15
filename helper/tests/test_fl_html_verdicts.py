"""The first-layer report page (lidar_service.fl_html) with per-object
verdicts: an object without plastic (median None) renders as "n/a" and
"failed", a thin one as "borderline"; no crash on the None median."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."),
                os.path.join(HERE, "..", "..", "klipper")]  # lidar.py
import lidar  # noqa: E402
import lidar_service  # noqa: E402

STRIPS = [96.0 + 26.0 * i for i in range(8)]       # X 82..308
YS = [84.0 + 2.0 * j for j in range(70)]           # Y 84..222


def square(x, y, w=40.0):
    return [(x, y), (x + w, y), (x + w, y + w), (x, y + w)]


def scans(objects, layers, z=3.2):
    """A flat plate with layers[i] mm of plastic in objects[i]."""
    gx = [lidar.BIN_MIN + (g + 0.5) * lidar.GROUP * lidar.BIN
          for g in range(lidar.NGROUPS)]
    before, after = {}, {}
    for sx in STRIPS:
        rb, ra = [], []
        for y in YS:
            rb.append([z] * lidar.NGROUPS)
            ra.append([z - next((layers[i] for i, p in enumerate(objects)
                                 if lidar._in_poly(sx - gx[g], y, p)), 0.0)
                       for g in range(lidar.NGROUPS)])
        before[sx], after[sx] = rb, ra
    plan = {"strips": STRIPS, "ys": YS, "x_dir": -1.0, "z_before": z,
            "z_after": z, "height": 0.2, "step": 2.0,
            "objects": [{"name": "o%d" % i, "polygon": p}
                        for i, p in enumerate(objects)]}
    return plan, before, after


class NoneMedian(unittest.TestCase):
    def test_none_median_renders(self):
        plan, b, a = scans([square(100, 100), square(170, 100),
                            square(240, 100)], [0.20, 0.0, 0.12])
        res, tmap = lidar.fl_analyze(plan, b, a)
        self.assertEqual([o["verdict"] for o in res["objects"]],
                         ["ok", "failed", "borderline"])
        self.assertIsNone(res["objects"][1]["median"])
        meta = {"time": "2026-12-14T10:00:00", "file": "x.gcode",
                "filament_name": "PLA"}
        html = lidar_service.fl_html(meta, plan, res, tmap)
        self.assertIn("failed", html)
        self.assertIn("n/a", html)
        self.assertIn("borderline", html)


if __name__ == "__main__":
    unittest.main(verbosity=2)
