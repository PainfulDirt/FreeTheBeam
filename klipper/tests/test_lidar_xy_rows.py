"""LIDAR_XY_CHECK: the rows of photos (custom/lidar_checks.py xy_rows). Run
from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_xy_rows.py'
"""
import math
import unittest

import lidar_fixture  # noqa: F401  (klipper/ on sys.path)

import lidar_checks as lc

K1 = (52.0, 306.0, 36.0, 286.0)        # nozzle x0, x1, y0, y1


def steps(points):
    return [math.hypot(b[0] - a[0], b[1] - a[1])
            for a, b in zip(points, points[1:])]


class TestRows(unittest.TestCase):
    def rows(self, kin="corexy", area=K1, step=3.0, reverse=12,
             motors="AB"):
        return lc.xy_rows(kin, area, step, reverse, motors)

    def inside(self, r, area):
        ways = [r["lead"], r["points"]] + [w for _, w in r["reverse"]]
        for x, y in [p for w in ways for p in w]:
            self.assertTrue(area[0] - 1e-6 <= x <= area[1] + 1e-6
                            and area[2] - 1e-6 <= y <= area[3] + 1e-6,
                            (r["motor"], x, y))

    def test_corexy_each_row_turns_one_motor(self):
        a, b = self.rows()
        self.assertEqual([a["motor"], b["motor"]], ["A", "B"])
        self.assertEqual([a["label"], b["label"]], ["X+Y", "X-Y"])
        self.assertEqual([a["stepper"], b["stepper"]],
                         ["stepper_x", "stepper_y"])
        still_a = [x - y for x, y in a["lead"] + a["points"]]
        still_b = [x + y for x, y in b["lead"] + b["points"]]
        self.assertLess(max(still_a) - min(still_a), 1e-6)
        self.assertLess(max(still_b) - min(still_b), 1e-6)
        for r, sign in ((a, 1), (b, -1)):
            self.assertAlmostEqual(r["k"], math.sqrt(2.0))
            for u, (x, y) in zip(r["belt"], r["points"]):
                self.assertAlmostEqual(u, x + sign * y, 3)
            self.assertEqual(r["belt"], sorted(r["belt"]))
            self.inside(r, K1)
            # nearly the whole depth of the area (lead-in taken off)
            ys = [p[1] for p in r["points"]]
            self.assertGreater(max(ys) - min(ys), 250 - 4 * 3.0)

    def test_equal_steps_from_the_lead_in_on(self):
        for kin in ("corexy", "cartesian"):
            for r in self.rows(kin):
                d = steps(r["lead"] + r["points"])
                self.assertEqual(len(r["lead"]), 3)
                self.assertLess(max(abs(v - 3.0) for v in d), 1e-3)

    def test_reverse_spots(self):
        for r in self.rows() + self.rows("cartesian"):
            idx = [i for i, _ in r["reverse"]]
            self.assertEqual(len(idx), 12)
            self.assertEqual(idx, sorted(idx, reverse=True))   # the way back
            n = len(r["points"])
            self.assertLess(min(idx), n * 0.1)
            self.assertGreater(max(idx), n * 0.85)
            for i, way in r["reverse"]:
                d = steps(way + [r["points"][i]])
                self.assertEqual(len(way), 3)
                self.assertLess(max(abs(v - 3.0) for v in d), 1e-3)
                # from the far side: opposite to the row's own direction
                self.assertGreater(
                    math.hypot(way[0][0] - r["points"][0][0],
                               way[0][1] - r["points"][0][1]),
                    math.hypot(r["points"][i][0] - r["points"][0][0],
                               r["points"][i][1] - r["points"][0][1]))
            self.inside(r, K1)
        self.assertEqual(self.rows(reverse=0)[0]["reverse"], [])

    def test_cartesian(self):
        a, b = self.rows("cartesian")
        self.assertEqual([a["label"], b["label"]], ["X", "Y"])
        self.assertEqual(len(set(y for _, y in a["points"])), 1)
        self.assertEqual(len(set(x for x, _ in b["points"])), 1)
        self.assertEqual([a["k"], b["k"]], [1.0, 1.0])
        self.assertAlmostEqual(a["belt"][5], a["points"][5][0], 3)
        self.assertAlmostEqual(b["belt"][5], b["points"][5][1], 3)

    def test_one_motor(self):
        self.assertEqual([r["motor"] for r in self.rows(motors="B")], ["B"])

    def test_kalico_limited_kinematics(self):
        self.assertEqual(self.rows("limited_corexy")[0]["label"], "X+Y")
        self.assertEqual(self.rows("limited_cartesian")[0]["label"], "X")

    def test_other_kinematics_refused(self):
        for kin in ("delta", "hybrid_corexy", "corexz", None):
            with self.assertRaisesRegex(ValueError, "kinematics"):
                self.rows(kin)

    def test_small_bed_refused_with_the_length_needed(self):
        with self.assertRaisesRegex(ValueError, r"too short.*150"):
            self.rows(area=(20.0, 100.0, 20.0, 100.0))
        # a 220 mm bed slinger is enough
        self.assertEqual(len(self.rows("cartesian",
                                       (30.0, 200.0, 25.0, 205.0))), 2)


if __name__ == "__main__":
    unittest.main()
