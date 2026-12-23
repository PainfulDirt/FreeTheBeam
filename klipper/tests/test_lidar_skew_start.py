"""Moves that start where the toolhead is, with a skew correction active:
the toolhead (trapq) has the skew-corrected position, _check_reach wants
the G-code one (it applies the skew itself). Found on the K1 Max
(2026-12-23): after a mesh that ended at the back right the pre-flight's
move was refused as "X306.2 Y286.4 (X307.2 ... with the skew correction),
outside its travel" although the toolhead stood at X306.2 inside its
X306.5 travel (G-code X305.2)."""
import logging
import unittest

from lidar_fixture import Recorder, make_lidar, run_command
from test_lidar_preflight import _driver


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


class Skew:
    """Like Klipper's skew_correction: X shifts with Y (~1 mm at the back)."""
    K = 1.0 / 286.38

    def calc_skew(self, p):
        return [p[0] + p[1] * self.K] + list(p[1:])

    def calc_unskew(self, p):
        return [p[0] - p[1] * self.K] + list(p[1:])


class SkewedStart(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.printer.add_object("skew_correction", Skew())
        self.gcode = self.printer.lookup_object("gcode")
        self.toolhead = self.printer.lookup_object("toolhead")
        self.toolhead.homed_axes = "xyz"
        # trapq position at the back right, inside X306.5 (G-code X305.2)
        self.toolhead.position = [306.2, 286.38, 3.0, 0.0]
        self.lidar._driver_msg = _driver()
        self.lidar._job_exposure = Recorder(result={
            "exposure": 2000, "points": 1500, "x_range": [-14.0, 14.0]})
        self.lidar._svc = Recorder(result={"ok": True})

    def test_gcode_position_unskews(self):
        p = self.lidar._gcode_position()
        self.assertAlmostEqual(p[0], 305.2, places=3)
        self.assertAlmostEqual(p[1], 286.38, places=3)

    def test_preflight_moves_from_the_back_right(self):
        run_command(self.printer, "LIDAR_PREFLIGHT")
        self.assertNotIn("skipped", self.lidar.preflight)
        self.assertIn("X189.000 Y194.500", "\n".join(self.gcode.scripts))
        self.assertIsNotNone(self.lidar.preflight["coverage"])

    def test_soak_route_from_the_back_right(self):
        class G:
            error = self.printer.command_error

            def respond_info(self, msg):
                pass
        route = self.lidar._soak_route(G(), [(153.0, 173.3), (20.0, 20.0)],
                                       3.0)
        self.assertEqual(route[0], (153.0, 173.3))


if __name__ == "__main__":
    unittest.main()
