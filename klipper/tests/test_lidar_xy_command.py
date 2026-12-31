"""LIDAR_XY_CHECK in klipper/lidar.py: what is refused, the moves and the
requests, the report. Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_xy_command.py'
"""
import re
import unittest

import lidar_fixture as fx


class FakeConfigfile:
    def __init__(self, kin="corexy"):
        self.settings = {"printer": {"kinematics": kin},
                         "stepper_x": {"rotation_distance": 40.0},
                         "stepper_y": {"rotation_distance": 40.0}}

    def get_status(self, eventtime):
        return {"settings": self.settings}


class TestXyCheck(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = fx.make_lidar({"mesh_min": "5, 5",
                                                  "mesh_max": "270, 265"})
        self.printer.objects["configfile"] = FakeConfigfile()
        self.printer.lookup_object("bed_mesh").mesh = object()
        self.printer.lookup_object("toolhead").homed_axes = "xyz"
        self.gcode = self.printer.lookup_object("gcode")
        self.scripts = []
        self.gcode.run_script_from_command = self.scripts.append
        self.requests = []
        self.fail = {}                  # request number -> error
        self.lidar._svc = self.svc

    def svc(self, req, timeout=30.0):
        self.requests.append(req)
        e = self.fail.get(len(self.requests))
        if e:
            raise fx.command_error(e)
        if req["cmd"] == "xy_exposure":
            return {"ok": True, "exposure": 4000, "q": 0.5, "tiles": 20}
        if req["cmd"] == "xy_finish":
            return {"ok": True, "lines": ["XY check motor A: fine"],
                    "results": [{"motor": "A", "ok": True}],
                    "html": "/data/xy.html"}
        return {"ok": True}

    def run_it(self, **kw):
        return fx.run_command(self.printer, "LIDAR_XY_CHECK", **kw)

    def refused(self, text, **kw):
        with self.assertRaises(fx.command_error) as cm:
            self.run_it(**kw)
        self.assertIn(text, str(cm.exception))
        self.assertEqual((self.requests, self.scripts), ([], []))

    def moves(self):
        out = []
        for m in re.finditer(r"G1 X(\S+) Y(\S+) F(\d+)",
                             "\n".join(self.scripts)):
            out.append((float(m.group(1)), float(m.group(2)),
                        int(m.group(3))))
        return out

    def test_refused_while_printing(self):
        for s in ("printing", "paused"):
            self.printer.lookup_object("print_stats").state = s
            self.refused("print is running")

    def test_refused_without_the_helper_or_the_camera(self):
        self.lidar.camera = False
        self.refused("needs the camera")
        self.lidar.camera = True
        self.lidar.service_local = True
        self.refused("helper on another machine")
        self.lidar.service_local, self.lidar.service = False, ""
        self.refused("helper on another machine")

    def test_a_small_bed_slinger(self):
        """235 x 235 mm, cartesian, the LiDAR behind and right of the
        nozzle, no mesh_min/mesh_max: the picture stays on the bed."""
        lidar, printer = fx.make_lidar({"x_offset": "30", "y_offset": "25"})
        th = printer.lookup_object("toolhead")
        th.axis_minimum[:2], th.axis_maximum[:2] = [-10.0, -5.0], [235, 235]
        x0, x1, y0, y1 = lidar._xy_area(lidar.scan_z)
        xo, yo = lidar._xo(lidar.scan_z), lidar._yo(lidar.scan_z)
        self.assertAlmostEqual(x0 + xo, max(16.0, 20.5), 1)
        self.assertLessEqual(x1 + xo, 235 - 16)
        self.assertGreaterEqual(y0 + yo, 15)
        self.assertLessEqual(y1 + yo, 235 - 15)
        self.assertGreater(min(x1 - x0, y1 - y0), 150)

    def test_refused_without_mesh_or_homing(self):
        self.printer.lookup_object("bed_mesh").mesh = None
        self.refused("needs a bed mesh")
        self.printer.lookup_object("bed_mesh").mesh = object()
        self.printer.lookup_object("toolhead").homed_axes = "xy"
        self.refused("home first")

    def test_refused_parameters_kinematics_and_zones(self):
        self.refused("MOTOR=A, B or BOTH", MOTOR="C")
        self.refused("maximum", STEP=9)
        self.printer.lookup_object("keep_out").fail = "zone1"
        self.refused("zone1")
        self.printer.lookup_object("keep_out").fail = None
        self.printer.objects["configfile"] = FakeConfigfile("delta")
        self.refused("delta kinematics")

    def test_one_motor_turns_and_the_picture_stays_on_the_plate(self):
        self.run_it(MOTOR="A", REVERSE=3)
        mv = self.moves()
        d = [x - y for x, y, _ in mv]
        self.assertLess(max(d) - min(d), 0.003)         # only A turns
        self.assertGreater(len(mv), 110)
        # nozzle -> the camera's centre: 36.4 left, 24.4 in front of it
        for x, y, _ in mv:
            self.assertGreaterEqual(x - 36.4 - 15.5, 0.0)
            self.assertGreaterEqual(y - 24.4 - 11.5, 0.0)
            self.assertLessEqual(x, 306.5)
            self.assertLessEqual(y, 285.0)

    def test_requests_in_order(self):
        self.run_it(MOTOR="A", REVERSE=3)
        cmds = [r["cmd"] for r in self.requests]
        self.assertEqual(cmds[0], "xy_begin")
        self.assertEqual(cmds[-1], "xy_finish")
        self.assertEqual(cmds.index("xy_exposure"), 7)     # 2 spots x 3
        kinds = [r["kind"] for r in self.requests if r["cmd"] == "xy_photo"]
        self.assertEqual(kinds[:6], ["test"] * 6)
        n = len(self.requests[0]["rows"][0]["belt"])
        self.assertEqual(kinds[6:], ["fwd"] * n + ["rev"] * 3)
        row = self.requests[0]["rows"][0]
        self.assertEqual((row["motor"], row["stepper"], row["period"],
                          row["step"]), ("A", "stepper_x", 40.0, 3.0))
        self.assertTrue(self.requests[0]["diagonal"])
        self.assertTrue(re.match(r"xy_\d{8}-\d{6}$", self.requests[0]["job"]))
        photos = [r for r in self.requests if r["cmd"] == "xy_photo"]
        self.assertEqual({r["exposure"] for r in photos[6:]}, {4000})
        self.assertEqual(len({r["name"] for r in photos}), len(photos))
        self.assertEqual({(r["laser"], r["light"]) for r in photos}, {(0, 1)})

    def test_the_way_back_arrives_from_the_other_side(self):
        self.run_it(MOTOR="A", REVERSE=1)
        x = [m[0] for m in self.moves()]
        self.assertGreater(x[-4], x[-3])
        self.assertGreater(x[-3], x[-2])
        self.assertGreater(x[-2], x[-1])

    def test_both_motors_test_the_exposure_once(self):
        self.run_it(REVERSE=0)
        photos = [r for r in self.requests if r["cmd"] == "xy_photo"]
        self.assertEqual(sum(r["kind"] == "test" for r in photos), 6)
        self.assertEqual({r["row"] for r in photos}, {0, 1})
        self.assertEqual([r["motor"] for r in self.requests[0]["rows"]],
                         ["A", "B"])

    def test_height(self):
        """Z10 for the way to a row, scan height for the photos, Z20 at the
        end."""
        self.run_it(REVERSE=0)
        z = re.findall(r"Z(\S+)", "\n".join(self.scripts))
        self.assertEqual([float(v) for v in z], [10, 3, 10, 3, 20])

    def test_a_lost_photo_is_taken_again(self):
        self.fail[12] = "photo failed (code 5)"
        self.run_it(MOTOR="A", REVERSE=0)
        self.assertEqual(self.requests[11]["name"], self.requests[12]["name"])
        self.assertEqual(self.requests[-1]["cmd"], "xy_finish")

    def test_two_lost_photos_end_the_run_high(self):
        self.fail[12] = self.fail[13] = "photo failed (code 5)"
        with self.assertRaises(fx.command_error):
            self.run_it(MOTOR="A", REVERSE=0)
        self.assertEqual(self.scripts[-1], "G90\nG1 Z20 F600")
        self.assertNotIn("xy_finish", [r["cmd"] for r in self.requests])

    def test_report(self):
        self.run_it(MOTOR="A", REVERSE=0, KEEP=1)
        self.assertTrue(self.requests[0]["job"].startswith("xykeep_"))
        said = "\n".join(str(r) for r in self.gcode.responses)
        self.assertIn("LiDAR XY check motor A: fine", said)
        self.assertIn("/data/xy.html", said)
        res = self.lidar.last_result
        self.assertEqual((res["cmd"], res["exposure"]),
                         ("LIDAR_XY_CHECK", 4000))


if __name__ == "__main__":
    unittest.main()
