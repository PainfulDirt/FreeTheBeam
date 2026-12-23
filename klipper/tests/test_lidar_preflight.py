"""LIDAR_PREFLIGHT: the checks before a print, the status fields, _notify
(the optional notify_macro) and _trend_log. The service's trend_log is in
helper/tests/test_lidar_service.py. Ported from the development K1 Max's
tests (2026-12-21). Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_preflight.py'
"""
import logging
import unittest

from lidar_fixture import Recorder, command_error, make_lidar, \
    run_command


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


class _Macro:
    pass


def _driver(info=None, self_test=0, raises=None):
    """A _driver_msg replacement: get_module_info -> info, self_test ->
    {"self_test": self_test}."""
    info = info if info is not None else {"code": 0, "temperature": 41.0}

    def fn(msg, timeout=10.0):
        if raises is not None:
            raise raises
        c = msg.get("control")
        if c == "get_module_info":
            return dict(info)
        if c == "self_test":
            return {"self_test": self_test, "laser_ok": True,
                    "light_ok": True}
        return {}
    return Recorder(fn=fn)


class _PreflightCase(unittest.TestCase):

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.gcode = self.printer.lookup_object("gcode")
        self.toolhead = self.printer.lookup_object("toolhead")
        self.toolhead.homed_axes = ""
        self.toolhead.position = [150.0, 150.0, 10.0, 0.0]
        self.lidar._driver_msg = _driver()
        self.lidar._job_exposure = Recorder(result={
            "exposure": 2000, "points": 1500, "x_range": [-14.0, 14.0]})
        self.svc_reqs = []

        def svc(req, timeout=30.0):
            self.svc_reqs.append(req)
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)

    def _run(self, **params):
        run_command(self.printer, "LIDAR_PREFLIGHT", **params)
        return self.lidar.get_status(self.printer.reactor.monotonic())

    def _console(self):
        return [r for r in self.gcode.responses
                if r.startswith("LiDAR pre-flight")]

    def _notifies(self):
        return [s for s in self.gcode.scripts if s.startswith("_NOTIFY")]


class TestPreflight(_PreflightCase):

    def test_registered(self):
        self.assertIn("LIDAR_PREFLIGHT", self.gcode.commands)
        self.assertTrue(self.gcode.descs["LIDAR_PREFLIGHT"])

    def test_status_before_any_run(self):
        st = self.lidar.get_status(self.printer.reactor.monotonic())
        self.assertIsNone(st["preflight_ok"])
        self.assertEqual(st["preflight_reason"], "")
        self.assertIsNone(st["plate_clear"])
        self.assertFalse(self.lidar._preflight_blocked())

    def test_preflight_ok(self):
        self.lidar._driver_msg = _driver({"code": 0, "temperature": 41.0})
        st = self._run()
        self.assertIs(st["preflight_ok"], True)
        self.assertEqual(st["preflight_reason"], "")
        self.assertIs(self.lidar.preflight["ok"], True)
        self.assertEqual(self.lidar.preflight["temp"], 41.0)
        lines = self._console()
        self.assertEqual(len(lines), 1)
        self.assertTrue(lines[0].startswith("LiDAR pre-flight: OK"), lines)
        self.assertIn("module 41.0C", lines[0])
        # ping first, with a 3 s timeout
        self.assertEqual(self.svc_reqs[0], {"cmd": "ping"})
        self.assertEqual(self.lidar._svc.calls[0][0][1], 3.0)
        logs = [r for r in self.svc_reqs if r.get("cmd") == "trend_log"]
        self.assertEqual(len(logs), 1)
        self.assertEqual(logs[0]["kind"], "preflight")
        self.assertIs(logs[0]["rec"]["ok"], True)
        self.assertIn("trend_page", [r.get("cmd") for r in self.svc_reqs])
        # not homed: no move, no self test, no exposure
        self.assertEqual(self.gcode.scripts, [])
        self.assertEqual(self.lidar._job_exposure.calls, [])
        self.assertEqual(self._notifies(), [])

    def test_preflight_module_temp_key(self):
        # the driver's own key is "temp" (LIDAR_STATUS)
        self.lidar._driver_msg = _driver({"code": 0, "temp": 30.5})
        st = self._run()
        self.assertIs(st["preflight_ok"], True)
        self.assertEqual(self.lidar.preflight["temp"], 30.5)

    def test_preflight_service_down(self):
        for with_macro in (False, True):
            self.setUp()
            if with_macro:
                self.printer.add_object("gcode_macro _NOTIFY", _Macro())
            self.lidar._svc = Recorder(raises=command_error(
                "LiDAR: no answer from the lidar service at x (refused)"))
            st = self._run()
            self.assertIs(st["preflight_ok"], False)
            self.assertIn("service", st["preflight_reason"])
            line = self._console()[0]
            self.assertTrue(line.startswith("LiDAR pre-flight FAILED: "))
            self.assertTrue(line.endswith(
                " - the print's LiDAR steps are skipped, the mesh uses the"
                " probe"), line)
            notes = self._notifies()
            if with_macro:
                self.assertEqual(len(notes), 1)
                self.assertIn("LEVEL=warn", notes[0])
            else:
                self.assertEqual(notes, [])
            # the module is not asked once the service failed
            self.assertEqual(self.lidar._driver_msg.calls, [])

    def test_preflight_no_service_skips_ping(self):
        self.lidar.service = None
        st = self._run()
        self.assertIs(st["preflight_ok"], True)
        self.assertEqual(self.lidar._svc.calls, [])

    def test_preflight_module_too_hot(self):
        self.lidar._driver_msg = _driver({"code": 0, "temperature": 85.0})
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertIn("temperature", st["preflight_reason"])

    def test_preflight_module_too_cold(self):
        self.lidar._driver_msg = _driver({"code": 0, "temperature": 4.0})
        self.assertIs(self._run()["preflight_ok"], False)

    def test_preflight_module_error_code(self):
        self.lidar._driver_msg = _driver({"code": 3, "temperature": 40.0})
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertIn("module", st["preflight_reason"])

    def test_preflight_homed_ok(self):
        self.toolhead.homed_axes = "xyz"
        st = self._run()
        self.assertIs(st["preflight_ok"], True)
        self.assertAlmostEqual(self.lidar.preflight["coverage"],
                               1500 / 1520.0, places=3)
        self.assertIn("coverage 0.99", self._console()[0])
        scripts = "\n".join(self.gcode.scripts)
        self.assertIn("SAVE_GCODE_STATE NAME=_lidar_preflight", scripts)
        self.assertIn("RESTORE_GCODE_STATE NAME=_lidar_preflight", scripts)
        # the laser over the zero reference (153, 173.3) at scan_z: the
        # nozzle at X153+36 Y173.3+21.2
        self.assertIn("X189.000 Y194.500", scripts)
        self.assertIn("Z3.000", scripts)

    def test_preflight_homed_low_coverage(self):
        self.toolhead.homed_axes = "xyz"
        ko = self.printer.lookup_object("keep_out")
        order = []
        real = ko.check_segment

        def check_segment(p0, p1):
            order.append(("check", len(self.gcode.scripts)))
            return real(p0, p1)
        ko.check_segment = check_segment
        self.lidar._job_exposure = Recorder(result={
            "exposure": 8000, "points": 760, "x_range": [-14.0, 14.0]})
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertIn("coverage", st["preflight_reason"])
        self.assertTrue(order)
        # checked before any G-code moved the toolhead
        self.assertEqual(order[0][1], 0)
        self.assertTrue(any("G0" in s for s in self.gcode.scripts))
        self.assertEqual(tuple(round(v, 3) for v in ko.calls[0][1]),
                         (189.0, 194.5))

    def test_preflight_homed_without_zero_reference(self):
        # no zero_reference_position: the centre of the laser's area
        self.toolhead.homed_axes = "xyz"
        self.printer.lookup_object("bed_mesh").bmc.zero_ref_pos = None
        st = self._run()
        self.assertIs(st["preflight_ok"], True)
        x0, x1, y0, y1 = self.lidar._laser_area(self.lidar.scan_z)
        ko = self.printer.lookup_object("keep_out")
        nx = (x0 + x1) / 2.0 - self.lidar._xo(self.lidar.scan_z)
        ny = (y0 + y1) / 2.0 - self.lidar._yo(self.lidar.scan_z)
        self.assertEqual(tuple(round(v, 3) for v in ko.calls[0][1]),
                         (round(nx, 3), round(ny, 3)))
        self.assertIn("X%.3f Y%.3f" % (nx, ny), "\n".join(self.gcode.scripts))

    def test_preflight_self_test_failed(self):
        self.toolhead.homed_axes = "xyz"
        self.lidar._driver_msg = _driver(self_test=2)
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertIn("self test", st["preflight_reason"])
        self.assertEqual(self.lidar._job_exposure.calls, [])

    def test_preflight_keep_out_refusal_skips_move(self):
        self.toolhead.homed_axes = "xyz"
        self.printer.lookup_object("keep_out").fail = "zone clip"
        st = self._run()
        # a refused move is skipped, not a LiDAR fault
        self.assertIs(st["preflight_ok"], True)
        self.assertFalse(any("G0" in s for s in self.gcode.scripts))
        self.assertEqual(self.lidar._job_exposure.calls, [])
        self.assertIsNone(self.lidar.preflight["coverage"])

    def test_preflight_never_raises(self):
        self.lidar._driver_msg = _driver(raises=ZeroDivisionError("boom"))
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertTrue(st["preflight_reason"].startswith("error:"),
                        st["preflight_reason"])

    def test_preflight_never_raises_restores_state(self):
        self.toolhead.homed_axes = "xyz"
        self.lidar._driver_msg = _driver()
        self.lidar._job_exposure = Recorder(raises=ZeroDivisionError("x"))
        st = self._run()
        self.assertIs(st["preflight_ok"], False)
        self.assertIn("RESTORE_GCODE_STATE NAME=_lidar_preflight",
                      self.gcode.scripts[-1])

    def test_preflight_stores_job_ctx(self):
        self._run(FIRST_LAYER_HEIGHT="0.25", PLATE="Textured PEI Plate",
                  FILAMENT_NAME="PLA @K1", FILAMENT_TYPE="PLA",
                  NOZZLE="0.4", EXTRUDER_TEMP="220")
        ctx = self.lidar.job_ctx
        self.assertEqual(ctx, {"height": 0.25, "filament_name": "PLA @K1",
                               "filament_type": "PLA",
                               "plate": "Textured PEI Plate",
                               "nozzle": 0.4})
        self.assertEqual(self.lidar._job_plate(), "Textured PEI Plate")

    def test_preflight_bad_params_ignored(self):
        st = self._run(FIRST_LAYER_HEIGHT="abc", NOZZLE="")
        self.assertIs(st["preflight_ok"], True)
        self.assertIsNone(self.lidar.job_ctx["height"])
        self.assertIsNone(self.lidar.job_ctx["nozzle"])

    def test_job_plate_fallbacks(self):
        self.assertEqual(self.lidar._job_plate(), "unknown")
        self.printer.lookup_object("save_variables").allVariables[
            "lidar_plate"] = "black_pei"
        self.assertEqual(self.lidar._job_plate(), "black_pei")
        self._run(PLATE="Cool Plate")
        self.assertEqual(self.lidar._job_plate(), "Cool Plate")
        self._run()
        self.assertEqual(self.lidar._job_plate(), "black_pei")

    def test_preflight_stale_false_ignored(self):
        now = self.printer.reactor.monotonic()
        self.lidar.preflight = {"ok": False, "reason": "service: down",
                                "time": now - 4 * 3600, "temp": None,
                                "coverage": None}
        self.assertFalse(self.lidar._preflight_blocked())
        st = self.lidar.get_status(now)
        self.assertIsNone(st["preflight_ok"])
        self.lidar.preflight["time"] = now - 60
        self.assertTrue(self.lidar._preflight_blocked())
        st = self.lidar.get_status(now)
        self.assertIs(st["preflight_ok"], False)
        self.assertEqual(st["preflight_reason"], "service: down")

    def test_ok_never_blocks(self):
        now = self.printer.reactor.monotonic()
        self.lidar.preflight = {"ok": True, "reason": "", "time": now,
                                "temp": 40.0, "coverage": 1.0}
        self.assertFalse(self.lidar._preflight_blocked())


class TestNotify(_PreflightCase):

    def test_notify_without_macro_does_nothing(self):
        self.lidar._notify("hello", "warn")
        self.assertEqual(self.gcode.scripts, [])

    def test_notify_with_macro(self):
        self.printer.add_object("gcode_macro _NOTIFY", _Macro())
        self.lidar._notify('a "quoted"\nmsg', "error")
        self.assertEqual(self.gcode.scripts,
                         ["_NOTIFY MSG=\"a 'quoted' msg\" LEVEL=error"])

    def test_notify_macro_option(self):
        # [lidar] notify_macro: another macro name, or empty = off
        self.lidar.notify_macro = "MY_PHONE"
        self.printer.add_object("gcode_macro _NOTIFY", _Macro())
        self.lidar._notify("x", "warn")
        self.assertEqual(self.gcode.scripts, [])
        self.printer.add_object("gcode_macro MY_PHONE", _Macro())
        self.lidar._notify("x", "warn")
        self.assertEqual(self.gcode.scripts, ['MY_PHONE MSG="x" LEVEL=warn'])
        self.lidar.notify_macro = ""
        self.lidar._notify("y")
        self.assertEqual(len(self.gcode.scripts), 1)

    def test_notify_macro_from_config(self):
        lidar, _ = make_lidar(options={"notify_macro": "MY_PHONE"})
        self.assertEqual(lidar.notify_macro, "MY_PHONE")
        lidar, _ = make_lidar(options={"notify_macro": ""})
        self.assertEqual(lidar.notify_macro, "")
        self.assertEqual(self.lidar.notify_macro, "_NOTIFY")

    def test_notify_strips_comment_chars(self):
        # an older G-code parser cuts the line at ; # or * (the LEVEL=
        # after it would be lost); a trailing backslash would escape the
        # closing quote
        self.printer.add_object("gcode_macro _NOTIFY", _Macro())
        self.lidar._notify("a; b #2 c*d e\\", "warn")
        self.assertEqual(self.gcode.scripts,
                         ['_NOTIFY MSG="a, b 2 c d e/" LEVEL=warn'])

    def test_notify_never_raises(self):
        self.printer.add_object("gcode_macro _NOTIFY", _Macro())
        self.gcode.run_script_from_command = Recorder(
            raises=command_error("macro failed"))
        self.lidar._notify("x")          # no exception

    def test_trend_log_never_raises(self):
        self.lidar._svc = Recorder(raises=ValueError("x"))
        self.lidar._trend_log("soak", {"a": 1})
        self.lidar.service = None
        self.lidar._trend_log("soak", {"a": 1})


if __name__ == "__main__":
    unittest.main()
