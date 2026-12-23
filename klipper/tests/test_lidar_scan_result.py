"""LIDAR_SCAN sets lidar.last_result (name, place, rows, the line-centre
height, the module temperature) and lidar's status has module_temp: hooks
for macros that log the LiDAR. Ported from the development K1 Max's tests
(2026-12-21). Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_scan_result.py'
"""
import logging
import math
import unittest

from lidar_fixture import Recorder, make_lidar, run_command


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


def _status(lidar, printer):
    return lidar.get_status(printer.reactor.monotonic())


class TestScanLastResult(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.reqs = []

        def svc(req, timeout=30.0):
            self.reqs.append(req)
            if req.get("cmd") == "heights":
                return {"ok": True, "ys": [99.0, 100.0, 101.0],
                        "h": [-22.61, -22.6, None]}
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)
        self.lidar._scan_dwell = Recorder(result=(3, 1.5, 0))
        self.temps = [31.5]
        self.lidar._module_temp = lambda: self.temps[0]

    def test_scan_sets_last_result(self):
        run_command(self.printer, "LIDAR_SCAN", NAME="drift_1", X=150,
                    Y0=99, Y1=101)
        r = _status(self.lidar, self.printer)["last_result"]
        self.assertEqual(r["cmd"], "LIDAR_SCAN")
        self.assertEqual(r["name"], "drift_1")
        self.assertEqual(r["rows"], 3)
        self.assertEqual((r["x"], r["y0"], r["y1"]), (150.0, 99.0, 101.0))
        self.assertEqual(r["scan_z"], self.lidar.scan_z)
        # the line-centre height: the median of the rows seen (service)
        self.assertAlmostEqual(r["z"], -22.605, places=6)
        self.assertEqual(r["module_temp"], 31.5)
        self.assertIn({"cmd": "heights", "scan": "drift_1"}, self.reqs)

    def test_scan_heights_failure_keeps_scan(self):
        def svc(req, timeout=30.0):
            if req.get("cmd") == "heights":
                raise self.printer.command_error("service gone")
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)
        self.temps[0] = None
        run_command(self.printer, "LIDAR_SCAN", NAME="s1", X=150, Y0=99,
                    Y1=101)
        r = _status(self.lidar, self.printer)["last_result"]
        self.assertEqual(r["name"], "s1")
        self.assertIsNone(r["z"])
        self.assertIsNone(r["module_temp"])
        gcode = self.printer.lookup_object("gcode")
        self.assertTrue(any(m.startswith("LiDAR scan s1: 3 rows")
                            for m in gcode.responses), gcode.responses)

    def test_scan_nothing_seen_z_none(self):
        def svc(req, timeout=30.0):
            if req.get("cmd") == "heights":
                return {"ok": True, "ys": [1.0], "h": [None]}
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)
        run_command(self.printer, "LIDAR_SCAN", NAME="s2", X=150, Y0=99,
                    Y1=101)
        self.assertIsNone(
            _status(self.lidar, self.printer)["last_result"]["z"])

    def test_scan_local_rows(self):
        # no service: the heights come from the plugin's own rows
        lidar, printer = make_lidar(options={"service": ""})
        lidar.service = None
        mod = lidar.module
        lo = int(round((-1.0 - mod.BIN_MIN) / mod.BIN))
        rows = []
        for d in (22.5, 22.7):
            row = [float("nan")] * mod.NBINS
            for b in range(lo, lo + 40):
                row[b] = d
            rows.append(row)

        def scan(name, x, y0, y1, step, z, captures):
            lidar.scans[name] = {"x": x, "z": z, "ys": [y0, y1],
                                 "rows": rows}
            return 2, 0.5
        lidar._scan = Recorder(fn=scan)
        lidar._module_temp = lambda: None
        run_command(printer, "LIDAR_SCAN", NAME="loc", X=150, Y0=99, Y1=101,
                    MODE="stop")
        r = lidar.get_status(printer.reactor.monotonic())["last_result"]
        self.assertAlmostEqual(r["z"], -22.6, places=5)
        self.assertEqual(r["rows"], 2)

    def test_failed_scan_raises_and_keeps_old_result(self):
        self.lidar.last_result = {"cmd": "OLD"}
        self.lidar._scan_dwell = Recorder(
            raises=self.printer.command_error("scan failed"))
        with self.assertRaises(self.printer.command_error):
            run_command(self.printer, "LIDAR_SCAN", NAME="s3", X=150, Y0=99,
                        Y1=101)
        self.assertEqual(self.lidar.last_result, {"cmd": "OLD"})


class TestModuleTempStatus(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        cls = type(self.lidar)
        # the real _module_temp (the fixture replaces it)
        self.read = lambda: cls._module_temp(self.lidar)

    def test_none_before_any_reading(self):
        self.assertIsNone(_status(self.lidar, self.printer)["module_temp"])

    def test_reading_shows_in_status(self):
        self.lidar._driver_msg = Recorder(result={"code": 0, "temp": 38.25})
        self.assertEqual(self.read(), 38.25)
        self.assertEqual(_status(self.lidar, self.printer)["module_temp"],
                         38.25)

    def test_failed_reading_is_unknown(self):
        self.lidar._driver_msg = Recorder(result={"code": 0, "temp": 38.0})
        self.read()
        self.lidar._driver_msg = Recorder(raises=OSError("gone"))
        self.assertIsNone(self.read())
        self.assertIsNone(_status(self.lidar, self.printer)["module_temp"])
        self.lidar._driver_msg = Recorder(result={"code": 5})
        self.assertIsNone(self.read())
        self.assertIsNone(_status(self.lidar, self.printer)["module_temp"])

    def test_non_number_is_unknown(self):
        self.lidar._driver_msg = Recorder(result={"code": 0, "temp": "hot"})
        self.assertIsNone(self.read())
        self.lidar._driver_msg = Recorder(result={"code": 0,
                                                  "temp": float("nan")})
        self.assertIsNone(self.read())
        self.lidar._driver_msg = Recorder(result={"code": 0, "temp": True})
        self.assertIsNone(self.read())
        self.assertIsNone(_status(self.lidar, self.printer)["module_temp"])

    def test_preflight_reading_shows_in_status(self):
        def drv(msg, timeout=10.0):
            if msg.get("control") == "get_module_info":
                return {"code": 0, "temperature": 41.0}
            return {}
        self.lidar._driver_msg = Recorder(fn=drv)
        self.lidar._svc = Recorder(result={"ok": True})
        self.printer.lookup_object("toolhead").homed_axes = ""
        run_command(self.printer, "LIDAR_PREFLIGHT")
        st = _status(self.lidar, self.printer)
        self.assertIs(st["preflight_ok"], True)
        self.assertEqual(st["module_temp"], 41.0)

    def test_status_is_json_number_or_none(self):
        v = _status(self.lidar, self.printer)["module_temp"]
        self.assertTrue(v is None or (isinstance(v, float)
                                      and math.isfinite(v)))


if __name__ == "__main__":
    unittest.main()
