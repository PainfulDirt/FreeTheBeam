"""What the module firmware told us (REA/Ghidra, 2026-12-23), in the plugin:

- frame time stamps: lidar-direct.py also sends "t0", when a reply's first
  bytes arrived; LIDAR_TIMING measures from it when the driver has it and
  saves a fifth element "t0", and the scans then count from the same stamp
  (old saved values keep counting from "t");
- over temperature: open_flow answers over_temp at >= 75 C (the module
  streams anyway): a console line at most every OVER_TEMP_EVERY s;
  LIDAR_PREFLIGHT's upper limit is the module's own (over_temp_c);
- module watch: serial number + calibration (module_fingerprint) against
  the one the offsets were measured with (lidar_module).

Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_module_watch.py'
"""
import json
import logging
import unittest

from lidar_fixture import Recorder, make_lidar, run_command

import lidar


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


CAL = {"plane": [0.0531, -1.0066, -1.0, 24.5806],
       "intrinsics": [1343.79, 1345.59, 800.47, 589.72, -0.1139, 0.3722,
                      -0.4233, -0.00053, -0.00002]}
SN = "434E31353834333038304200"


def _reply(t=None, t0=None, n=3):
    head = '{"control": "get_point_cloud", "result": {"code": 0,'
    if t is not None:
        head += ' "t": %.6f,' % (t,)
    if t0 is not None:
        head += ' "t0": %.6f,' % (t0,)
    pc = ",".join("[%d,0,25600]" % (i * 100,) for i in range(n))
    return (head + ' "point_cloud": [' + pc + ']}}').encode()


class FrameTime(unittest.TestCase):

    def setUp(self):
        self.lidar, self.printer = make_lidar()

    def test_t_and_t0(self):
        raw = _reply(t=12345.25, t0=12345.18)
        self.assertEqual(self.lidar._frame_time(raw, 1.0), 12345.25)
        self.assertEqual(self.lidar._frame_time(raw, 1.0, "t"), 12345.25)
        self.assertEqual(self.lidar._frame_time(raw, 1.0, "t0"), 12345.18)

    def test_t0_missing_falls_back(self):
        raw = _reply(t=500.5)
        self.assertEqual(self.lidar._frame_time(raw, 1.0, "t0"), 500.5)
        self.assertEqual(self.lidar._frame_time(_reply(), 7.0, "t0"), 7.0)

    def test_large_clock_values_found(self):
        raw = _reply(t=1234567.123456, t0=1234567.012345)
        self.assertEqual(self.lidar._frame_time(raw, 1.0, "t0"),
                         1234567.012345)

    def test_the_driver_format(self):
        # the reply lidar-direct.py builds
        import importlib.util
        import os
        path = os.path.join(os.path.dirname(__file__), "..", "..", "driver",
                            "lidar-direct.py")
        spec = importlib.util.spec_from_file_location("lidar_direct", path)
        mod = importlib.util.module_from_spec(spec)
        import sys
        sys.path.insert(0, os.path.dirname(path))
        try:
            spec.loader.exec_module(mod)
        finally:
            sys.path.remove(os.path.dirname(path))
        raw = mod.cloud_json(b"\x00" * 60, 1000.5, 1000.25).encode()
        self.assertEqual(self.lidar._frame_time(raw, 0.0, "t0"), 1000.25)
        self.assertEqual(self.lidar._frame_time(raw, 0.0), 1000.5)
        json.loads(raw)


class TimingRef(unittest.TestCase):

    def ref(self, t):
        L, _ = make_lidar(saved={"lidar_timing": {"direct": {"0": t}}})
        return L._timing_ref(0), L._timing(0)

    def test_t0_entry(self):
        ref, timing = self.ref([0.2, 0.12, 0.10, 0.14, "t0"])
        self.assertEqual(ref, "t0")
        self.assertEqual(timing, (0.2, 0.10, 0.14, "LIDAR_TIMING"))

    def test_old_entry(self):
        self.assertEqual(self.ref([0.2, 0.18, 0.16, 0.2])[0], "t")

    def test_invalid_entry_is_config_and_t(self):
        ref, timing = self.ref([0.2, 0.12, 0.14, 0.10, "t0"])
        self.assertEqual((ref, timing[3]), ("t", "config"))

    def test_nothing_saved(self):
        L, _ = make_lidar()
        self.assertEqual(L._timing_ref(0), "t")


class TimingRun(unittest.TestCase):

    def run_it(self, raw):
        L, printer = make_lidar()
        L._call_raw = Recorder(result=(raw, 0.0))
        pts = [3.0, 4.0, 5.0, 6.0]
        L._timing_frames = Recorder(result=[
            (pt, 25600 + 100.0 * (pt - 0.2)) for pt in pts])
        toolhead = printer.lookup_object("toolhead")

        class Trapq:
            pass
        L._last_time_at = lambda trapq, z, pt: pt - 0.2
        p, lats, ref = L._timing_run(toolhead, object(), Trapq(), 3.0, 1.5,
                                     5.0, 1)
        return ref, L._timing_frames.calls[0][0][3]

    def test_measures_from_t0_when_the_driver_sends_it(self):
        self.assertEqual(self.run_it(_reply(t=1.0, t0=0.9)), ("t0", "t0"))

    def test_old_driver(self):
        self.assertEqual(self.run_it(_reply(t=1.0)), ("t", "t"))


class Fingerprint(unittest.TestCase):

    def test_stable_and_sensitive(self):
        a = lidar.module_fingerprint({"sn": SN, "cal": CAL})
        self.assertTrue(a.startswith(SN + "/"))
        self.assertEqual(a, lidar.module_fingerprint(
            {"sn": SN, "cal": dict(reversed(list(CAL.items())))}))
        cal2 = dict(CAL, plane=[0.0531, -1.0066, -1.0, 24.5900])
        self.assertNotEqual(a, lidar.module_fingerprint({"sn": SN,
                                                         "cal": cal2}))

    def test_missing(self):
        for info in (None, {}, {"sn": SN}, {"cal": CAL},
                     {"sn": "", "cal": CAL}, {"sn": SN, "cal": {}}):
            self.assertIsNone(lidar.module_fingerprint(info))


class ModuleCheck(unittest.TestCase):

    def lid(self, saved=None):
        L, printer = make_lidar(saved=saved)
        return L, printer.lookup_object("gcode")

    def test_first_module_is_saved(self):
        L, g = self.lid()
        self.assertIsNone(L._module_check({"sn": SN, "cal": CAL}))
        fp = lidar.module_fingerprint({"sn": SN, "cal": CAL})
        self.assertIn('SAVE_VARIABLE VARIABLE=lidar_module VALUE="%r"'
                      % (fp,), g.scripts)

    def test_same_module(self):
        fp = lidar.module_fingerprint({"sn": SN, "cal": CAL})
        L, g = self.lid({"lidar_module": fp})
        self.assertIsNone(L._module_check({"sn": SN, "cal": CAL}))
        self.assertFalse(g.scripts)

    def test_other_module(self):
        fp = lidar.module_fingerprint({"sn": "AA" * 12, "cal": CAL})
        L, g = self.lid({"lidar_module": fp})
        w = L._module_check({"sn": SN, "cal": CAL})
        self.assertIn("another LiDAR module", w)
        self.assertIn("LIDAR_OFFSET_CALIBRATE", w)
        self.assertFalse(g.scripts)     # not saved over: the warning stays

    def test_recalibrated(self):
        cal2 = dict(CAL, plane=[0.05, -1.0, -1.0, 24.0])
        fp = lidar.module_fingerprint({"sn": SN, "cal": cal2})
        L, _ = self.lid({"lidar_module": fp})
        self.assertIn("calibration has changed",
                      L._module_check({"sn": SN, "cal": CAL}))

    def test_without_cal_nothing(self):
        L, g = self.lid()
        self.assertIsNone(L._module_check({"sn": SN}))
        self.assertFalse(g.scripts)


class OverTemp(unittest.TestCase):

    def test_warn_once_per_interval(self):
        L, printer = make_lidar()
        g = printer.lookup_object("gcode")
        L._over_temp_warn({"code": 0})
        L._over_temp_warn({"code": 0, "over_temp": True, "temp": 76.5})
        L._over_temp_warn({"code": 0, "over_temp": True, "temp": 76.6})
        said = [r for r in g.responses if "75 C" in r]
        self.assertEqual(len(said), 1, g.responses)
        self.assertIn("76.5", said[0])
        printer.reactor.now = printer.reactor.monotonic() + \
            L.OVER_TEMP_EVERY + 1
        L._over_temp_warn({"code": 0, "over_temp": True, "temp": 77.0})
        self.assertEqual(len([r for r in g.responses if "75 C" in r]), 2)

    def test_laser_on_passes_the_reply(self):
        L, printer = make_lidar()
        seen = []
        L._over_temp_warn = seen.append

        def call(msg, timeout=10.0):
            if msg["control"] == "open_flow":
                return {"result": {"code": 0, "over_temp": True,
                                   "temp": 76.0}}
            return {"result": {"code": 0}}
        L._call = call
        lidar.Lidar._laser(L, True)     # the fixture stubs _laser
        self.assertEqual(seen, [{"code": 0, "over_temp": True,
                                 "temp": 76.0}])


class Preflight(unittest.TestCase):

    def setUp(self):
        self.info = {"code": 0, "temp": 41.0}
        self.lidar, self.printer = make_lidar()
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.lookup_object("toolhead").homed_axes = ""

        def drv(msg, timeout=10.0):
            if msg.get("control") == "get_module_info":
                return dict(self.info)
            return {}
        self.lidar._driver_msg = Recorder(fn=drv)
        self.lidar._svc = Recorder(result={"ok": True})

    def status(self):
        run_command(self.printer, "LIDAR_PREFLIGHT")
        return self.lidar.get_status(self.printer.reactor.monotonic())

    def test_module_limit(self):
        self.info.update(temp=77.0, over_temp_c=75.0)
        st = self.status()
        self.assertFalse(st["preflight_ok"])
        self.assertIn("outside 5-75C", st["preflight_reason"])

    def test_old_driver_keeps_80(self):
        self.info.update(temp=77.0)
        self.assertTrue(self.status()["preflight_ok"])

    def test_changed_module_warns_but_passes(self):
        other = lidar.module_fingerprint({"sn": "AA" * 12, "cal": CAL})
        self.printer.lookup_object("save_variables").allVariables[
            "lidar_module"] = other
        self.info.update(sn=SN, cal=CAL)
        self.lidar._notify = Recorder()
        st = self.status()
        self.assertTrue(st["preflight_ok"])
        self.assertTrue(any("another LiDAR module" in r
                            for r in self.gcode.responses), self.gcode.responses)
        self.assertTrue(any("LIDAR_OFFSET_CALIBRATE" in c[0][0]
                            for c in self.lidar._notify.calls))


class Status(unittest.TestCase):

    def test_state_and_temperature_lines(self):
        L, printer = make_lidar()
        g = printer.lookup_object("gcode")
        info = {"code": 0, "version": "1.0.18", "sn": SN, "temp": 72.5,
                "stream_mode": 0, "status": 0, "laser_on": True,
                "light_on": False, "over_temp_c": 75.0, "cal": CAL}

        def drv(msg, timeout=10.0):
            if msg.get("control") == "get_module_info":
                return dict(info)
            return {"code": 0}
        L._driver_msg = Recorder(fn=drv)
        run_command(printer, "LIDAR_STATUS")
        text = "\n".join(g.responses)
        self.assertIn("laser on, fill light off", text)
        self.assertIn("near its own 75 C limit", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
