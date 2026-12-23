"""LiDAR plugin robustness (W3): checked service replies (L1), the laser off
after a failed scan end (L2). Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_robust.py'
"""
import json
import logging
import os
import socket
import unittest

from lidar_fixture import (Recorder, command_error, gcmd, make_lidar,
                           run_command)

import lidar_checks


def setUpModule():
    # the plugin logs the errors it catches (logging.exception): expected
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


def _mesh_reply(nx=4, ny=4, **extra):
    res = {"ok": True, "matrix": [[0.0] * nx for _ in range(ny)],
           "range": 0.1, "spread": 0.01}
    res.update(extra)
    return {"ok": True, "result": res}


class TestCheckReply(unittest.TestCase):
    def test_check_reply_missing_key(self):
        with self.assertRaises(lidar_checks.BadReply) as cm:
            lidar_checks.check_reply({"drift": {}}, (("drift.plane", list),))
        self.assertIn("drift.plane", str(cm.exception))
        self.assertIn("missing", str(cm.exception))

    def test_check_reply_wrong_type(self):
        with self.assertRaises(lidar_checks.BadReply) as cm:
            lidar_checks.check_reply({"matrix": None}, (("matrix", list),))
        self.assertEqual(str(cm.exception),
                         "matrix: expected list, got NoneType")

    def test_check_reply_ok_returns_res(self):
        res = {"ok": True, "drift": {"plane": [0.0, 1.0, 2.0],
                                     "bare_rms": 0.01}}
        out = lidar_checks.check_reply(res, (
            ("drift.plane", list, 3), ("drift.bare_rms", lidar_checks.NUMBER)))
        self.assertIs(out, res)

    def test_check_reply_min_len(self):
        with self.assertRaises(lidar_checks.BadReply) as cm:
            lidar_checks.check_reply({"drift": {"plane": [0.0]}},
                                     (("drift.plane", list, 3),))
        self.assertIn("drift.plane", str(cm.exception))

    def test_check_reply_bool_is_not_a_number(self):
        with self.assertRaises(lidar_checks.BadReply):
            lidar_checks.check_reply({"range": True},
                                     (("range", lidar_checks.NUMBER),))

    def test_check_reply_not_a_dict(self):
        with self.assertRaises(lidar_checks.BadReply):
            lidar_checks.check_reply(None, (("matrix", list),))
        with self.assertRaises(lidar_checks.BadReply):
            lidar_checks.check_reply({"drift": None}, (("drift.plane", list),))

    def test_check_reply_optional_none(self):
        spec = (("tilt", (list, type(None)), 2),)
        lidar_checks.check_reply({"tilt": None}, spec)
        lidar_checks.check_reply({"tilt": [1.0, 2.0]}, spec)
        with self.assertRaises(lidar_checks.BadReply):
            lidar_checks.check_reply({"tilt": [1.0]}, spec)

    def test_check_each(self):
        spec = (("name", object), ("cells", lidar_checks.NUMBER))
        lidar_checks.check_each([{"name": "a", "cells": 3}], spec, "objects")
        with self.assertRaises(lidar_checks.BadReply) as cm:
            lidar_checks.check_each([{"name": "a", "cells": 3}, None], spec,
                                    "objects")
        self.assertIn("objects[1]", str(cm.exception))
        with self.assertRaises(lidar_checks.BadReply) as cm:
            lidar_checks.check_each([{"name": "a"}], spec, "objects")
        self.assertIn("objects[0]", str(cm.exception))
        self.assertIn("cells", str(cm.exception))


class TestServiceReplies(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.gcode = self.printer.lookup_object("gcode")
        # the scans themselves are not under test here
        self.lidar._scan_moving = Recorder(result=(100, 0))
        self.lidar._scan_dwell = Recorder(result=(10, 1.0, 0))
        self.lidar._load_mesh = Recorder(
            fn=lambda g, bm, profile, xs, ys, m: bm.set_mesh(("new", profile)))

    def test_svc_checked_bad_reply(self):
        self.lidar._svc = Recorder(result={"ok": True, "result": None})
        with self.assertRaises(command_error) as cm:
            self.lidar._svc_checked({"cmd": "x"}, (("result", dict),))
        self.assertIn("LiDAR service: bad reply to x: result: expected dict",
                      str(cm.exception))

    def test_svc_checked_good_reply(self):
        rep = {"ok": True, "result": {}}
        self.lidar._svc = Recorder(result=rep)
        self.assertIs(self.lidar._svc_checked({"cmd": "x"},
                                              (("result", dict),)), rep)
        self.assertEqual(self.lidar._svc.calls[0][0][0], {"cmd": "x"})

    def test_bed_mesh_fallback_on_typeerror(self):
        self.lidar._bed_mesh_cmd = Recorder(raises=TypeError("boom"))
        run_command(self.printer, "LIDAR_BED_MESH", FALLBACK=1, ADAPTIVE=1)
        self.assertIn("BED_MESH_CALIBRATE ADAPTIVE=1", self.gcode.scripts)

    def test_bed_mesh_typeerror_without_fallback_is_command_error(self):
        self.lidar._bed_mesh_cmd = Recorder(raises=TypeError("boom"))
        with self.assertRaises(command_error) as cm:
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIn("boom", str(cm.exception))

    def test_mesh_bad_reply_is_command_error(self):
        self.lidar._svc = Recorder(result={"ok": True, "matrix": None})
        with self.assertRaises(command_error) as cm:
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIn("bad reply", str(cm.exception))

    def test_mesh_result_matrix_none_is_command_error(self):
        rep = _mesh_reply()
        rep["result"]["matrix"] = None
        self.lidar._svc = Recorder(result=rep)
        with self.assertRaises(command_error) as cm:
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIn("bad reply to mesh_fast: matrix: expected list",
                      str(cm.exception))
        self.assertEqual(self.lidar._load_mesh.calls, [])

    def test_mesh_bad_reply_fallback_probe(self):
        rep = _mesh_reply()
        del rep["result"]["range"]
        self.lidar._svc = Recorder(result=rep)
        run_command(self.printer, "LIDAR_BED_MESH", FALLBACK=1)
        self.assertIn("BED_MESH_CALIBRATE ADAPTIVE=0", self.gcode.scripts)

    def test_mesh_good_reply_loads(self):
        self.lidar._svc = Recorder(result=_mesh_reply())
        run_command(self.printer, "LIDAR_BED_MESH")
        self.assertEqual(len(self.lidar._load_mesh.calls), 1)

    def test_mesh_failed_result_reason(self):
        self.lidar._svc = Recorder(result={"ok": True, "result": {
            "ok": False, "reason": "too few frames"}})
        with self.assertRaises(command_error) as cm:
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIn("too few frames", str(cm.exception))


def _fl_state():
    return {"armed": True, "id": "fl1", "z": 3.0, "height": 0.2,
            "file": "part.gcode", "filament": "PLA", "filament_name": "PLA",
            "strips": [100.0], "y0": 50.0, "y1": 100.0, "step": 2.0,
            "objects": [], "z_before": 3.0}


def _fl_result(**extra):
    res = {"ok": True, "median": 0.21, "p05": 0.19, "p95": 0.23,
           "error": 0.01, "cells": 400, "area_mm2": 400.0, "height": 0.2,
           "objects": [{"name": "part", "cells": 400, "median": 0.21,
                        "coverage": 0.9, "verdict": "ok"}],
           "clean": True, "nothing_stuck": False,
           "tilt_um_per_100mm": [1.0, 2.0], "line_ramp": -0.9,
           "line_ramp_fitted": False,
           "drift": {"plane": [0.001, 0.0, 0.0], "bare_cells": 300,
                     "bare_rms": 0.01, "surface": "plane", "bowl": 0.0}}
    res.update(extra)
    return res


class TestFirstLayerAfter(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.lookup_object("print_stats").state = "printing"
        heater = self.printer.lookup_object("toolhead").extruder.heater
        heater.temp, heater.target = 215.0, 215.0
        self.lidar.fl = _fl_state()

        def scans(g, phase):
            self.lidar.fl["z_" + phase] = 3.0
        self.lidar._fl_scans = Recorder(fn=scans)

    def _after(self):
        return self.lidar._fl_after(gcmd(self.printer, "FIRST_LAYER_SCAN",
                                         PHASE="after", TIP=0, PRIME=0))

    def _paused(self):
        return any("PAUSE" in s.split() for s in self.gcode.scripts)

    def test_fl_after_partial_reply_never_raises(self):
        self.lidar._svc = Recorder(result={"ok": True})
        self.assertIsNone(self._after())
        self.assertTrue(any("first-layer check skipped" in r
                            for r in self.gcode.responses),
                        self.gcode.responses)
        self.assertFalse(self._paused())
        self.assertIn("RESTORE_GCODE_STATE NAME=_fl_after MOVE=1"
                      " MOVE_SPEED=10", self.gcode.scripts)
        self.assertIsNone(self.lidar.fl)

    def test_fl_after_result_missing_drift_plane(self):
        res = _fl_result()
        res["drift"] = {"bare_rms": 0.01}
        self.lidar._svc = Recorder(result={"ok": True, "result": res})
        self.assertIsNone(self._after())
        msgs = [r for r in self.gcode.responses
                if "first-layer check skipped" in r]
        self.assertTrue(msgs, self.gcode.responses)
        self.assertIn("drift.plane", msgs[0])
        self.assertFalse(self._paused())

    def test_fl_after_result_bare_rms_none(self):
        res = _fl_result()
        res["drift"]["bare_rms"] = None
        self.lidar._svc = Recorder(result={"ok": True, "result": res})
        self.assertIsNone(self._after())
        self.assertTrue(any("first-layer check skipped" in r
                            and "drift.bare_rms" in r
                            for r in self.gcode.responses),
                        self.gcode.responses)

    def test_fl_after_unexpected_error_never_raises(self):
        self.lidar._fl_scans = Recorder(raises=KeyError("strips"))
        self.assertIsNone(self._after())
        self.assertTrue(any("first-layer check skipped" in r
                            for r in self.gcode.responses))

    def test_fl_after_good_result(self):
        self.lidar._svc = Recorder(result={"ok": True,
                                           "result": _fl_result()})
        res = self._after()
        self.assertEqual(res["median"], 0.21)
        self.assertFalse(any("skipped" in r for r in self.gcode.responses),
                         self.gcode.responses)


class TestLaserOffAfterFailedEnd(unittest.TestCase):
    """The service switches the laser off at "end": when that request fails
    the plugin switches it off at the driver itself (L2)."""

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.printer.add_object("mcu", object())
        self.lidar._toolhead_trapq = lambda: None
        self.lidar._job_exposure = lambda: None

        def svc(req, timeout=30.0):
            if req.get("cmd") == "begin":
                raise command_error("begin failed")
            if req.get("cmd") == "end":
                raise command_error("end failed")
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)

    def _laser_off(self):
        return [c for c in self.lidar._laser.calls if c[0] == (False,)]

    def test_scan_dwell_end_failure_switches_laser_off(self):
        with self.assertRaises(command_error) as cm:
            self.lidar._scan_dwell("s", 100.0, 50.0, 60.0, 1.0, 3.0)
        # the original error, not the one of "end"
        self.assertIn("begin failed", str(cm.exception))
        self.assertTrue(self._laser_off())

    def test_scan_moving_end_failure_switches_laser_off(self):
        with self.assertRaises(command_error) as cm:
            self.lidar._scan_moving("s", [100.0, 120.0], 50.0, 60.0, 3.0,
                                    50.0)
        self.assertIn("begin failed", str(cm.exception))
        self.assertTrue(self._laser_off())

    def test_scan_dwell_end_ok_laser_left_to_service(self):
        self.lidar._svc = Recorder(fn=lambda req, timeout=30.0: (
            (_ for _ in ()).throw(command_error("begin failed"))
            if req.get("cmd") == "begin" else {"ok": True}))
        with self.assertRaises(command_error):
            self.lidar._scan_dwell("s", 100.0, 50.0, 60.0, 1.0, 3.0)
        self.assertFalse(self._laser_off())

    def test_laser_off_failure_keeps_original_error(self):
        self.lidar._laser = Recorder(raises=OSError("driver gone"))
        with self.assertRaises(command_error) as cm:
            self.lidar._scan_dwell("s", 100.0, 50.0, 60.0, 1.0, 3.0)
        self.assertIn("begin failed", str(cm.exception))


class TestMeshRestore(unittest.TestCase):
    """A failed LiDAR mesh leaves the old mesh active (L10)."""

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.bm = self.printer.lookup_object("bed_mesh")
        self.M = object()
        self.bm.mesh = self.M
        self.lidar._scan_moving = Recorder(result=(100, 0))
        self.lidar._load_mesh = Recorder(
            fn=lambda g, bm, profile, xs, ys, m: bm.set_mesh(("new", profile)))

    def test_failed_mesh_restores_old_mesh(self):
        self.lidar._svc = Recorder(raises=command_error("service down"))
        with self.assertRaises(command_error):
            run_command(self.printer, "LIDAR_BED_MESH")
        # the scan ran without a mesh, then the old one came back
        self.assertIn(None, self.bm.set_calls)
        self.assertIs(self.bm.set_calls[-1], self.M)
        self.assertIs(self.bm.get_mesh(), self.M)

    def test_failed_scan_restores_old_mesh(self):
        self.lidar._scan_moving = Recorder(raises=command_error("no driver"))
        with self.assertRaises(command_error):
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIs(self.bm.get_mesh(), self.M)

    def test_bad_reply_restores_old_mesh(self):
        rep = _mesh_reply()
        rep["result"]["matrix"] = None
        self.lidar._svc = Recorder(result=rep)
        with self.assertRaises(command_error):
            run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIs(self.bm.get_mesh(), self.M)

    def test_successful_mesh_not_restored(self):
        self.lidar._svc = Recorder(result=_mesh_reply())
        run_command(self.printer, "LIDAR_BED_MESH")
        self.assertIsNot(self.bm.set_calls[-1], self.M)
        self.assertEqual(self.bm.get_mesh(), ("new", "lidar"))


class _Mcu:
    def estimated_print_time(self, t):
        return t


class _Trapq:
    """Z rises 0.1 mm/s from Z3 at print time 0."""

    def get_trapq_position(self, t):
        return [0.0, 0.0, 3.0 + 0.1 * t, 0.0], 0.0


def _frame(dist_um, n=5):
    return json.dumps({"result": {"point_cloud": [
        [i * 100, 0, dist_um] for i in range(n)]}}).encode()


class TestTiming(unittest.TestCase):
    """LIDAR_TIMING keeps each frame's median distance only (L9)."""

    def setUp(self):
        self.lidar, self.printer = make_lidar()

    def test_timing_run_keeps_medians_only(self):
        replies = iter([(_frame(4000), 1.0), (_frame(4010), 2.0),
                        (_frame(4020), 3.0)])
        self.lidar._send = Recorder()
        self.lidar._recv = lambda timeout=10.0: next(replies)
        end = []

        def feed():
            if not end:
                end.append(2.5)    # the last move is queued, ends at 2.5
        frames = self.lidar._timing_frames(_Mcu(), feed, end)
        self.assertEqual(frames, [(1.0, 4000), (2.0, 4010), (3.0, 4020)])
        for f in frames:
            self.assertIsInstance(f, tuple)
            self.assertFalse(any(isinstance(v, bytes) for v in f))
        # the request for the next frame went out after each but the last
        self.assertEqual(len(self.lidar._send.calls), 3)

    def test_timing_frames_empty_frame_is_none(self):
        replies = iter([(b'{"result": {"point_cloud": []}}', 1.0),
                        (_frame(4000), 2.0)])
        self.lidar._send = Recorder()
        self.lidar._recv = lambda timeout=10.0: next(replies)
        frames = self.lidar._timing_frames(_Mcu(), lambda: None, [0.5])
        self.assertEqual(frames, [(1.0, None)])

    def test_timing_run_latency_from_medians(self):
        # frames 0.2 s after the toolhead was at the height they read
        self.lidar._call_raw = Recorder(result=(_frame(4000), 0.0))
        pts = [3.0, 4.0, 5.0, 6.0, 7.0, 8.0]
        self.lidar._timing_frames = Recorder(result=[
            (pt, 4000 + 100.0 * (pt - 0.2)) for pt in pts])
        toolhead = self.printer.lookup_object("toolhead")
        period, lats = self.lidar._timing_run(toolhead, _Mcu(), _Trapq(),
                                              3.0, 1.5, 5.0, 1)
        self.assertAlmostEqual(period, 1.0)
        self.assertEqual(len(lats), len(pts))
        for lat in lats:
            self.assertAlmostEqual(lat, 0.2, places=3)


if __name__ == "__main__":
    unittest.main()


class TestNozzleWait(unittest.TestCase):
    """The LiDAR mesh's touches wait for a cooling nozzle too (C2)."""

    def test_wait_script_cooling(self):
        self.assertEqual(
            lidar_checks.nozzle_wait_script(220, 150),
            "M104 S150\nTEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155")

    def test_wait_script_heating(self):
        self.assertEqual(lidar_checks.nozzle_wait_script(25, 150),
                         "M109 S150")

    def test_wait_script_zero_no_wait(self):
        self.assertEqual(lidar_checks.nozzle_wait_script(200, 0), "M104 S0")

    def test_wait_script_floor_40(self):
        self.assertIn("MAXIMUM=40", lidar_checks.nozzle_wait_script(100, 20))

    def test_wait_script_within_5_is_m109(self):
        self.assertEqual(lidar_checks.nozzle_wait_script(155, 150),
                         "M109 S150")

    def test_mesh_touch_waits_for_cooling(self):
        # a nozzle-touch command (touch: gcode); touch_grid is replaced
        lidar, printer = make_lidar(options={
            "touch": "gcode", "touch_result": "nozzle_touch:last_z"})
        printer.add_object("nozzle_touch", object())
        printer.lookup_object("toolhead").extruder.heater.temp = 230.0
        scripts = printer.lookup_object("gcode").scripts
        lidar._scan_dwell = Recorder(result=(10, 1.0, 0))

        def touch(*args, **kwargs):
            scripts.append("<touch>")
            return []
        lidar.touch_grid = touch
        lidar._svc = Recorder(result={"ok": True, "result": {
            "ok": True, "matrix": [[0.0] * 4 for _ in range(4)],
            "range": 0.1, "tilt": 0.0, "seams": []}})
        lidar._load_mesh = Recorder()
        run_command(printer, "LIDAR_BED_MESH", LEVEL="5")
        self.assertIn("<touch>", scripts)
        first_touch = scripts.index("<touch>")
        waits = [i for i, s in enumerate(scripts)
                 if "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155" in s]
        self.assertTrue(waits, scripts)
        self.assertLess(waits[0], first_touch)
        self.assertFalse(any("M109 S150" in s for s in scripts), scripts)


class TestTimingSaved(unittest.TestCase):
    """A saved lidar_timing is used only when it is plausible (L8)."""

    def _timing(self, t):
        lidar, printer = make_lidar(
            saved={"lidar_timing": {"direct": {"2": t}}})
        return lidar._timing(2)

    def test_timing_zero_period_falls_back(self):
        self.assertEqual(self._timing([0, 0, 0.01, 0.12])[3], "config")

    def test_timing_valid_used(self):
        self.assertEqual(self._timing([0.2, 0, 0.01, 0.12]),
                         (0.2, 0.01, 0.12, "LIDAR_TIMING"))

    def test_timing_window_reversed_falls_back(self):
        self.assertEqual(self._timing([0.2, 0, 0.12, 0.01])[3], "config")

    def test_timing_garbage_falls_back(self):
        self.assertEqual(self._timing(["x", 0, 0.01, 0.12])[3], "config")
        self.assertEqual(self._timing([0.2, 0, 0.01])[3], "config")

    def test_valid_timing(self):
        self.assertTrue(lidar_checks.valid_timing([0.2, 0, 0.01, 0.12]))
        self.assertFalse(lidar_checks.valid_timing([1.0, 0, 0.01, 0.12]))
        self.assertFalse(lidar_checks.valid_timing([0.05, 0, 0.01, 0.12]))
        self.assertFalse(lidar_checks.valid_timing(None))


class TestCallRaw(unittest.TestCase):
    """A request is not sent again after a timeout, nor ever for the
    controls that act on the hardware (L11)."""

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.lidar._send = Recorder()

    def test_call_raw_no_resend_after_timeout(self):
        self.lidar._recv = Recorder(raises=socket.timeout("timeout"))
        with self.assertRaises(command_error):
            self.lidar._call_raw({"control": "get_point_cloud"})
        self.assertEqual(len(self.lidar._send.calls), 1)

    def test_call_raw_self_test_never_resent(self):
        self.lidar._recv = Recorder(raises=ConnectionResetError("reset"))
        with self.assertRaises(command_error):
            self.lidar._call_raw({"control": "self_test"})
        self.assertEqual(len(self.lidar._send.calls), 1)

    def test_call_raw_resend_on_reset(self):
        self.lidar._recv = Recorder(raises=ConnectionResetError("reset"))
        with self.assertRaises(command_error):
            self.lidar._call_raw({"control": "get_point_cloud"})
        self.assertEqual(len(self.lidar._send.calls), 2)

    def test_call_raw_reset_then_answer(self):
        replies = [ConnectionResetError("reset"),
                   (b'{"control": "get_point_cloud"}', 1.0)]

        def recv(timeout=10.0):
            r = replies.pop(0)
            if isinstance(r, Exception):
                raise r
            return r
        self.lidar._recv = recv
        raw, t = self.lidar._call_raw({"control": "get_point_cloud"})
        self.assertEqual(t, 1.0)
        self.assertEqual(len(self.lidar._send.calls), 2)

    def test_recv_timeout_is_socket_timeout(self):
        # the real _recv: the timeout is told apart from a reset
        lidar, printer = make_lidar()
        del lidar._recv

        class Sock:
            def recv(self, n):
                raise BlockingIOError()
        lidar.sock = Sock()
        with self.assertRaises(socket.timeout):
            lidar._recv(0.0)


class TestScanNames(unittest.TestCase):
    """LIDAR_SCAN refuses a NAME that is not a plain file name (L13)."""

    def test_lidar_scan_bad_name(self):
        lidar, printer = make_lidar()
        lidar._scan = Recorder(result=(0, 0.0))
        lidar._scan_dwell = Recorder(result=(0, 0.0, 0))
        with self.assertRaises(command_error) as cm:
            run_command(printer, "LIDAR_SCAN", NAME="../x", X="100",
                        Y0="50", Y1="60")
        self.assertIn("bad name", str(cm.exception))
        self.assertEqual(lidar._scan.calls, [])
        self.assertEqual(lidar._scan_dwell.calls, [])
        self.assertFalse(os.path.exists(os.path.join(lidar.data_dir,
                                                     "..", "x.json")))

    def test_save_bad_name(self):
        lidar, printer = make_lidar()
        with self.assertRaises(command_error) as cm:
            lidar._save("../x", {"x": 1, "z": 1, "x_dir": 1, "ys": [],
                                 "rows": []})
        self.assertIn("bad name", str(cm.exception))

    def test_service_safe_name_still_exported(self):
        import lidar_service
        self.assertEqual(lidar_service.safe_name("a.b"), "a.b")
        self.assertIs(lidar_service.BadName, lidar_checks.BadName)
        with self.assertRaises(lidar_checks.BadName):
            lidar_checks.safe_name("../x")


class TestCheckReach(unittest.TestCase):
    """_check_reach asks keep_out.check_segment, the public API (W2)."""

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.ko = self.printer.lookup_object("keep_out")
        self.ko._blocked = Recorder(raises=AssertionError("_blocked used"))
        self.segs = [(100.0, 50.0, 100.0, 60.0), (100.0, 60.0, 120.0, 60.0)]

    def test_check_reach_uses_check_segment(self):
        self.lidar._check_reach(gcmd(self.printer), self.segs)
        self.assertEqual(self.ko.calls, [((100.0, 50.0), (100.0, 60.0)),
                                         ((100.0, 60.0), (120.0, 60.0))])
        self.assertEqual(self.ko._blocked.calls, [])

    def test_check_reach_laser_coordinates_to_nozzle(self):
        z = 3.0
        self.lidar._check_reach(gcmd(self.printer), self.segs[:1], z)
        xo, yo = self.lidar._xo(z), self.lidar._yo(z)
        (a, b), = self.ko.calls
        self.assertAlmostEqual(a[0], 100.0 - xo)
        self.assertAlmostEqual(a[1], 50.0 - yo)
        self.assertAlmostEqual(b[1], 60.0 - yo)

    def test_check_reach_zone_error_named(self):
        self.ko.fail = "zone back_left"
        with self.assertRaises(command_error) as cm:
            self.lidar._check_reach(gcmd(self.printer), self.segs)
        self.assertIn("back_left", str(cm.exception))
        self.assertTrue(str(cm.exception).startswith("LiDAR: "))
        self.assertEqual(len(self.ko.calls), 1)
        self.assertEqual(self.ko._blocked.calls, [])

    def test_check_reach_older_blocked_api(self):
        # FreeTheBeam: a keep-out plugin with only _blocked(a, b) still works
        class OldKeepOut:
            def __init__(self):
                self.calls = []

            def _blocked(self, a, b):
                self.calls.append((tuple(a[:2]), tuple(b[:2])))
                return a[0] > 110.0 or b[0] > 110.0
        old = OldKeepOut()
        self.printer.add_object("keep_out", old)
        self.lidar._check_reach(gcmd(self.printer), self.segs[:1])
        with self.assertRaises(command_error) as cm:
            self.lidar._check_reach(gcmd(self.printer), self.segs)
        self.assertIn("keep-out zone", str(cm.exception))
        self.assertEqual(len(old.calls), 3)

    def test_check_reach_without_keep_out(self):
        del self.printer.objects["keep_out"]
        self.lidar._check_reach(gcmd(self.printer), self.segs)
