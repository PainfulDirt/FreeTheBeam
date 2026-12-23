"""LIDAR_PLATE_CHECK: debris on the plate and a wrong plate, from this
job's LiDAR scans (the plugin, lidar_checks and the service's plate_check).
Ported from the development K1 Max's tests (2026-12-21). Run from the repo
root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_plate.py'
"""
import array
import ast
import logging
import math
import random
import shutil
import tempfile
import unittest

from lidar_fixture import FakePrintStats, Recorder, command_error, \
    make_lidar, run_command

import lidar
import lidar_checks
from lidar_checks import plate_debris, plate_mismatch
from lidar_service import Service


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


def plane_rows(n_rows=5, n=100, noise=0.02, seed=1):
    """n_rows rows 1 mm apart of n 1 mm groups on a tilted plane."""
    rnd = random.Random(seed)
    rows = []
    for k in range(n_rows):
        x = 100.0 + k
        hs = [0.3 + 0.002 * x - 0.001 * (20.0 + i)
              + rnd.uniform(-noise, noise) for i in range(n)]
        rows.append((x, 20.0, 1.0, hs))
    return rows


class TestPlateDebris(unittest.TestCase):
    def test_flat_plate_clear(self):
        self.assertEqual(plate_debris(plane_rows()), [])

    def test_two_adjacent_groups_debris(self):
        rows = plane_rows()
        rows[2][3][40] += 0.3
        rows[2][3][41] += 0.3
        hits = plate_debris(rows)
        self.assertEqual(sorted(round(h[1]) for h in hits), [60, 61])
        self.assertTrue(all(h[0] == 102.0 for h in hits))
        self.assertTrue(all(0.25 < h[2] < 0.35 for h in hits))

    def test_single_group_one_row_ignored(self):
        rows = plane_rows()
        rows[2][3][40] += 0.3
        self.assertEqual(plate_debris(rows), [])

    def test_neighbour_rows_debris(self):
        rows = plane_rows()
        rows[2][3][40] += 0.2
        rows[3][3][40] += 0.2
        hits = plate_debris(rows)
        self.assertEqual(sorted(h[0] for h in hits), [102.0, 103.0])

    def test_neighbour_rows_one_group_apart(self):
        rows = plane_rows()
        rows[2][3][40] += 0.2
        rows[3][3][41] += 0.2
        self.assertEqual(len(plate_debris(rows)), 2)
        rows = plane_rows()
        rows[2][3][40] += 0.2
        rows[3][3][43] += 0.2
        self.assertEqual(plate_debris(rows), [])

    def test_far_rows_not_neighbours(self):
        rows = plane_rows()
        rows = rows[:2] + [(150.0, r[1], r[2], r[3]) for r in rows[2:3]] \
            + rows[3:]
        rows[1][3][40] += 0.2
        rows[2][3][40] += 0.2
        self.assertEqual(plate_debris(rows), [])

    def test_line_ends_ignored(self):
        rows = plane_rows()
        rows[2][3][0] += 0.3
        rows[2][3][1] += 0.3
        self.assertEqual(plate_debris(rows), [])
        rows = plane_rows()
        rows[2][3][98] += 0.3
        rows[2][3][99] += 0.3
        self.assertEqual(plate_debris(rows), [])

    def test_line_ends_are_the_seen_ends(self):
        rows = plane_rows()
        for r in rows:
            r[3][:10] = [None] * 10
        rows[2][3][10] += 0.3
        rows[2][3][11] += 0.3
        self.assertEqual(plate_debris(rows), [])

    def test_below_threshold_and_dents(self):
        rows = plane_rows()
        rows[2][3][40] += 0.08
        rows[2][3][41] += 0.08
        rows[1][3][60] -= 0.5
        rows[1][3][61] -= 0.5
        self.assertEqual(plate_debris(rows), [])
        self.assertEqual(len(plate_debris(rows, threshold=0.05)), 2)

    def test_none_and_bad_rows(self):
        rows = plane_rows()
        rows[0] = (rows[0][0], 20.0, 1.0, [None] * 100)
        rows.append((110.0, 20.0, 1.0, [0.1, None]))
        rows[2][3][40] += 0.3
        rows[2][3][41] += 0.3
        self.assertEqual(len(plate_debris(rows)), 2)
        self.assertEqual(plate_debris([]), [])

    def test_tick_called(self):
        n = []
        plate_debris(plane_rows(), tick=lambda: n.append(1))
        self.assertGreaterEqual(len(n), 5)

    def test_mismatch_factor(self):
        self.assertTrue(plate_mismatch(4000, 1000))
        self.assertTrue(plate_mismatch(250, 1000))
        self.assertFalse(plate_mismatch(3000, 1000))
        self.assertFalse(plate_mismatch(1000, None))
        self.assertFalse(plate_mismatch(None, 1000))
        self.assertFalse(plate_mismatch(0, 1000))
        self.assertFalse(plate_mismatch("x", 1000))


# --- group_row without the spike filter --------------------------------
class TestGroupRow(unittest.TestCase):
    def test_spike_none_keeps_bumps(self):
        row = [30.0] * lidar.NBINS
        for b in range(200, 210):
            row[b] = 29.7
        g = lidar.group_row(row)
        self.assertNotEqual(g[20], g[20])        # despiked: NaN
        g = lidar.group_row(row, spike=None)
        self.assertAlmostEqual(g[20], 29.7, places=5)


# --- the service command --------------------------------------------------
class FakeMw:
    def call(self, msg, timeout=15.0):
        return {}


def _strip_rows(ys, bump_y=None, bump_bins=(270, 310), d=30.0, h=0.3):
    rows = []
    for y in ys:
        r = array.array("f", [d]) * lidar.NBINS
        if bump_y is not None and abs(y - bump_y) < 0.6:
            for b in range(*bump_bins):
                r[b] = d - h
        rows.append(r)
    return rows


class TestServicePlateCheck(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="lidar_plate_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.svc = Service(FakeMw(), self.tmp, "helper")

    def _strip(self, name, x, ys, rows, path=None):
        self.svc.scans[name] = {"x": x, "z": 3.0, "x_dir": -1.0,
                                "ys": list(ys), "rows": rows, "raw": None,
                                "path": path, "gen": 0, "job": None}

    def test_debris_in_strip(self):
        ys = [50.0 + i for i in range(40)]
        self._strip("mesh_s00", 100.0, ys, _strip_rows(ys, bump_y=70.0))
        r = self.svc.handle({"cmd": "plate_check", "job": "j1",
                             "scans": ["mesh_s00"], "threshold": 0.1})
        self.assertTrue(r["ok"])
        self.assertEqual(r["rows"], 40)
        self.assertTrue(r["debris"])
        for x, y, res in r["debris"]:
            self.assertAlmostEqual(y, 70.0, delta=0.6)
            # bins 270-310 are -1 .. +1 mm of the line centre
            self.assertLess(abs(x - 100.0), 1.6)
            # the 1 mm groups at the bump's ends are half on it (0.15)
            self.assertGreater(res, 0.1)
        self.assertGreater(r["debris"][0][2], 0.25)      # worst first

    def test_clear_strip_and_path_scan(self):
        ys = [50.0 + i for i in range(40)]
        self._strip("mesh_s00", 100.0, ys, _strip_rows(ys))
        path = [[60.0, 50.0 + i] for i in range(5)] + \
            [[120.0, 50.0 + i] for i in range(5)]
        self._strip("mesh_fast", 60.0, [], _strip_rows(range(10)),
                    path=path)
        r = self.svc.handle({"cmd": "plate_check", "job": "j1",
                             "scans": ["mesh_s00", "mesh_fast"]})
        self.assertEqual((r["ok"], r["rows"], r["debris"]), (True, 50, []))

    def test_debris_in_path_scan_reported_at_its_column(self):
        path = [[60.0, 50.0 + i] for i in range(5)] + \
            [[120.0, 50.0 + i] for i in range(5)]
        ys = [p[1] for p in path]
        rows = _strip_rows([y if i >= 5 else -100 for i, y in enumerate(ys)],
                           bump_y=52.0)
        self._strip("mesh_fast", 60.0, [], rows, path=path)
        r = self.svc.handle({"cmd": "plate_check", "job": "j1",
                             "scans": ["mesh_fast"]})
        self.assertTrue(r["debris"])
        self.assertTrue(all(abs(d[0] - 120.0) < 1.6 for d in r["debris"]))

    def test_only_job_scan_names_and_present(self):
        ys = [50.0 + i for i in range(40)]
        self._strip("pf_pa_base", 100.0, ys, _strip_rows(ys, bump_y=70.0))
        self._strip("fl_a00", 100.0, ys, _strip_rows(ys, bump_y=70.0))
        r = self.svc.handle({"cmd": "plate_check", "job": "j1",
                             "scans": ["pf_pa_base", "fl_a00", "mesh_s07",
                                       "fl_b00"]})
        self.assertEqual((r["ok"], r["rows"], r["debris"]), (True, 0, []))

    def test_running_scan_skipped(self):
        ys = [50.0 + i for i in range(40)]
        self._strip("fl_b00", 100.0, ys, _strip_rows(ys, bump_y=70.0))
        self.svc.scans["fl_b00"]["raw"] = object()
        r = self.svc.handle({"cmd": "plate_check", "job": "j1",
                             "scans": ["fl_b00"]})
        self.assertEqual(r["rows"], 0)

    def test_bad_requests(self):
        for req in ({"cmd": "plate_check", "job": "j1", "scans": "x"},
                    {"cmd": "plate_check", "job": "../x", "scans": []},
                    {"cmd": "plate_check", "job": "j1", "scans": [],
                     "threshold": "big"}):
            r = self.svc.handle(req)
            self.assertFalse(r["ok"], req)


# --- the plugin command ----------------------------------------------------
class PlateRig:
    def __init__(self, reply=None, saved=None, state="standby",
                 exposure=None):
        self.lidar, self.printer = make_lidar(saved=saved)
        self.ps = FakePrintStats(state=state)
        self.printer.objects["print_stats"] = self.ps
        self.reply = reply if reply is not None else {
            "ok": True, "rows": 40, "debris": []}
        self.lidar._svc = Recorder(fn=self._svc)
        self.lidar._note_scan("mesh_s00")
        if exposure is not None:
            self.lidar.exposure_job = {"key": self.lidar._job_key(),
                                       "exposure": exposure}

    def _svc(self, req, timeout=30.0):
        if req.get("cmd") == "plate_check":
            if isinstance(self.reply, Exception):
                raise self.reply
            if not self.reply.get("ok", True):
                raise command_error("LiDAR service: %s"
                                    % self.reply.get("error"))
            return self.reply
        return {"ok": True}

    def run(self, **params):
        run_command(self.printer, "LIDAR_PLATE_CHECK", **params)
        return self.lidar.plate_clear

    @property
    def gcode(self):
        return self.printer.lookup_object("gcode")

    def said(self):
        return "\n".join(self.gcode.responses)

    def plate_calls(self):
        return [c for c in self.lidar._svc.calls
                if c[0][0].get("cmd") == "plate_check"]

    def saved(self, var):
        tag = "SAVE_VARIABLE VARIABLE=%s VALUE=" % (var,)
        for s in reversed(self.gcode.scripts):
            for line in s.split("\n"):
                if line.startswith(tag):
                    return ast.literal_eval(ast.literal_eval(
                        line[len(tag):]))
        return None


class TestPlateCommand(unittest.TestCase):
    def test_registered_and_status(self):
        rig = PlateRig()
        self.assertIn("LIDAR_PLATE_CHECK", rig.gcode.commands)
        self.assertIsNone(rig.lidar.get_status(0.0)["plate_clear"])

    def test_clear(self):
        rig = PlateRig()
        self.assertIs(rig.run(), True)
        req = rig.plate_calls()[0][0][0]
        self.assertEqual(req["scans"], ["mesh_s00"])
        self.assertEqual(req["threshold"], 0.1)
        lidar_checks.safe_name(req["job"])
        self.assertIn("Plate check: clear", rig.said())

    def test_cmd_debris_pauses(self):
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": [
            [120.2, 70.4, 0.21], [121.0, 70.4, 0.31]]}, state="printing")
        self.assertIs(rig.run(), False)
        self.assertIn("PAUSE", rig.gcode.scripts)
        self.assertIn("Plate check: something on the plate at X121 Y70"
                      " (+0.31mm) - clear it and resume", rig.said())

    def test_abort_debris_raises_no_pause(self):
        # review fix: inside START_PRINT (ABORT=1) debris stops START_PRINT
        # with an error instead of a PAUSE the rest of START_PRINT runs past
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": [
            [120.2, 70.4, 0.21], [121.0, 70.4, 0.31]]}, state="printing")
        trend = []
        rig.lidar._trend_log = lambda kind, rec: trend.append((kind, rec))
        with self.assertRaises(command_error) as cm:
            rig.run(ABORT="1")
        self.assertNotIn("PAUSE", rig.gcode.scripts)
        self.assertIs(rig.lidar.plate_clear, False)
        self.assertIn("X121 Y70 (+0.31mm)", str(cm.exception))
        self.assertIn("START_PRINT stopped", str(cm.exception))
        self.assertEqual(trend[0][0], "plate")

    def test_abort_clear_or_failed_never_raises(self):
        rig = PlateRig(state="printing")
        self.assertIs(rig.run(ABORT="1"), True)
        rig = PlateRig(reply={"ok": False, "error": "boom"},
                       state="printing")
        self.assertIsNone(rig.run(ABORT="1"))
        rig = PlateRig(state="printing")
        rig.lidar._svc = Recorder(raises=RuntimeError("bug"))
        self.assertIsNone(rig.run(ABORT="1"))

    def test_debris_outside_print_no_pause(self):
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": [
            [120.2, 70.4, 0.21]]})
        self.assertIs(rig.run(), False)
        self.assertNotIn("PAUSE", rig.gcode.scripts)

    def test_threshold_param(self):
        rig = PlateRig()
        rig.run(THRESHOLD="0.2")
        self.assertEqual(rig.plate_calls()[0][0][0]["threshold"], 0.2)
        rig.run(THRESHOLD="junk")
        self.assertEqual(rig.plate_calls()[1][0][0]["threshold"], 0.1)
        rig.run(THRESHOLD="0.001")
        self.assertEqual(rig.plate_calls()[2][0][0]["threshold"], 0.03)

    def test_cmd_no_data_none(self):
        rig = PlateRig(reply={"ok": True, "rows": 0, "debris": []})
        self.assertIsNone(rig.run())
        self.assertIn("Plate check: no LiDAR scans in this job", rig.said())

    def test_no_scans_noted_no_call(self):
        rig = PlateRig()
        rig.lidar.plate_scans = None
        self.assertIsNone(rig.run())
        self.assertEqual(rig.plate_calls(), [])
        self.assertIn("Plate check: no LiDAR scans in this job", rig.said())

    def test_scans_of_another_print_not_used(self):
        rig = PlateRig(state="printing")
        rig.ps.filename = "other.gcode"
        self.assertIsNone(rig.run())
        self.assertEqual(rig.plate_calls(), [])

    def test_cmd_bad_reply_never_raises(self):
        for reply in ({"ok": True}, {"ok": True, "rows": "x", "debris": []},
                      {"ok": True, "rows": 3, "debris": None},
                      {"ok": False, "error": "boom"},
                      command_error("LiDAR: no answer")):
            rig = PlateRig(reply=reply)
            self.assertIsNone(rig.run(), reply)
            self.assertIn("Plate check", rig.said())

    def test_bad_debris_entries_skipped(self):
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": [
            "x", [1, 2], [None, 2, 3], [10.0, 20.0, 0.2]]})
        self.assertIs(rig.run(), False)
        self.assertIn("X10 Y20 (+0.20mm)", rig.said())
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": ["x"]})
        self.assertIs(rig.run(), True)

    def test_unexpected_error_never_raises(self):
        rig = PlateRig()
        rig.lidar._svc = Recorder(raises=RuntimeError("bug"))
        self.assertIsNone(rig.run())

    def test_cmd_preflight_blocked_skips(self):
        rig = PlateRig()
        rig.lidar.preflight = {"ok": False, "reason": "module: x",
                               "time": rig.lidar.reactor.monotonic()}
        self.assertIsNone(rig.run())
        self.assertEqual(rig.lidar._svc.calls, [])
        self.assertIn("pre-flight", rig.said())

    def test_no_service(self):
        rig = PlateRig()
        rig.lidar.service = None
        self.assertIsNone(rig.run())
        self.assertEqual(rig.lidar._svc.calls, [])

    def test_wrong_plate_reported_only(self):
        rig = PlateRig(saved={"lidar_plate_refl": {"pei": 1000}},
                       state="printing", exposure=5000)
        self.assertIs(rig.run(PLATE="pei"), True)
        self.assertIn("different plate", rig.said())
        self.assertNotIn("PAUSE", rig.gcode.scripts)
        # not learned from a mismatch
        self.assertIsNone(rig.saved("lidar_plate_refl"))

    def test_clear_plate_learns_exposure(self):
        rig = PlateRig(exposure=2000)
        rig.run(PLATE="pei")
        self.assertEqual(rig.saved("lidar_plate_refl"), {"pei": 2000})
        rig = PlateRig(saved={"lidar_plate_refl": {"pei": 1000,
                                                   "glass": 300}},
                       exposure=2000)
        rig.run(PLATE="pei")
        want = math.exp(0.7 * math.log(1000) + 0.3 * math.log(2000))
        t = rig.saved("lidar_plate_refl")
        self.assertAlmostEqual(t["pei"], want, delta=0.5)
        self.assertEqual(t["glass"], 300)

    def test_debris_does_not_learn(self):
        rig = PlateRig(reply={"ok": True, "rows": 40, "debris": [
            [10.0, 20.0, 0.2]]}, exposure=2000)
        rig.run(PLATE="pei")
        self.assertIsNone(rig.saved("lidar_plate_refl"))

    def test_plate_default_and_trend_and_report(self):
        rig = PlateRig(saved={"lidar_plate": "satin"}, exposure=1500)
        trend, steps = [], []
        rig.lidar._trend_log = lambda kind, rec: trend.append((kind, rec))
        rig.lidar._report = lambda sid, msg="", **v: steps.append((sid, v))
        rig.run()
        self.assertEqual(trend[0][0], "plate")
        self.assertEqual(trend[0][1]["plate"], "satin")
        self.assertIs(trend[0][1]["clear"], True)
        self.assertEqual(steps[0][0], "plate")
        self.assertEqual(rig.saved("lidar_plate_refl"), {"satin": 1500})


if __name__ == "__main__":
    unittest.main()
