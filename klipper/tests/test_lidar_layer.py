"""LIDAR_LAYER_CHECK, a report-only check of the printed top surface in the
middle of a print. Ported from the development K1 Max's tests (2026-12-21);
the notification goes to the default notify_macro, _NOTIFY. Run from the
repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_layer.py'
"""
import array
import logging
import shutil
import tempfile
import unittest

from lidar_fixture import FakeKeepOut, FakePrintStats, Recorder, \
    command_error, make_lidar, run_command

import lidar
from lidar_checks import layer_verdict, surface_height, zero_dist
from lidar_service import Service


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


ZERO_LOG = [["2026-11-17T12:01", 22.56, 150.0, 60.0],
            ["2026-11-17T12:10", 22.64, 150.0, 60.4],
            ["2026-11-21T19:49", 22.60, 150.0, 59.7]]


class TestLayerMath(unittest.TestCase):
    def test_surface_height(self):
        self.assertAlmostEqual(surface_height(22.0, 3.0, 22.6), 3.6)

    def test_zero_dist_median(self):
        self.assertAlmostEqual(zero_dist(ZERO_LOG), 22.60)

    def test_zero_dist_bad(self):
        self.assertIsNone(zero_dist(None))
        self.assertIsNone(zero_dist([]))
        self.assertIsNone(zero_dist("x"))
        self.assertIsNone(zero_dist([["t"], ["t", "x"], 5]))
        self.assertAlmostEqual(zero_dist([["t"], ["t", 22.5, 1, 2]]), 22.5)

    def test_verdicts(self):
        self.assertEqual(layer_verdict([5.0] * 6, 5.0), ("ok", 5.0))
        self.assertEqual(layer_verdict([4.1] * 6, 5.0)[0], "low")
        self.assertEqual(layer_verdict([5.4] * 6, 5.0)[0], "high")
        self.assertEqual(layer_verdict([5.0] * 3, 5.0), ("no_data", None))
        # the slack: up to 0.8 mm low and 0.3 mm high is ok
        self.assertEqual(layer_verdict([4.25] * 6, 5.0)[0], "ok")
        self.assertEqual(layer_verdict([5.25] * 6, 5.0)[0], "ok")
        # unseen rows don't count
        self.assertEqual(layer_verdict([5.0, None, float("nan"), 5.0, 5.0,
                                        5.0], 5.0)[0], "no_data")


# --- the service command --------------------------------------------------
class FakeMw:
    def call(self, msg, timeout=15.0):
        return {}


def flat_rows(n, dist):
    return [array.array("f", [dist]) * lidar.NBINS for i in range(n)]


class TestServiceLayerAnalyze(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="lidar_layer_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.svc = Service(FakeMw(), self.tmp, "helper")

    def _strip(self, name, rows, running=False):
        self.svc.scans[name] = {"x": 100.0, "z": 8.0, "x_dir": -1.0,
                                "ys": [50.0 + 3 * i for i in range(len(rows))],
                                "rows": rows, "path": None, "gen": 0,
                                "raw": object() if running else None,
                                "job": None}

    def req(self, objects, **kw):
        r = {"cmd": "layer_analyze", "job": "j1", "objects": objects,
             "nozzle_z": 8.0, "zero": 22.6, "top": 5.0}
        r.update(kw)
        return r

    def test_verdicts_per_object(self):
        # height = zero + nozzle_z - dist
        self._strip("layer_s00", flat_rows(10, 22.6 + 8.0 - 5.0))
        self._strip("layer_s01", flat_rows(10, 22.6 + 8.0 - 4.0))
        self._strip("layer_s02", flat_rows(3, 25.6))
        r = self.svc.handle(self.req([
            {"name": "a", "scan": "layer_s00"},
            {"name": "b", "scan": "layer_s01"},
            {"name": "c", "scan": "layer_s02"}]))
        self.assertTrue(r["ok"], r)
        got = dict((o["name"], (o["verdict"], o["median"]))
                   for o in r["objects"])
        self.assertEqual(got["a"][0], "ok")
        self.assertAlmostEqual(got["a"][1], 5.0, places=3)
        self.assertEqual(got["b"][0], "low")
        self.assertEqual(got["c"], ("no_data", None))

    def test_missing_or_running_scan_no_data(self):
        self._strip("layer_s00", flat_rows(10, 25.6), running=True)
        r = self.svc.handle(self.req([
            {"name": "a", "scan": "layer_s00"},
            {"name": "b", "scan": "layer_s07"},
            {"name": "c", "scan": "mesh_s00"}]))
        self.assertTrue(r["ok"])
        self.assertEqual([o["verdict"] for o in r["objects"]],
                         ["no_data"] * 3)

    def test_bad_requests(self):
        for kw in ({"objects": "x"}, {"nozzle_z": "x"}, {"zero": None},
                   {"top": float("inf")}, {"objects": ["x"]}):
            req = self.req([])
            req.update(kw)
            self.assertFalse(self.svc.handle(req)["ok"], kw)


# --- the plugin command ---------------------------------------------------
class FakeExcludeObject:
    def __init__(self, objects, excluded=()):
        self.objects = objects
        self.excluded = list(excluded)

    def get_status(self, eventtime):
        return {"objects": self.objects,
                "excluded_objects": list(self.excluded)}


class FakeStartReport:
    def __init__(self):
        self.events = []

    def add_event(self, kind, data):
        self.events.append((kind, data))

    def step(self, *a, **k):
        pass


class FakeMacro:
    variables = {}


def box(name, x0, y0, x1, y1):
    return {"name": name, "center": [(x0 + x1) / 2.0, (y0 + y1) / 2.0],
            "polygon": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]}


class LayerRig:
    """A print at layer Z 5.0 (gcode offset 0.05): the toolhead at 5.05;
    every object scanned reads ``heights[name]`` (default 5.0)."""

    def __init__(self, objects=None, saved=None, state="printing",
                 heights=None):
        if saved is None:
            saved = {"lidar_zero_log": ZERO_LOG}
        self.lidar, self.printer = make_lidar(saved=saved)
        self.printer.objects["print_stats"] = FakePrintStats(state=state)
        self.objects = objects if objects is not None else [
            box("part_a", 90, 90, 130, 130), box("part_b", 150, 90, 190, 130)]
        self.eo = FakeExcludeObject(self.objects)
        self.printer.add_object("exclude_object", self.eo)
        self.sr = FakeStartReport()
        self.printer.add_object("start_report", self.sr)
        self.printer.add_object("gcode_macro _NOTIFY", FakeMacro())
        gm = self.printer.lookup_object("gcode_move")
        gm.gcode_position = [120.0, 110.0, 5.0, 100.0]
        gm.homing_origin = [0.0, 0.0, 0.05, 0.0]
        self.printer.lookup_object("toolhead").position = \
            [120.0, 110.0, 5.05, 100.0]
        self.heights = heights or {}
        self.scanned = []
        self.lidar._scan_dwell = Recorder(fn=self._scan)
        self.lidar._svc = Recorder(fn=self._svc)
        self.scan_raises = None

    def _scan(self, name, x, y0, y1, step, z, **kw):
        if self.scan_raises is not None:
            raise self.scan_raises
        # the object whose centre X the strip goes through
        obj = min(self.objects, key=lambda o: abs(o["center"][0] - x))
        self.scanned.append((name, obj["name"], x, y0, y1, step, z))
        n = int(round(abs(y1 - y0) / step)) + 1
        return n, 0.4 * n, 0

    def _svc(self, req, timeout=30.0):
        if req.get("cmd") != "layer_analyze":
            return {"ok": True}
        out = []
        for o in req["objects"]:
            obj = [s for s in self.scanned if s[0] == o["scan"]][0][1]
            h = self.heights.get(obj, 5.0)
            v, m = layer_verdict([h] * 10, req["top"])
            out.append({"name": o["name"], "verdict": v, "median": m})
        return {"ok": True, "objects": out}

    def run(self, **params):
        run_command(self.printer, "LIDAR_LAYER_CHECK", **params)

    @property
    def gcode(self):
        return self.printer.lookup_object("gcode")

    def lines(self):
        return [ln for s in self.gcode.scripts for ln in s.split("\n")]

    def said(self):
        return "\n".join(self.gcode.responses)

    def analyze_reqs(self):
        return [c[0][0] for c in self.lidar._svc.calls
                if c[0][0].get("cmd") == "layer_analyze"]


class TestLayerCommand(unittest.TestCase):
    def test_registered(self):
        rig = LayerRig()
        self.assertIn("LIDAR_LAYER_CHECK", rig.gcode.commands)

    def _sequence(self, rig):
        lines = rig.lines()
        self.assertEqual(lines[:4], ["SAVE_GCODE_STATE NAME=_lidar_layer",
                                     "G91", "G1 E-1 F2400", "G90"])
        self.assertEqual(lines[-3:], [
            "G91", "G1 E1 F2400",
            "RESTORE_GCODE_STATE NAME=_lidar_layer MOVE=1"])
        self.assertIn((False,), [c[0] for c in rig.lidar._laser.calls])

    def test_cmd_sequence_restores_state(self):
        rig = LayerRig()
        bm = rig.printer.lookup_object("bed_mesh")
        bm.mesh = "the mesh"
        rig.run(LAYER="12")
        self._sequence(rig)
        self.assertEqual(bm.mesh, "the mesh")
        self.assertEqual(len(rig.scanned), 2)
        # strips through each object's centre X, its Y extent minus 2 mm,
        # 3 mm rows, at the current Z + scan_z
        name, obj, x, y0, y1, step, z = rig.scanned[0]
        self.assertEqual((obj, x, y0, y1, step), ("part_a", 110.0, 92.0,
                                                  128.0, 3.0))
        self.assertAlmostEqual(z, 5.0 + rig.lidar.scan_z)
        req = rig.analyze_reqs()[0]
        # D6: top = toolhead Z - gcode Z offset
        self.assertAlmostEqual(req["top"], 5.0)
        # the nozzle's height in the scan: commanded + gcode offset
        self.assertAlmostEqual(req["nozzle_z"], 5.0 + rig.lidar.scan_z
                               + 0.05)
        self.assertAlmostEqual(req["zero"], 22.60)
        # back over where the print stopped before going down
        self.assertIn("G0 X120.000 Y110.000", "\n".join(rig.lines()))
        self.assertIn("Layer check", rig.said())

    def test_cmd_sequence_restores_state_on_scan_error(self):
        rig = LayerRig()
        bm = rig.printer.lookup_object("bed_mesh")
        bm.mesh = "the mesh"
        rig.scan_raises = command_error("LiDAR: no frames")
        rig.run()
        self._sequence(rig)
        self.assertEqual(bm.mesh, "the mesh")
        self.assertIn("Layer check", rig.said())

    def test_unexpected_error_restores_state(self):
        rig = LayerRig()
        rig.scan_raises = RuntimeError("bug")
        rig.run()
        self._sequence(rig)

    def test_cmd_flags_notify(self):
        rig = LayerRig(heights={"part_b": 4.1})
        rig.run(LAYER="12")
        self.assertTrue(any(ln.startswith("_NOTIFY ") and "LEVEL=warn" in ln
                            for ln in rig.lines()), rig.lines())
        self.assertEqual(rig.sr.events[-1][0], "layer_check")
        ev = rig.sr.events[-1][1]
        self.assertEqual(ev["verdicts"]["part_b"], "low")
        self.assertEqual(ev["verdicts"]["part_a"], "ok")
        self.assertIn("part_b", rig.said())
        # report only: no pause, no exclusion
        self.assertNotIn("PAUSE", rig.lines())
        self.assertFalse(any("EXCLUDE_OBJECT" in ln for ln in rig.lines()))

    def test_all_ok_no_notify(self):
        rig = LayerRig()
        rig.run()
        self.assertFalse(any(ln.startswith("_NOTIFY") for ln in rig.lines()))

    def test_bad_reply_never_raises(self):
        for reply in ({"ok": True}, {"ok": True, "objects": "x"},
                      {"ok": True, "objects": [{"name": "a"}]},
                      command_error("LiDAR: no answer")):
            rig = LayerRig()

            def svc(req, timeout=30.0, reply=reply):
                if isinstance(reply, Exception):
                    raise reply
                return reply
            rig.lidar._svc = svc
            rig.run()
            self._sequence(rig)
            self.assertIn("Layer check", rig.said())

    def test_cmd_no_zero_log(self):
        rig = LayerRig(saved={})
        rig.run()
        self.assertIn("Layer check: no lidar_zero_log (run"
                      " LIDAR_TWIST_CALIBRATE)", rig.said())
        self.assertEqual(rig.gcode.scripts, [])
        self.assertEqual(rig.scanned, [])

    def test_cmd_budget(self):
        objs = [box("obj%d" % i, 20 + 24 * i, 40, 30 + 24 * i, 240)
                for i in range(10)]
        rig = LayerRig(objects=objs)
        rig.run()
        rows = sum(int(round((s[4] - s[3]) / s[5])) + 1 for s in rig.scanned)
        self.assertLessEqual(rows, 150)
        self.assertGreaterEqual(len(rig.scanned), 2)
        skipped = [o["name"] for o in objs
                   if o["name"] not in [s[1] for s in rig.scanned]]
        self.assertTrue(skipped)
        for n in skipped:
            self.assertIn(n, rig.said())

    def test_excluded_objects_not_scanned(self):
        rig = LayerRig()
        rig.eo.excluded = ["PART_A"]
        rig.run()
        self.assertEqual([s[1] for s in rig.scanned], ["part_b"])

    def test_cmd_keep_out_refusal_skips(self):
        rig = LayerRig()
        z = 5.0 + rig.lidar.scan_z

        class Ko(FakeKeepOut):
            def check_segment(s, p0, p1):
                # part_a's strip (laser X 110) is refused
                if abs(p0[0] + rig.lidar._xo(z) - 110.0) < 1e-6 and \
                        abs(p1[0] + rig.lidar._xo(z) - 110.0) < 1e-6:
                    raise command_error("keep_out: zone 'clip' edge")
        rig.printer.objects["keep_out"] = Ko()
        rig.run()
        self.assertEqual([s[1] for s in rig.scanned], ["part_b"])
        self.assertIn("part_a", rig.said())

    def test_cmd_not_printing_refused(self):
        for state in ("standby", "paused", "complete"):
            rig = LayerRig(state=state)
            rig.run()
            self.assertIn("Layer check: only during a print", rig.said())
            self.assertEqual(rig.gcode.scripts, [])

    def test_no_service_or_preflight_blocked(self):
        rig = LayerRig()
        rig.lidar.service = None
        rig.run()
        self.assertEqual(rig.gcode.scripts, [])
        self.assertIn("Layer check", rig.said())
        rig = LayerRig()
        rig.lidar.preflight = {"ok": False, "reason": "module: x",
                               "time": rig.lidar.reactor.monotonic()}
        rig.run()
        self.assertEqual(rig.gcode.scripts, [])
        self.assertIn("pre-flight", rig.said())

    def test_no_objects(self):
        rig = LayerRig(objects=[])
        rig.run()
        self.assertEqual(rig.gcode.scripts, [])
        self.assertIn("Layer check", rig.said())

    def test_trend_logged(self):
        rig = LayerRig()
        trend = []
        rig.lidar._trend_log = lambda kind, rec: trend.append((kind, rec))
        rig.run(LAYER="7")
        self.assertEqual(trend[-1][0], "layer")
        self.assertEqual(trend[-1][1]["layer"], 7)


if __name__ == "__main__":
    unittest.main()
