"""LIDAR_PURGE_CHECK: the first-layer thickness of a solid purge patch
printed beside the part, measured by the LiDAR before and after. Ported from
the development K1 Max's tests (2026-12-21); there the patch macro is
_PURGE_PATCH and the line purge its _AREA_PURGE, here _LIDAR_PURGE_PATCH and
FALLBACK=. Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_purge.py'
"""
import array
import logging
import shutil
import tempfile
import unittest

from lidar_fixture import FakeKeepOut, Recorder, command_error, \
    make_lidar, run_command

import lidar
from lidar_checks import purge_offset, purge_patch_xy
from lidar_service import Service


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


# --- pure functions -------------------------------------------------------
class TestPatchXY(unittest.TestCase):
    REACH = (0.0, 264.0, 0.0, 280.0)

    def test_patch_front(self):
        self.assertEqual(purge_patch_xy((100, 100), (200, 200), self.REACH),
                         (100, 80))

    def test_patch_left_right_back(self):
        # no room in front: left of the print
        self.assertEqual(purge_patch_xy((100, 10), (200, 200), self.REACH),
                         (72, 10))
        # no room in front or left: right of it
        self.assertEqual(purge_patch_xy((20, 10), (200, 200), self.REACH),
                         (208, 10))
        # only behind it
        self.assertEqual(purge_patch_xy((20, 10), (250, 200), self.REACH),
                         (20, 208))

    def test_patch_none_when_no_room(self):
        self.assertIsNone(purge_patch_xy((5, 5), (260, 275), self.REACH))

    def test_patch_bad_input(self):
        self.assertIsNone(purge_patch_xy(None, (200, 200), self.REACH))
        self.assertIsNone(purge_patch_xy((100, "x"), (200, 200), self.REACH))
        self.assertIsNone(purge_patch_xy((100, 100), (200, 200), None))


class TestPurgeOffset(unittest.TestCase):
    def test_offset_thick_lowers(self):
        adj, t = purge_offset(0.27, 0.2, 0.02)
        self.assertAlmostEqual(adj, -0.05)
        self.assertAlmostEqual(t, 0.25)

    def test_offset_small(self):
        adj, t = purge_offset(0.21, 0.2, 0.0)
        self.assertAlmostEqual(adj, -0.01)
        self.assertAlmostEqual(t, 0.21)

    def test_offset_clamped_up(self):
        adj, t = purge_offset(0.1, 0.2, 0.0)
        self.assertAlmostEqual(adj, 0.05)

    def test_offset_rejects_wild(self):
        adj, t = purge_offset(0.5, 0.2, 0.0)
        self.assertIsNone(adj)
        self.assertAlmostEqual(t, 0.5)

    def test_offset_bad_input(self):
        self.assertEqual(purge_offset(None, 0.2, 0.0), (None, None))
        self.assertEqual(purge_offset(float("nan"), 0.2, 0.0), (None, None))
        adj, t = purge_offset(0.21, 0.2, None)        # no bias: 0
        self.assertAlmostEqual(adj, -0.01)


# --- the service command --------------------------------------------------
class FakeMw:
    def call(self, msg, timeout=15.0):
        return {}


PATCH = [100.0, 80.0, 20.0, 12.0]


def strip_rows(ys, x, patch=None, d=30.0, h=0.25):
    """Rows of a strip at laser X x (x_dir -1): a flat plate at distance d,
    the patch (x, y, w, d) h mm nearer."""
    rows = []
    for y in ys:
        r = array.array("f", [d]) * lidar.NBINS
        if patch is not None and patch[1] <= y <= patch[1] + patch[3]:
            for b in range(lidar.NBINS):
                bx = x - lidar.bin_center(b)
                if patch[0] <= bx <= patch[0] + patch[2]:
                    r[b] = d - h
        rows.append(r)
    return rows


class TestServicePurgeAnalyze(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="lidar_purge_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.svc = Service(FakeMw(), self.tmp, "helper")
        self.ys = [72.0 + i for i in range(29)]

    def _strip(self, name, rows, x=110.0, ys=None):
        self.svc.scans[name] = {"x": x, "z": 3.2, "x_dir": -1.0,
                                "ys": list(ys or self.ys), "rows": rows,
                                "raw": None, "path": None, "gen": 0,
                                "job": None}

    def _req(self, **plan):
        p = {"before": "purge_b00", "after": "purge_a00", "z_before": 3.2,
             "z_after": 3.2, "height": 0.2}
        p.update(plan)
        return {"cmd": "purge_analyze", "job": "j1", "patch": list(PATCH),
                "plan": p}

    def test_measures_patch(self):
        self._strip("purge_b00", strip_rows(self.ys, 110.0))
        self._strip("purge_a00", strip_rows(self.ys, 110.0, PATCH))
        r = self.svc.handle(self._req())
        self.assertTrue(r["ok"], r)
        self.assertAlmostEqual(r["median_raw"], 0.25, places=3)
        self.assertGreater(r["coverage"], 0.9)

    def test_z_change_counts(self):
        self._strip("purge_b00", strip_rows(self.ys, 110.0))
        self._strip("purge_a00", strip_rows(self.ys, 110.0, PATCH))
        r = self.svc.handle(self._req(z_after=3.21))
        self.assertAlmostEqual(r["median_raw"], 0.25, places=3)

    def test_nothing_printed_no_median(self):
        self._strip("purge_b00", strip_rows(self.ys, 110.0))
        self._strip("purge_a00", strip_rows(self.ys, 110.0))
        r = self.svc.handle(self._req())
        self.assertTrue(r["ok"])
        self.assertIsNone(r["median_raw"])
        self.assertTrue(r["reason"])

    def test_missing_running_or_mismatched_scans(self):
        r = self.svc.handle(self._req())
        self.assertFalse(r["ok"])
        self._strip("purge_b00", strip_rows(self.ys, 110.0))
        self._strip("purge_a00", strip_rows(self.ys, 110.0, PATCH))
        self.svc.scans["purge_a00"]["raw"] = object()
        self.assertFalse(self.svc.handle(self._req())["ok"])
        self._strip("purge_a00", strip_rows(self.ys[1:], 110.0, PATCH),
                    ys=self.ys[1:])
        self.assertFalse(self.svc.handle(self._req())["ok"])
        self._strip("purge_a00", strip_rows(self.ys, 112.0, PATCH), x=112.0)
        self.assertFalse(self.svc.handle(self._req())["ok"])

    def test_bad_requests(self):
        self._strip("purge_b00", strip_rows(self.ys, 110.0))
        self._strip("purge_a00", strip_rows(self.ys, 110.0, PATCH))
        self._strip("mesh_s00", strip_rows(self.ys, 110.0, PATCH))
        bad = [self._req(before="mesh_s00"), self._req(height="x"),
               self._req(height=0.0), self._req(z_after=None),
               dict(self._req(), patch=[1, 2, 3]),
               dict(self._req(), patch=[1, 2, -3, 4]),
               dict(self._req(), patch="x"),
               dict(self._req(), plan="x")]
        for req in bad:
            r = self.svc.handle(req)
            self.assertFalse(r["ok"], req)


# --- the plugin command ---------------------------------------------------
class EdgeKeepOut(FakeKeepOut):
    """Refuses every segment that touches the point ``at`` (a zone edge)."""

    def __init__(self, at):
        FakeKeepOut.__init__(self)
        self.at = at

    def check_segment(self, p0_xy, p1_xy):
        self.calls.append((tuple(p0_xy[:2]), tuple(p1_xy[:2])))
        for p in (p0_xy, p1_xy):
            if abs(p[0] - self.at[0]) < 1e-6 and \
                    abs(p[1] - self.at[1]) < 1e-6:
                raise command_error("keep_out: zone 'clip' edge")


LINE = "LINE_PURGE"


class PurgeRig:
    def __init__(self, reply=None, patch_macro=True):
        self.lidar, self.printer = make_lidar()
        if patch_macro:
            self.printer.add_object("gcode_macro _LIDAR_PURGE_PATCH",
                                    object())
        self.reply = reply if reply is not None else {
            "ok": True, "median_raw": 0.23, "coverage": 0.97,
            "reason": None}
        self.lidar._svc = Recorder(fn=self._svc)
        self.lidar._scan_dwell = Recorder(result=(29, 6.0, 0))

    def _svc(self, req, timeout=30.0):
        if req.get("cmd") == "purge_analyze":
            if isinstance(self.reply, Exception):
                raise self.reply
            return self.reply
        return {"ok": True}

    def run(self, **params):
        p = {"PRINT_MIN": "100,100", "PRINT_MAX": "200,200",
             "HEIGHT": "0.2", "FALLBACK": LINE}
        p.update(params)
        for k in [k for k, v in p.items() if v is None]:
            del p[k]
        run_command(self.printer, "LIDAR_PURGE_CHECK", **p)

    @property
    def gcode(self):
        return self.printer.lookup_object("gcode")

    def said(self):
        return "\n".join(self.gcode.responses)

    def scripts(self):
        return "\n".join(self.gcode.scripts)

    def analyze_calls(self):
        return [c[0][0] for c in self.lidar._svc.calls
                if c[0][0].get("cmd") == "purge_analyze"]


class TestPurgeCommand(unittest.TestCase):
    def test_registered(self):
        rig = PurgeRig()
        self.assertIn("LIDAR_PURGE_CHECK", rig.gcode.commands)

    def test_cmd_report_only_default(self):
        rig = PurgeRig()
        rig.run()
        self.assertIn("would adjust Z by -0.030", rig.said())
        self.assertNotIn("SET_GCODE_OFFSET", rig.scripts())
        self.assertIn("_LIDAR_PURGE_PATCH X=100.000 Y=80.000 W=20 D=12"
                      " HEIGHT=0.200", rig.scripts())
        self.assertNotIn(LINE, rig.scripts())

    def test_cmd_apply(self):
        rig = PurgeRig()
        rig.run(APPLY="1")
        self.assertIn("SET_GCODE_OFFSET Z_ADJUST=-0.030", rig.gcode.scripts)

    def test_scans_before_and_after_the_patch(self):
        rig = PurgeRig()
        bm = rig.printer.lookup_object("bed_mesh")
        bm.mesh = "the mesh"
        order = []
        rig.lidar._scan_dwell = Recorder(fn=lambda *a, **k: (
            order.append(("scan", a[0], len(rig.gcode.scripts),
                          bm.mesh)), (29, 6.0, 0))[1])
        rig.run()
        names = [o[1] for o in order]
        self.assertEqual(names, ["purge_b00", "purge_a00"])
        patch_at = [i for i, s in enumerate(rig.gcode.scripts)
                    if s.startswith("_LIDAR_PURGE_PATCH")][0]
        self.assertLessEqual(order[0][2], patch_at)
        self.assertGreater(order[1][2], patch_at)
        # bed mesh off while scanning, back on after
        self.assertEqual([o[3] for o in order], [None, None])
        self.assertEqual(bm.mesh, "the mesh")
        # one strip through the patch centre, 8 mm past each end, 1 mm rows
        args = rig.lidar._scan_dwell.calls[0][0]
        z = rig.lidar.scan_z + 0.2
        self.assertEqual(args[1:], (110.0, 72.0, 100.0, 1.0, z))
        req = rig.analyze_calls()[0]
        self.assertEqual(req["patch"], [100.0, 80.0, 20.0, 12.0])
        self.assertEqual(req["plan"]["before"], "purge_b00")
        self.assertEqual(req["plan"]["after"], "purge_a00")
        self.assertAlmostEqual(req["plan"]["z_before"], z)
        self.assertAlmostEqual(req["plan"]["height"], 0.2)

    def test_height_from_job(self):
        rig = PurgeRig()
        rig.lidar.job_ctx = {"height": 0.25}
        rig.lidar.job_ctx_time = rig.lidar.reactor.monotonic()
        rig.run(HEIGHT=None)
        self.assertIn("HEIGHT=0.250", rig.scripts())

    def test_bias_taken_off(self):
        rig = PurgeRig(reply={"ok": True, "median_raw": 0.27,
                              "coverage": 0.97})
        rig.lidar._fl_bias_for = Recorder(result=0.02)
        rig.run(APPLY="1")
        self.assertIn("SET_GCODE_OFFSET Z_ADJUST=-0.050", rig.gcode.scripts)

    def test_bias_looked_up_under_lidar_plate(self):
        # review fix: FIRST_LAYER_BIAS keeps the bias under the LIDAR_PLATE
        # name (as the first-layer check reads it), not the slicer's PLATE
        rig = PurgeRig(reply={"ok": True, "median_raw": 0.27,
                              "coverage": 0.97})
        rig.lidar._saved = lambda: {"lidar_plate": "satin"}
        rig.lidar.job_ctx = {"plate": "Textured PEI Plate"}
        rig.lidar.job_ctx_time = rig.lidar.reactor.monotonic()
        rig.lidar._fl_bias_for = Recorder(result=0.02)
        rig.run(APPLY="1")
        self.assertEqual(rig.lidar._fl_bias_for.calls[0][0][0], "satin")
        self.assertIn("SET_GCODE_OFFSET Z_ADJUST=-0.050", rig.gcode.scripts)

    def test_wild_reading_not_applied(self):
        rig = PurgeRig(reply={"ok": True, "median_raw": 0.5,
                              "coverage": 0.97})
        rig.run(APPLY="1")
        self.assertNotIn("SET_GCODE_OFFSET", rig.scripts())
        self.assertNotIn(LINE, rig.scripts())
        self.assertIn("Purge check", rig.said())

    def test_trend_and_report(self):
        rig = PurgeRig()
        trend, steps = [], []
        rig.lidar._trend_log = lambda kind, rec: trend.append((kind, rec))
        rig.lidar._report = lambda sid, msg="", **v: steps.append((sid, v))
        rig.run()
        self.assertEqual(trend[-1][0], "purge")
        self.assertAlmostEqual(trend[-1][1]["adjust"], -0.03)
        self.assertIs(trend[-1][1]["applied"], False)
        self.assertEqual(steps[-1][0], "purge")

    def test_cmd_fallback_before_patch(self):
        rig = PurgeRig()
        rig.run(HEIGHT=None)
        self.assertIn(LINE, rig.gcode.scripts)
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        self.assertEqual(rig.lidar._scan_dwell.calls, [])

    def test_fallback_reasons(self):
        # pre-flight failed
        rig = PurgeRig()
        rig.lidar.preflight = {"ok": False, "reason": "module: x",
                               "time": rig.lidar.reactor.monotonic()}
        rig.run()
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        # no service
        rig = PurgeRig()
        rig.lidar.service = None
        rig.run()
        self.assertIn(LINE, rig.scripts())
        # no print area
        rig = PurgeRig()
        rig.run(PRINT_MIN="junk")
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        # no room for the patch anywhere
        rig = PurgeRig()
        rig.run(PRINT_MIN="5,5", PRINT_MAX="300,300")
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        # the bare-plate scan fails: nothing printed yet, the line purge
        rig = PurgeRig()
        rig.lidar._scan_dwell = Recorder(raises=command_error("no frames"))
        rig.run()
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())

    def test_fallback_failure_never_raises(self):
        rig = PurgeRig()
        real = rig.gcode.run_script_from_command

        def run(script):
            if script.startswith(LINE):
                raise command_error("Unknown command")
            return real(script)
        rig.gcode.run_script_from_command = run
        rig.run(HEIGHT=None)
        self.assertIn("Purge check", rig.said())

    def test_cmd_failure_after_patch_no_second_purge(self):
        rig = PurgeRig(reply=command_error("LiDAR: no answer"))
        rig.run()
        self.assertIn("_LIDAR_PURGE_PATCH", rig.scripts())
        self.assertNotIn(LINE, rig.scripts())
        self.assertIn("purge check failed", rig.said())
        # a bug after the patch too
        rig = PurgeRig(reply=RuntimeError("bug"))
        rig.run()
        self.assertNotIn(LINE, rig.scripts())
        self.assertIn("purge check failed", rig.said())
        # the scan after the patch fails
        rig = PurgeRig()
        calls = []

        def scan(*a, **k):
            calls.append(a[0])
            if a[0] == "purge_a00":
                raise command_error("no frames")
            return 29, 6.0, 0
        rig.lidar._scan_dwell = scan
        rig.run()
        self.assertEqual(calls, ["purge_b00", "purge_a00"])
        self.assertNotIn(LINE, rig.scripts())
        self.assertIn("purge check failed", rig.said())

    def test_bad_replies_no_second_purge(self):
        for reply in ({"ok": True}, {"ok": True, "median_raw": "x",
                                     "coverage": 1.0},
                      {"ok": True, "median_raw": None, "coverage": None,
                       "reason": "too few cells"},
                      {"ok": True, "median_raw": float("nan"),
                       "coverage": 1.0}):
            rig = PurgeRig(reply=reply)
            rig.run(APPLY="1")
            self.assertNotIn(LINE, rig.scripts(), reply)
            self.assertNotIn("SET_GCODE_OFFSET", rig.scripts(), reply)
            self.assertIn("Purge check", rig.said())

    def test_cmd_keep_out_refusal_skips(self):
        rig = PurgeRig()
        # the patch's front-right corner on a zone edge
        rig.printer.objects["keep_out"] = EdgeKeepOut((120.0, 80.0))
        rig.run()
        self.assertIn(LINE, rig.gcode.scripts)
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        self.assertEqual(rig.lidar._scan_dwell.calls, [])

    def test_scan_strip_refusal_skips(self):
        rig = PurgeRig()
        z = rig.lidar.scan_z + 0.2
        # the strip's far end, in nozzle coordinates
        rig.printer.objects["keep_out"] = EdgeKeepOut(
            (110.0 - rig.lidar._xo(z), 100.0 - rig.lidar._yo(z)))
        rig.run()
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())

    def test_prime_line_keep_out_refusal_skips(self):
        # the patch macro primes 3 mm in front of the patch (Y77): a zone edge
        # at the prime line's right end refuses the patch before it prints
        rig = PurgeRig()
        rig.printer.objects["keep_out"] = EdgeKeepOut((120.0, 77.0))
        rig.run()
        self.assertIn(LINE, rig.scripts())
        self.assertNotIn("_LIDAR_PURGE_PATCH", rig.scripts())
        self.assertEqual(rig.lidar._scan_dwell.calls, [])

    def test_prime_line_inside_travel(self):
        # a print at the front edge: the patch goes where its prime line
        # (3 mm in front) stays inside the travel
        rig = PurgeRig()
        th = rig.printer.lookup_object("toolhead")
        th.axis_minimum[1] = -2.0
        rig.run(PRINT_MIN="100,20", PRINT_MAX="200,200")
        patch = [s for s in rig.gcode.scripts if s.startswith("_LIDAR_PURGE_PATCH")]
        self.assertEqual(len(patch), 1, rig.said())
        y = float(patch[0].split(" Y=")[1].split()[0])
        self.assertGreaterEqual(y - 3.0, -2.0 + rig.lidar.PURGE_REACH_MARGIN)

    def test_no_patch_macro_falls_back(self):
        rig = PurgeRig(patch_macro=False)
        rig.run()
        self.assertIn(LINE, rig.gcode.scripts)
        self.assertIn("no _LIDAR_PURGE_PATCH macro", rig.said())
        self.assertEqual(rig.lidar._scan_dwell.calls, [])

    def test_no_fallback_no_purge(self):
        rig = PurgeRig(patch_macro=False)
        rig.run(FALLBACK=None)
        self.assertEqual(rig.gcode.scripts, [])
        self.assertIn("no purge (no FALLBACK=)", rig.said())

    def test_fallback_with_parameters(self):
        rig = PurgeRig(patch_macro=False)
        rig.run(FALLBACK="LINE_PURGE PURGE_AMOUNT=30")
        self.assertEqual(rig.gcode.scripts, ["LINE_PURGE PURGE_AMOUNT=30"])

    def test_not_homed_falls_back(self):
        rig = PurgeRig()
        rig.printer.lookup_object("toolhead").homed_axes = ""
        rig.run()
        self.assertIn(LINE, rig.scripts())


if __name__ == "__main__":
    unittest.main()
