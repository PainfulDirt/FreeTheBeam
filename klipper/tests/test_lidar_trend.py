"""The trend page, made by a helper computer's service (helper/lidar_trend.py,
the service's trend_page and LIDAR_TREND). Ported from the development K1
Max's tests (2026-12-21). Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_trend.py'
"""
import json
import logging
import os
import re
import shutil
import stat
import tempfile
import unittest

from lidar_fixture import Recorder, command_error, make_lidar, \
    run_command

import lidar_trend
from lidar_service import Service, _heat_svg


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


def snaps(n=3, **extra):
    out = []
    for i in range(n):
        v = {"lidar_x_offset": -36.0 + 0.1 * i, "lidar_y_offset": -21.2,
             "lidar_zero_log": [["2026-11-17T12:01", 22.6 + 0.01 * i,
                                 150.0, 60.0]],
             "fl_bias": {"black_pei": {"PLA|0.4": -0.03 - 0.001 * i}}}
        v.update(extra)
        out.append({"time": "2026-12-%02d 10:00:00" % (i + 1,), "vars": v})
    return out


def polylines(page):
    return re.findall(r'<polyline[^>]*data-key="([^"]*)"', page)


class TestRender(unittest.TestCase):
    def test_render_minimal(self):
        page = lidar_trend.render([], {}, None)
        self.assertIn("<html", page)
        self.assertIn("no data yet", page)
        self.assertNotIn("<polyline", page)

    def test_render_series(self):
        page = lidar_trend.render(snaps(3), {}, None)
        keys = polylines(page)
        self.assertIn("lidar_x_offset", keys)
        self.assertIn("lidar_y_offset", keys)
        self.assertIn("zero", keys)
        # fl_bias: one line per plate / filament key
        self.assertIn("black_pei / PLA|0.4", keys)

    def test_render_preflight(self):
        logs = {"preflight": [
            {"date": "2026-12-0%d 09:00:00" % (i,), "ok": True,
             "temp": 40.0 + i, "coverage": 0.9} for i in range(1, 4)]}
        keys = polylines(lidar_trend.render([], logs, None))
        self.assertIn("module_temp", keys)
        self.assertIn("coverage", keys)

    def test_render_escapes(self):
        s = snaps(2)
        for x in s:
            x["vars"]["fl_bias"] = {"<b>": {"<i>PLA": -0.02}}
        logs = {"plate": [{"date": "2026-12-01 10:00:00", "reason": "<b>"}]}
        page = lidar_trend.render(s, logs, None)
        self.assertIn("&lt;b&gt;", page)
        self.assertNotIn("<b>", page)
        self.assertNotIn("<i>", page)

    def test_render_mesh(self):
        mesh = {"xs": [10.0, 20.0, 30.0], "ys": [10.0, 20.0],
                "matrix": [[0.0, 0.1, 0.2], [-0.1, None, 0.05]]}
        page = lidar_trend.render([], {}, mesh, heat_svg=_heat_svg)
        self.assertIn("<rect", page)
        # without heat_svg= it takes the service's own
        self.assertIn("<rect", lidar_trend.render([], {}, mesh))

    def test_render_bad_input(self):
        bad = [None, "x", {"time": None, "vars": "x"},
               {"time": "nonsense", "vars": {"lidar_x_offset": "x",
                                             "fl_bias": [1, 2]}},
               {"time": "2026-12-01 10:00:00",
                "vars": {"lidar_x_offset": float("nan"),
                         "lidar_zero_log": "x"}}]
        page = lidar_trend.render(bad, {"preflight": ["x", None],
                                        "soak": "x"},
                                  {"xs": "x", "ys": [], "matrix": None})
        self.assertIn("<html", page)
        self.assertIn("no data yet", page)


class TestSnapshot(unittest.TestCase):
    def test_keeps_trend_vars_drops_big(self):
        v = {"lidar_x_offset": -36.0, "lidar_zero_log": [["t", 22.6]],
             "fl_bias": {"p": {"k": -0.03}},
             "lidar_grid": {"cells": list(range(5000))}}
        snap = lidar_trend.snapshot_vars(v, 16 * 1024)
        self.assertEqual(snap["lidar_x_offset"], -36.0)
        self.assertIn("fl_bias", snap)
        self.assertIn("lidar_zero_log", snap)
        self.assertNotIn("lidar_grid", snap)
        self.assertLessEqual(len(json.dumps(snap)), 16 * 1024)

    def test_always_fits(self):
        v = dict(("lidar_v%d" % i, "x" * 400) for i in range(100))
        v["fl_bias"] = {"p": dict(("k%d" % i, 0.01) for i in range(2000))}
        snap = lidar_trend.snapshot_vars(v, 4096)
        self.assertLessEqual(len(json.dumps(snap)), 4096)


class FakeMw:
    def call(self, msg, timeout=15.0):
        return {}


MESH = {"xs": [10.0, 20.0, 30.0], "ys": [10.0, 20.0],
        "matrix": [[0.0, 0.1, 0.2], [-0.1, 0.0, 0.05]]}


class TestServiceTrendPage(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="lidar_trend_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.svc = Service(FakeMw(), self.tmp, "helper")
        self.page = os.path.join(self.tmp, "trend.html")

    def test_trend_page_printer_refused(self):
        svc = Service(FakeMw(), self.tmp, "printer")
        r = svc.handle({"cmd": "trend_page", "vars": {}, "mesh": None})
        self.assertFalse(r["ok"])
        self.assertIn("the trend page needs a helper computer", r["error"])
        self.assertFalse(os.path.exists(self.page))

    def test_trend_page_writes_file(self):
        for i in range(3):
            r = self.svc.handle({"cmd": "trend_page",
                                 "vars": {"lidar_x_offset": -36.0 + i * 0.1,
                                          "lidar_y_offset": -21.2},
                                 "mesh": MESH})
            self.assertTrue(r["ok"], r)
        with open(os.path.join(self.tmp, "trend", "vars.jsonl")) as f:
            lines = [json.loads(ln) for ln in f]
        self.assertEqual(len(lines), 3)
        self.assertEqual(lines[0]["vars"]["lidar_x_offset"], -36.0)
        self.assertIn("time", lines[0])
        with open(self.page) as f:
            page = f.read()
        self.assertIn("lidar_x_offset", polylines(page))
        self.assertIn("<rect", page)
        # mode 0640 (group k1lidar, the service's own group, may read it)
        self.assertEqual(stat.S_IMODE(os.stat(self.page).st_mode), 0o640)
        self.assertEqual([n for n in os.listdir(self.tmp)
                          if n.endswith(".tmp")], [])

    def test_trend_page_uses_trend_logs(self):
        self.svc.handle({"cmd": "trend_log", "kind": "preflight",
                         "rec": {"date": "2026-12-01 09:00:00", "ok": True,
                                 "temp": 41.0, "coverage": 0.93}})
        self.svc.handle({"cmd": "trend_log", "kind": "preflight",
                         "rec": {"date": "2026-12-02 09:00:00", "ok": True,
                                 "temp": 42.0, "coverage": 0.91}})
        self.assertTrue(self.svc.handle({"cmd": "trend_page"})["ok"])
        with open(self.page) as f:
            keys = polylines(f.read())
        self.assertIn("module_temp", keys)

    def test_trend_page_without_vars_or_mesh(self):
        # LIDAR_PREFLIGHT's old form: no snapshot, the last mesh kept
        self.svc.handle({"cmd": "trend_page", "vars": {"lidar_x_offset": 1},
                         "mesh": MESH})
        r = self.svc.handle({"cmd": "trend_page"})
        self.assertTrue(r["ok"], r)
        with open(os.path.join(self.tmp, "trend", "vars.jsonl")) as f:
            self.assertEqual(len(f.readlines()), 1)
        with open(self.page) as f:
            self.assertIn("<rect", f.read())

    def test_trend_page_bad_requests(self):
        for req in ({"vars": "x"}, {"vars": [1]}, {"mesh": "x"},
                    {"mesh": {"xs": [1, 2], "ys": [1, 2],
                              "matrix": [[0, 0]]}},
                    {"mesh": {"xs": [1, "a"], "ys": [1, 2],
                              "matrix": [[0, 0], [0, 0]]}}):
            req = dict(req, cmd="trend_page")
            self.assertFalse(self.svc.handle(req)["ok"], req)
        self.assertFalse(os.path.exists(self.page))

    def test_trend_page_big_vars_reduced(self):
        r = self.svc.handle({"cmd": "trend_page", "vars": {
            "lidar_x_offset": -36.0,
            "lidar_grid": {"cells": list(range(20000))}}})
        self.assertTrue(r["ok"], r)
        with open(os.path.join(self.tmp, "trend", "vars.jsonl")) as f:
            rec = json.loads(f.readline())
        self.assertEqual(rec["vars"], {"lidar_x_offset": -36.0})


# --- the plugin command ---------------------------------------------------
class FakeZMesh:
    def get_mesh_params(self):
        return {"min_x": 10.0, "max_x": 30.0, "x_count": 3,
                "min_y": 10.0, "max_y": 20.0, "y_count": 2}

    def get_probed_matrix(self):
        return [[0.0, 0.1, 0.2], [-0.1, 0.0, 0.05]]


SAVED = {"lidar_x_offset": -36.0, "lidar_y_offset": -21.2,
         "lidar_zero_log": [["t", 22.6, 150.0, 60.0]],
         "fl_bias": {"black_pei": {"PLA|0.4": -0.03}},
         "lidar_timing": {"direct": {"0": [0.2, 0.1, 0.05]}},
         "sw_x": 1, "nozzle_diameter": 0.4, "first_layer_x": 3}


class TestTrendCommand(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar(saved=dict(SAVED))
        self.printer.lookup_object("bed_mesh").mesh = FakeZMesh()
        self.gcode = self.printer.lookup_object("gcode")

    def reqs(self):
        return [c[0][0] for c in self.lidar._svc.calls
                if c[0][0].get("cmd") == "trend_page"]

    def test_registered(self):
        self.assertIn("LIDAR_TREND", self.gcode.commands)

    def test_cmd_payload_filtered(self):
        run_command(self.printer, "LIDAR_TREND")
        req = self.reqs()[0]
        self.assertNotIn("sw_x", req["vars"])
        self.assertNotIn("nozzle_diameter", req["vars"])
        self.assertNotIn("first_layer_x", req["vars"])
        for k in ("lidar_x_offset", "lidar_zero_log", "fl_bias",
                  "lidar_timing"):
            self.assertIn(k, req["vars"])
        self.assertEqual(req["mesh"], {
            "xs": [10.0, 20.0, 30.0], "ys": [10.0, 20.0],
            "matrix": [[0.0, 0.1, 0.2], [-0.1, 0.0, 0.05]]})
        self.assertIn("trend", "\n".join(self.gcode.responses).lower())

    def test_cmd_payload_capped(self):
        big = dict(SAVED, lidar_timing={"x": "y" * 300000})
        self.lidar, self.printer = make_lidar(saved=big)
        run_command(self.printer, "LIDAR_TREND")
        req = [c[0][0] for c in self.lidar._svc.calls
               if c[0][0].get("cmd") == "trend_page"][0]
        self.assertNotIn("lidar_timing", req["vars"])
        self.assertIn("lidar_x_offset", req["vars"])
        self.assertLessEqual(len(json.dumps(req)), 256 * 1024)
        self.assertIsNone(req["mesh"])

    def test_cmd_payload_capped_without_timing(self):
        big = dict(SAVED, lidar_grid={"x": "y" * 300000})
        self.lidar, self.printer = make_lidar(saved=big)
        run_command(self.printer, "LIDAR_TREND")
        req = [c[0][0] for c in self.lidar._svc.calls
               if c[0][0].get("cmd") == "trend_page"][0]
        self.assertNotIn("lidar_grid", req["vars"])
        self.assertLessEqual(len(json.dumps(req)), 256 * 1024)

    def test_cmd_no_service(self):
        self.lidar.service = None
        with self.assertRaises(command_error):
            run_command(self.printer, "LIDAR_TREND")

    def test_cmd_service_refusal_is_error(self):
        self.lidar._svc = Recorder(raises=command_error(
            "LiDAR service: the trend page needs a helper computer"))
        with self.assertRaises(command_error) as cm:
            run_command(self.printer, "LIDAR_TREND")
        self.assertIn("needs a helper computer", str(cm.exception))

    def test_preflight_sends_payload(self):
        run_command(self.printer, "LIDAR_PREFLIGHT")
        req = self.reqs()[-1]
        self.assertIn("lidar_x_offset", req["vars"])
        self.assertNotIn("sw_x", req["vars"])


if __name__ == "__main__":
    unittest.main()
