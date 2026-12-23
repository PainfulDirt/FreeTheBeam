"""LiDAR service (helper/lidar_service.py): bounded SKEW_SCAN memory (L3),
the flow-band files tied to their calibration job (L12), the request line
limit and deny by default (L5), trend_log. Ported from the development K1
Max's tests (2026-12-21). Run from the repo root:

    python3 -m unittest discover -s helper/tests -p 'test_lidar_service.py'
"""
import array
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
# the service, lidar.py, and the plugin fixture (klipper/tests)
sys.path[:0] = [os.path.join(HERE, ".."),
                os.path.join(HERE, "..", "..", "klipper"),
                os.path.join(HERE, "..", "..", "klipper", "tests")]
import lidar  # noqa: E402
from lidar_service import Service  # noqa: E402


class FakeMw:
    """cx_ai_middleware: every call answers {} and is recorded."""

    def __init__(self):
        self.calls = []

    def call(self, msg, timeout=15.0):
        self.calls.append(msg)
        return {}


def _row(d=30.0):
    return array.array("f", [d]) * lidar.NBINS


def _scan(x=100.0, ys=(50.0,), rows=None):
    """An ended scan as the service keeps it."""
    rows = rows if rows is not None else [_row() for _ in ys]
    return {"x": x, "z": 3.0, "x_dir": -1.0, "ys": list(ys), "rows": rows,
            "raw": None, "gen": 0, "job": None}


def _rectangle_strips():
    """Three dwell strips over a 1 mm high, 20 x 20 mm part at X100-120
    Y50-70 (plate 30 mm away, top 29 mm), rows 0.4 mm apart."""
    strips = []
    ys = [round(40.0 + 0.4 * i, 4) for i in range(101)]
    for sx in (96.0, 110.0, 124.0):
        rows = []
        for y in ys:
            r = []
            for b in range(lidar.NBINS):
                x = sx - lidar.bin_center(b)        # x_dir -1
                top = 100.0 <= x <= 120.0 and 50.0 <= y <= 70.0
                r.append(29.0 if top else 30.0)
            rows.append(r)
        strips.append((sx, ys, rows))
    return strips


class _ServiceCase(unittest.TestCase):
    profile = "helper"

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="lidar_svc_test_")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.mw = FakeMw()
        self.svc = Service(mw=self.mw, data_dir=self.dir,
                           profile=self.profile)


class TestSkewMemory(_ServiceCase):
    """SKEW_SCAN rows as float32 arrays, rows and sets capped (L3)."""

    def _strip(self, sk, scan="s", first=False):
        return self.svc.handle({"cmd": "skew_strip", "sk": sk, "scan": scan,
                                "first": first})

    def test_skew_rows_stored_as_float_arrays(self):
        self.svc.scans["s"] = _scan(ys=(50.0, 50.4),
                                    rows=[list(_row()), _row()])
        self.assertTrue(self._strip("sk1", first=True)["ok"])
        self.assertTrue(self._strip("sk1")["ok"])
        strips = self.svc.skew["sk1"]
        self.assertEqual(len(strips), 2)
        for x, ys, rows in strips:
            self.assertEqual(len(rows), 2)
            for r in rows:
                self.assertIsInstance(r, array.array)
                self.assertEqual(r.typecode, "f")
                self.assertEqual(len(r), lidar.NBINS)

    def test_skew_rows_capped(self):
        self.assertEqual(Service.SKEW_MAX_ROWS, 2000)
        self.svc.scans["big"] = _scan(ys=[50.0 + 0.1 * i
                                          for i in range(1500)],
                                      rows=[_row()] * 1500)
        self.assertTrue(self._strip("sk1", scan="big", first=True)["ok"])
        res = self._strip("sk1", scan="big")
        self.assertFalse(res["ok"])
        self.assertIn("too many rows", res["error"])
        # the set is dropped: nothing left to analyse
        self.assertNotIn("sk1", self.svc.skew)

    def test_skew_rows_capped_single_strip(self):
        self.svc.scans["big"] = _scan(ys=[50.0 + 0.1 * i
                                          for i in range(2001)],
                                      rows=[_row()] * 2001)
        res = self._strip("sk1", scan="big", first=True)
        self.assertFalse(res["ok"])
        self.assertIn("too many rows", res["error"])

    def test_skew_sets_capped(self):
        self.assertEqual(Service.SKEW_MAX_SETS, 4)
        self.svc.scans["s"] = _scan()
        for i in range(5):
            self.assertTrue(self._strip("sk%d" % i, first=True)["ok"])
        self.assertEqual(sorted(self.svc.skew), ["sk1", "sk2", "sk3", "sk4"])
        # more strips of a set that is already here do not evict
        self.assertTrue(self._strip("sk2")["ok"])
        self.assertEqual(len(self.svc.skew), 4)
        self.assertEqual(len(self.svc.skew["sk2"]), 2)

    def test_skew_measure_accepts_arrays(self):
        strips = _rectangle_strips()
        arrays = [(sx, ys, [array.array("f", r) for r in rows])
                  for sx, ys, rows in strips]
        want = lidar.skew_measure(strips, -1.0)
        self.assertEqual(lidar.skew_measure(arrays, -1.0), want)
        # and through the service (skew_strip, skew_analyze)
        for i, (sx, ys, rows) in enumerate(arrays):
            self.svc.scans["r%d" % i] = _scan(x=sx, ys=ys, rows=rows)
            self.assertTrue(self._strip("rect", scan="r%d" % i,
                                        first=(i == 0))["ok"])
        res = self.svc.handle({"cmd": "skew_analyze", "sk": "rect",
                               "x_dir": -1.0})
        self.assertTrue(res["ok"])
        self.assertEqual(res["result"], want)


def _write_raw(data_dir, name, hdr, rows=()):
    with open(os.path.join(data_dir, name + ".raw.jsonl"), "w") as f:
        f.write(json.dumps(hdr) + "\n")
        for r in rows:
            f.write(json.dumps(r) + "\n")


_TEST = {"strips": [{"name": "pf_band1", "x": 100.0}],
         "flow": {"bands": [{"name": "B1", "flow": 1.0}]}}


class TestBandJob(_ServiceCase):
    """The flow check reads only band files of its own job (L12)."""

    def test_begin_writes_job_into_raw_header(self):
        self.svc.handle({"cmd": "begin", "name": "pf_band1", "x": 100.0,
                         "z": 3.0, "x_dir": -1.0, "x_offset": -36.0,
                         "y_offset": -21.2, "job": "A"})
        self.svc.handle({"cmd": "end", "name": "pf_band1"})
        with open(os.path.join(self.dir, "pf_band1.raw.jsonl")) as f:
            hdr = json.loads(f.readline())
        self.assertEqual(hdr["job"], "A")
        self.assertEqual(hdr["x"], 100.0)

    def test_begin_without_job_writes_none(self):
        self.svc.handle({"cmd": "begin", "name": "m1", "x": 100.0,
                         "z": 3.0, "x_dir": -1.0, "x_offset": -36.0,
                         "y_offset": -21.2})
        self.svc.handle({"cmd": "end", "name": "m1"})
        with open(os.path.join(self.dir, "m1.raw.jsonl")) as f:
            self.assertIsNone(json.loads(f.readline())["job"])

    def test_bands_other_job_refused(self):
        # files left by job A (the service restarted since: nothing in
        # memory), analysed for job B
        hdr = {"x": 100.0, "z": 3.0, "x_dir": -1.0, "x_offset": -36.0,
               "y_offset": -21.2, "job": "A"}
        _write_raw(self.dir, "pf_band1", hdr)
        _write_raw(self.dir, "pf_band1_after", hdr)
        res = self.svc._bands_lidar(_TEST, "B")
        self.assertFalse(res["ok"])
        self.assertIn("another job", res["reason"])

    def test_bands_file_without_job_refused(self):
        hdr = {"x": 100.0, "z": 3.0, "x_dir": -1.0, "x_offset": -36.0,
               "y_offset": -21.2}
        _write_raw(self.dir, "pf_band1", hdr)
        _write_raw(self.dir, "pf_band1_after", hdr)
        res = self.svc._bands_lidar(_TEST, "B")
        self.assertFalse(res["ok"])
        self.assertIn("another job", res["reason"])

    def test_bands_missing_file(self):
        res = self.svc._bands_lidar(_TEST, "B")
        self.assertFalse(res["ok"])
        self.assertIn("missing", res["reason"])


class TestBandJobLocal(_ServiceCase):
    profile = "printer"

    def test_bands_printer_profile_needs_a_helper(self):
        res = self.svc._bands_lidar(_TEST, "B")
        self.assertFalse(res["ok"])
        self.assertEqual(res["reason"],
                         "flow check needs a helper computer (raw captures)")


class TestScanDwellJob(unittest.TestCase):
    """lidar.py sends the calibration job with the band and PA strips, so
    the service can tie their files to it."""

    def test_pf_strips_send_job(self):
        from lidar_fixture import Recorder, make_lidar
        lx, printer = make_lidar()
        lx._scan_dwell = Recorder(result=(0, 0.0, 0))
        lx._pf_strips({"job": "J1", "strips": [
            {"name": "pf_band1", "x": 100.0, "y0": 50.0, "y1": 60.0}]},
            "_after")
        args, kwargs = lx._scan_dwell.calls[0]
        self.assertEqual(args[0], "pf_band1_after")
        self.assertEqual(kwargs.get("job"), "J1")

    def test_scan_dwell_begin_carries_job(self):
        from lidar_fixture import Recorder, command_error, make_lidar
        lx, printer = make_lidar()
        printer.add_object("mcu", object())
        lx._toolhead_trapq = lambda: None
        lx._job_exposure = lambda: None

        def svc(req, timeout=30.0):
            if req.get("cmd") == "begin":
                raise command_error("stop here")
            return {"ok": True}
        lx._svc = Recorder(fn=svc)
        for job in ("J1", None):
            with self.assertRaises(command_error):
                lx._scan_dwell("s", 100.0, 50.0, 60.0, 1.0, 3.0, job=job)
            begin = [c[0][0] for c in lx._svc.calls
                     if c[0][0].get("cmd") == "begin"][-1]
            if job is None:
                self.assertNotIn("job", begin)
            else:
                self.assertEqual(begin["job"], job)


class TestHardening(unittest.TestCase):
    """L5: request line limit, deny by default."""

    def test_iter_lines_limit(self):
        import io
        import lidar_service
        with self.assertRaises(lidar_service.LineTooLong):
            list(lidar_service.iter_lines(io.BytesIO(b"x" * 20), limit=10))
        self.assertTrue(issubclass(lidar_service.LineTooLong, ValueError))
        self.assertEqual(lidar_service.LINE_LIMIT, 4 * 1024 * 1024)

    def test_iter_lines_within_limit(self):
        import io
        import lidar_service
        lines = list(lidar_service.iter_lines(
            io.BytesIO(b"123456789\nab\ncd"), limit=10))
        self.assertEqual(lines, [b"123456789\n", b"ab\n", b"cd"])

    def test_handler_answers_line_too_long(self):
        import io
        import lidar_service
        h = object.__new__(lidar_service.Handler)
        h.server = type("S", (), {"allow": set(["1.2.3.4"]), "svc": None})()
        h.client_address = ("1.2.3.4", 5)
        h.connection = type("C", (), {"setsockopt": lambda *a: None})()
        h.rfile = io.BytesIO(b"{" + b"x" * 64)
        h.wfile = io.BytesIO()
        old = lidar_service.LINE_LIMIT
        lidar_service.LINE_LIMIT = 16
        try:
            h.handle()
        finally:
            lidar_service.LINE_LIMIT = old
        rep = json.loads(h.wfile.getvalue().decode())
        self.assertEqual(rep, {"ok": False,
                               "error": "request line over 4 MB"})

    def test_handler_refuses_unlisted_client(self):
        import io
        import lidar_service
        h = object.__new__(lidar_service.Handler)
        h.server = type("S", (), {"allow": set(["1.2.3.4"]), "svc": None})()
        h.client_address = ("5.6.7.8", 5)
        h.rfile = io.BytesIO(b'{"cmd": "ping"}\n')
        h.wfile = io.BytesIO()
        h.handle()
        self.assertEqual(h.wfile.getvalue(), b"")

    def test_cli_requires_allow(self):
        import contextlib
        import io
        import lidar_service
        for drv in (["--printer", "x:1"], ["--socket", "/tmp/x"]):
            with contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as cm:
                    lidar_service.parse_args(drv + ["--listen",
                                                    "127.0.0.1:0"])
            self.assertEqual(cm.exception.code, 2)

    def test_cli_allow_any(self):
        import lidar_service
        a = lidar_service.parse_args(["--printer", "x:1", "--listen",
                                      "127.0.0.1:0", "--allow-any"])
        self.assertTrue(a.allow_any)
        a = lidar_service.parse_args(["--printer", "x:1", "--allow",
                                      "printer.local"])
        self.assertEqual(a.allow, ["printer.local"])
        self.assertFalse(a.allow_any)
        self.assertEqual(a.listen, "127.0.0.1:7131")


class TestTrendLogService(unittest.TestCase):
    """trend_log: one JSON line per record in trend/<kind>.jsonl (the
    records of LIDAR_PREFLIGHT and the print checks)."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="lidar_trend_test_")
        self.addCleanup(shutil.rmtree, self.dir, True)

        class Mw:
            def call(self, msg, timeout=15.0):
                return {}
        self.svc = Service(mw=Mw(), data_dir=self.dir)

    def _path(self, kind):
        return os.path.join(self.dir, "trend", kind + ".jsonl")

    def test_trend_log_whitelist(self):
        res = self.svc.handle({"cmd": "trend_log", "kind": "../x",
                               "rec": {"a": 1}})
        self.assertFalse(res["ok"])
        self.assertFalse(os.path.exists(os.path.join(self.dir, "x.jsonl")))
        res = self.svc.handle({"cmd": "trend_log", "kind": "soak",
                               "rec": {"a": 1}})
        self.assertTrue(res["ok"])
        with open(self._path("soak")) as f:
            lines = f.read().splitlines()
        self.assertEqual(len(lines), 1)
        self.assertEqual(json.loads(lines[0])["a"], 1)

    def test_trend_log_kinds(self):
        for k in ("preflight", "soak", "plate", "purge", "layer", "vars"):
            self.assertTrue(self.svc.handle({"cmd": "trend_log", "kind": k,
                                             "rec": {}})["ok"], k)

    def test_trend_log_record_too_big(self):
        res = self.svc.handle({"cmd": "trend_log", "kind": "soak",
                               "rec": {"a": "x" * 17000}})
        self.assertFalse(res["ok"])
        self.assertFalse(os.path.exists(self._path("soak")))

    def test_trend_log_record_not_a_dict(self):
        res = self.svc.handle({"cmd": "trend_log", "kind": "soak",
                               "rec": [1, 2]})
        self.assertFalse(res["ok"])

    def test_trend_log_file_halved(self):
        os.makedirs(os.path.join(self.dir, "trend"))
        line = json.dumps({"pad": "y" * 1000}) + "\n"
        n = (1024 * 1024) // len(line) + 2
        with open(self._path("layer"), "w") as f:
            for i in range(n):
                f.write(json.dumps({"i": i, "pad": "y" * 1000}) + "\n")
        res = self.svc.handle({"cmd": "trend_log", "kind": "layer",
                               "rec": {"i": "last"}})
        self.assertTrue(res["ok"])
        size = os.path.getsize(self._path("layer"))
        self.assertLess(size, 0.6 * 1024 * 1024)
        self.assertGreater(size, 0.4 * 1024 * 1024)
        with open(self._path("layer")) as f:
            recs = [json.loads(x) for x in f.read().splitlines()]
        # the newest kept, the oldest gone, whole lines only
        self.assertEqual(recs[-1]["i"], "last")
        self.assertNotEqual(recs[0]["i"], 0)
        self.assertGreater(recs[0]["i"], n // 3)


if __name__ == "__main__":
    unittest.main()
