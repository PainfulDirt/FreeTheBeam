"""LIDAR_XY_CHECK's requests in the helper service (xy_begin, xy_photo,
xy_exposure, xy_finish). Needs numpy and PIL. Run from the repo root:

    python3 -m unittest discover -s helper/tests -p 'test_xy_service.py'
"""
import base64
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."),
                os.path.join(HERE, "..", "..", "klipper")]  # lidar.py
from lidar_service import Service  # noqa: E402

try:
    import numpy as np
    import PIL
except ImportError:
    np = PIL = None

FIX = os.path.join(HERE, "fixtures", "xy")


class PhotoMw:
    """The driver: answers ir_photo with the queued pictures."""

    def __init__(self):
        self.calls, self.queue = [], []

    def call(self, msg, timeout=15.0):
        self.calls.append(msg)
        if not self.queue:
            return {"result": {"code": 5}}
        with open(os.path.join(FIX, self.queue.pop(0)), "rb") as f:
            return {"result": {"code": 0, "jpeg": base64.b64encode(
                f.read()).decode(), "intr": [1, 2]}}


@unittest.skipIf(np is None, "no numpy or PIL")
class TestXyService(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="lidar_xy_test_")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.mw = PhotoMw()
        self.svc = Service(mw=self.mw, data_dir=self.dir, profile="helper")
        with open(os.path.join(FIX, "track_a.json")) as f:
            self.track = json.load(f)
        self.addCleanup(lambda: self.svc.xy and self.svc.xy.close())

    def ask(self, cmd, **kw):
        return self.svc.handle(dict(kw, cmd=cmd))

    def begin(self, job="xy_20261231-120000", motor="A"):
        r = self.ask("xy_begin", job=job, diagonal=True, rows=[{
            "motor": motor, "stepper": "stepper_x", "label": "X+Y",
            "k": math.sqrt(2.0), "belt": self.track["belt"], "period": 40.0,
            "step": 3.0}])
        self.assertTrue(r["ok"], r)
        return job

    def photo(self, job, kind, i, name, **kw):
        return self.ask("xy_photo", job=job, kind=kind, row=0, i=i, name=name,
                        x=1.0, y=2.0, z=3.0, light=1, laser=0,
                        **dict({"exposure": 2000}, **kw))

    def full(self, job, change=0.0):
        """A run of the real track without its 113 photos."""
        self.begin(job)
        sh = [list(s) for s in self.track["shifts"]]
        sh[30][0] += change
        sh[36][0] -= change
        self.svc.xy.shifts[0] = [tuple(s) for s in sh]
        return self.ask("xy_finish", job=job)

    def test_photos_are_matched_and_kept_with_the_job(self):
        job = self.begin()
        self.mw.queue = ["plate_1.jpg", "plate_2.jpg"]
        for i in (0, 1):
            self.assertTrue(self.photo(job, "test", i, "t%d" % i)["ok"])
        r = self.ask("xy_exposure", job=job)
        self.assertEqual((r["ok"], r["exposure"]), (True, 2000), r)
        self.mw.queue = ["plate_1.jpg", "plate_2.jpg", "plate_1.jpg"]
        self.assertTrue(self.photo(job, "fwd", 0, "f0")["ok"])
        self.assertTrue(self.photo(job, "fwd", 1, "f1")["ok"])
        r = self.photo(job, "rev", 0, "r0")
        self.assertTrue(r["ok"])
        self.assertIsInstance(r["waiting"], int)
        self.svc.xy._q.join()
        self.assertIsNone(self.svc.xy.error)
        self.assertIsNotNone(self.svc.xy.shifts[0][0])
        self.assertEqual(self.svc.xy.rev[0][0][0], 0)
        self.assertEqual(self.mw.calls[-1]["light"], 1)
        self.assertEqual(self.mw.calls[-1]["laser"], 0)

    def test_finish_reports_stores_and_cleans_up(self):
        r = self.full("xy_20261231-120000")
        self.assertTrue(r["ok"], r)
        self.assertIn("1 spot, 0.0", r["lines"][0])
        self.assertIn("X+Y 289", r["lines"][0])
        self.assertNotIn("belt", r["results"][0])    # short for Klipper
        self.assertIsNone(self.svc.xy)
        with open(r["json"]) as f:
            self.assertEqual(len(json.load(f)["results"][0]["belt"]), 113)
        with open(r["html"]) as f:
            self.assertIn("<svg", f.read())
        json.dumps(r)

    def test_only_the_job_s_own_photos_go(self):
        base = os.path.join(self.dir, "photos")
        for d in ("xy1", "pf_1", "xykeep_20261231-110000",
                  "xy_20261231-100000"):
            os.makedirs(os.path.join(base, d))
            open(os.path.join(base, d, "a.jpg"), "w").close()
        job = self.begin()
        self.mw.queue = ["plate_1.jpg"]
        self.photo(job, "fwd", 0, "f0")
        self.assertIn(job, os.listdir(base))
        self.svc.xy.shifts[0] = [tuple(s) for s in self.track["shifts"]]
        self.assertTrue(self.ask("xy_finish", job=job)["ok"])
        self.assertEqual(sorted(os.listdir(base)),
                         ["pf_1", "xy1", "xykeep_20261231-110000"])
        self.assertTrue(os.path.exists(os.path.join(base, "xy1", "a.jpg")))

    def test_compares_with_the_newest_earlier_run_of_the_motor(self):
        d = os.path.join(self.dir, "xycheck")
        first = self.full("xy_20261231-120000")
        self.assertNotIn("20", first["lines"][0].split("noise")[1])
        os.rename(first["json"], os.path.join(d, "xy-20261230-080000.json"))
        with open(os.path.join(d, "xy-20261231-000000.json"), "w") as f:
            f.write("{broken")
        r = self.full("xy_20261231-130000")
        self.assertIn("same as on 20", r["lines"][0])
        r = self.full("xy_20261231-140000", change=12.0)
        self.assertIn("changed since 20", r["lines"][0])

    def test_unknown_job_and_failed_photo(self):
        r = self.photo("xy_20261231-120000", "fwd", 0, "f0")
        self.assertFalse(r["ok"])
        self.assertIn("no XY check", r["error"])
        self.assertEqual(self.mw.calls, [])
        job = self.begin()
        r = self.photo(job, "fwd", 0, "f0")
        self.assertFalse(r["ok"])
        self.assertIn("code 5", r["error"])
        self.mw.queue = ["plate_1.jpg"]              # the plugin's retry
        self.assertTrue(self.photo(job, "fwd", 0, "f0")["ok"])
        self.mw.queue = ["plate_1.jpg"]
        self.assertFalse(self.photo(job, "fwd", 500, "f500")["ok"])

    def test_no_texture_and_a_broken_matcher_are_reported(self):
        job = self.begin()
        r = self.ask("xy_exposure", job=job)
        self.assertFalse(r["ok"])
        self.assertIn("too little texture", r["error"])
        self.svc.xy.error = "ValueError: boom"
        self.mw.queue = ["plate_1.jpg"]
        r = self.photo(job, "fwd", 0, "f0")
        self.assertEqual((r["ok"], r["error"]), (False, "ValueError: boom"))
        self.assertFalse(self.ask("xy_finish", job=job)["ok"])

    def test_not_on_the_printer(self):
        svc = Service(mw=self.mw, data_dir=self.dir, profile="printer")
        r = svc.handle({"cmd": "xy_begin", "job": "x", "rows": [],
                        "diagonal": True})
        self.assertFalse(r["ok"])
        self.assertIn("helper computer only", r["error"])


if __name__ == "__main__":
    unittest.main()
