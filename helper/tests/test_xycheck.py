"""LIDAR_XY_CHECK's calculation (helper/lidar_xycheck.py). Needs numpy; the
two real photos also need PIL. Run from the repo root:

    python3 -m unittest discover -s helper/tests -p 'test_xycheck.py'
"""
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."),
                os.path.join(HERE, "..", "..", "klipper")]  # lidar.py

try:
    import numpy as np
    import lidar_xycheck as X
except ImportError:
    np = X = None
try:
    import PIL
except ImportError:
    PIL = None

FIX = os.path.join(HERE, "fixtures", "xy")
K = math.sqrt(2.0)


def row(belt, motor="A", label="X+Y", k=K, period=40.0):
    return {"motor": motor, "label": label, "k": k, "belt": list(belt),
            "period": period, "step": 3.0, "stepper": "stepper_x"}


def track(belt, along, across=None, k=K, scale=52.0, turn=0.3):
    """The shifts (px) a head makes that is off by along / across (um of
    belt) at each photo; turn = the row's direction in the picture."""
    u = np.array(belt)
    s = (u - u[0]) / k + np.array(along) / 1000.0 / k
    c = (np.zeros(len(u)) if across is None else np.array(across)) / 1000 / k
    t = np.array([math.cos(turn), math.sin(turn)])
    pos = (s[:, None] * t + c[:, None] * np.array([-t[1], t[0]])) * scale
    return [tuple(d) for d in np.diff(pos, axis=0)], t


@unittest.skipIf(np is None, "no numpy")
class TestVerdict(unittest.TestCase):
    def setUp(self):
        self.u = 100.0 + np.arange(113) * 3.0 * K
        rng = np.random.default_rng(3)
        self.noise = rng.normal(0, 4.0, 113), rng.normal(0, 4.0, 113)

    def judge(self, along=0.0, across=0.0, rev=(), **kw):
        sh, t = track(self.u, along + self.noise[0], across + self.noise[1],
                      **kw)
        return X.analyse(row(self.u), sh, rev), t

    def dip(self, at, depth, wide=8.0):
        return depth * np.exp(-0.5 * ((self.u - at) / wide) ** 2)

    def test_quiet_motor(self):
        r, _ = self.judge()
        self.assertTrue(r["ok"], r.get("why"))
        self.assertEqual(r["spots"], [])
        self.assertLess(r["noise"], 7.0)
        self.assertLess(r["pulley"], 3.0)
        self.assertIn("no bad spot, even within 0.0", X.line(r))

    def test_spot_place_and_depth(self):
        for turn in (0.3, 0.3 + math.pi / 2, 3.6, 5.2):  # any mounting
            r, _ = self.judge(self.dip(330.0, -80.0), turn=turn)
            self.assertEqual(len(r["spots"]), 1)
            self.assertAlmostEqual(r["spots"][0]["at"], 330.0, delta=3.0)
            self.assertAlmostEqual(r["spots"][0]["depth"], -80.0, delta=14.0)
        self.assertRegex(X.line(r), r"1 spot, 0\.0[789] mm at X\+Y 3(29|3[01])")

    def test_ripple_is_no_spot(self):
        # the first live run (2027-01-01): a wave every ~40 mm all along the
        # row, a few of its tops just over the limit, called 3 belt spots
        swell = 1.0 + 0.3 * np.sin(2 * np.pi * self.u / 210.0)
        wave = 28.0 * swell * np.sin(2 * np.pi * self.u / 39.0)
        r, _ = self.judge(wave)
        self.assertEqual(r["spots"], [])
        self.assertGreater(r["even"], r["limit"])
        self.assertIn("no bad spot, even within 0.0%.0f mm" % r["even"],
                      X.line(r))
        # a real dip stands out of half that wave
        r, _ = self.judge(0.5 * wave + self.dip(330.0, -90.0))
        self.assertEqual([round(s["at"], -1) for s in r["spots"]], [330.0])
        self.assertLess(r["even"], 30.0)
        self.assertRegex(X.line(r), r"1 spot, .* elsewhere even within 0\.0")

    def test_one_photo_is_no_spot(self):
        v = np.zeros(113)
        v[60] = 90.0
        self.assertEqual(self.judge(v)[0]["spots"], [])

    def test_two_spots_deepest_first(self):
        r, _ = self.judge(self.dip(200.0, 60.0) + self.dip(430.0, -110.0))
        self.assertEqual([round(s["at"], -1) for s in r["spots"]],
                         [430.0, 200.0])
        self.assertIn("2 spots, ", X.line(r))

    def test_pulley_sine_beside_a_spot(self):
        wave = 20.0 * np.sin(2 * np.pi * self.u / 40.0 + 1.0)
        r, _ = self.judge(wave + self.dip(330.0, -90.0))
        self.assertAlmostEqual(r["pulley"], 20.0, delta=4.0)

    def test_pulley_verdict(self):
        for um, text in ((10.0, ": fine"), (30.0, "runs out of true")):
            r, _ = self.judge(um * np.sin(2 * math.pi * self.u / 40.0))
            self.assertIn(text, X.line(r))

    def test_slow_error_is_not_reported(self):
        # +-100 um arc over the whole row = the camera height (X beam twist)
        z = (self.u - self.u.mean()) / np.ptp(self.u) * 2
        self.assertEqual(self.judge(100.0 * z ** 2)[0]["spots"], [])

    def test_direction(self):
        px = 52.0 / K / 1000.0          # px per um of belt
        _, t = self.judge()
        rev = [(i, tuple(t * (80.0 + d) * px)) for i, d in (
            (5, 0), (30, 6), (60, -6), (90, 2))] + [(100, None)]
        r, _ = self.judge(rev=rev)
        self.assertAlmostEqual(r["direction"]["um"], 80.0, delta=5.0)
        self.assertEqual(r["direction"]["n"], 4)
        self.assertIn("other direction 0.08 mm", X.line(r))
        self.assertIsNone(self.judge(rev=rev[:2])[0]["direction"])

    def test_loud_plate_gives_no_verdict(self):
        rng = np.random.default_rng(5)
        r, _ = self.judge(across=rng.normal(0, 25.0, 113))
        self.assertFalse(r["ok"])
        self.assertIn("no verdict: the noise is 0.0", X.line(r))

    def test_unmatched_photos(self):
        sh, _ = track(self.u, self.noise[0] + self.dip(330.0, -80.0),
                      self.noise[1])
        few = list(sh)
        for i in (10, 40, 95):
            few[i] = None
        r = X.analyse(row(self.u), few)
        self.assertTrue(r["ok"])
        self.assertEqual((r["bad"], len(r["spots"])), (3, 1))
        many = [None if i % 9 == 0 else s for i, s in enumerate(sh)]
        r = X.analyse(row(self.u), many)
        self.assertFalse(r["ok"])
        self.assertIn("13 of 112 photos did not match", X.line(r))
        r = X.analyse(row(self.u), [None] * 112)
        self.assertFalse(r["ok"])
        self.assertIn("112 of 112", X.line(r))

    def test_real_track_of_2026_12_31(self):
        with open(os.path.join(FIX, "track_a.json")) as f:
            d = json.load(f)
        r = X.analyse(row(d["belt"]), [tuple(s) for s in d["shifts"]])
        self.assertTrue(r["ok"])
        self.assertEqual(len(r["spots"]), 1)
        self.assertAlmostEqual(r["spots"][0]["at"], 289.0, delta=5.0)
        self.assertAlmostEqual(r["spots"][0]["depth"], -85.0, delta=15.0)
        self.assertAlmostEqual(r["pulley"], 9.0, delta=3.0)
        self.assertAlmostEqual(r["noise"], 5.0, delta=2.0)


@unittest.skipIf(np is None, "no numpy")
class TestCompareAndPage(unittest.TestCase):
    def res(self, seed=1, spot=-80.0, start=100.0, n=113):
        u = start + np.arange(n) * 3.0 * K
        rng = np.random.default_rng(seed)
        sh, _ = track(u, spot * np.exp(-0.5 * ((u - 330) / 8.0) ** 2)
                      + rng.normal(0, 3.0, n), rng.normal(0, 3.0, n))
        return X.analyse(row(u), sh)

    def test_same_and_changed(self):
        now, old = self.res(1), dict(self.res(2, start=102.0),
                                     date="2026-12-31 10:00")
        c = X.compare(now, old)
        self.assertTrue(c["same"], c)
        now["before"] = c
        self.assertIn("same as on 2026-12-31 10:00", X.line(now))
        fixed = self.res(3, spot=0.0)
        fixed["before"] = X.compare(fixed, old)
        self.assertFalse(fixed["before"]["same"])
        self.assertAlmostEqual(fixed["before"]["at"], 330.0, delta=6.0)
        self.assertRegex(X.line(fixed), r"changed since 2026-12-31 10:00 by"
                         r" up to 0\.0\d mm at X\+Y 3[23]\d")

    def test_nothing_to_compare(self):
        now = self.res()
        self.assertIsNone(X.compare(now, None))
        self.assertIsNone(X.compare(now, dict(self.res(), ok=False)))
        self.assertIsNone(X.compare(now, dict(self.res(), label="X-Y")))
        self.assertIsNone(X.compare(now, self.res(start=450.0, n=60)))

    def test_page(self):
        a = self.res()
        b = dict(X.analyse(row([1.0, 5.0, 9.0], "B", "X-Y"), [None, None]))
        old = dict(self.res(2), date="2026-12-30 <b>")
        t = X.page({"date": "2026-12-31 15:00", "results": [a, b]}, {"A": old})
        self.assertEqual(t.count("<svg"), 1)
        self.assertEqual(t.count('class="old"'), 1)
        self.assertIn("Motor B", t)
        self.assertIn("no verdict", t)
        self.assertIn("2026-12-30 &lt;b&gt;", t)
        self.assertNotIn("nan", t.lower().replace("nance", ""))


def turned(img, q):
    return np.ascontiguousarray(np.rot90(img, q))


@unittest.skipIf(np is None or PIL is None, "no numpy / PIL")
class TestPhotos(unittest.TestCase):
    """Neighbouring photos of the K1 Max's textured PEI (cut-outs), 3 mm
    apart on the diagonal."""

    @classmethod
    def setUpClass(cls):
        cls.raw = [X.load(os.path.join(FIX, n)) for n in (
            "plate_1.jpg", "plate_2.jpg", "plate_3.jpg")]

    def test_match_however_the_module_is_mounted(self):
        px = 3.0 / X.MM_PX
        for q in range(4):
            a, b = (X.prepare(turned(i, q)) for i in self.raw[:2])
            m = X.first_shift(a, b, px, True)
            self.assertIsNotNone(m, q)
            self.assertGreaterEqual(m["n"], X.GOOD_TILES)
            self.assertAlmostEqual(math.hypot(*m["d"]), px, delta=4.0)

    def test_job(self):
        paths = dict(("p%d" % i, im) for i, im in enumerate(self.raw))
        belt = [300.0 + 3 * K * i for i in range(3)]
        job = X.Job("t", [row(belt)], True, loader=paths.__getitem__)
        for e in (2000, 4000):
            job.test(e, 0, "p0")
            job.test(e, 1, "p1")
        self.assertEqual(job.exposure()["exposure"], 2000)
        for i in range(3):
            job.add(0, "fwd", i, "p%d" % i)
        job.add(0, "rev", 1, "p1")
        job._q.join()
        self.assertIsNone(job.error)
        self.assertTrue(all(job.shifts[0]))
        i, d = job.rev[0][0]
        self.assertEqual(i, 1)
        self.assertLess(math.hypot(*d), 0.01)
        with self.assertRaises(ValueError):
            job.add(0, "fwd", 3, "p0")
        res = job.finish()
        self.assertFalse(res[0]["ok"])          # three photos are no row

    def test_blank_plate_has_no_exposure(self):
        blank = np.full((700, 900), 40.0, np.float32)
        job = X.Job("t", [row([0.0, 4.0])], True, loader=lambda p: blank)
        job.test(2000, 0, "a")
        job.test(2000, 1, "b")
        with self.assertRaisesRegex(ValueError, "too little texture"):
            job.exposure()
        job.close()

    def test_unreadable_photo_is_reported(self):
        def broken(path):
            raise OSError("truncated")
        job = X.Job("t", [row([0.0, 4.0, 8.0])], True, loader=broken)
        job.add(0, "fwd", 0, "a")
        job.add(0, "fwd", 1, "b")
        with self.assertRaisesRegex(ValueError, "truncated"):
            job.finish()


if __name__ == "__main__":
    unittest.main()
