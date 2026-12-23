"""Per-object first-layer verdict (lidar.py fl_analyze, fl_verdict,
_fl_stuck; Lidar._fl_analyze / _fl_apply_bias), on synthetic scans.

Per object: cells_in (inside, >= erode mm from the outline, thickness
finite), printed_in (above the threshold max(0.3 h + bias, min(3 x bare-plate
rms, 0.5 h + bias), 0.15 h)), coverage, median (None without printed cells),
cells_all / any_in / rows_in (the same without the erode margin: the outline
can hold holes and recesses; rows_in = scan rows holding such a cell),
verdict: failed ONLY when there is no plastic at all in the outline, i.e.
any_in < max(10, min(2 % of cells_all, 0.5 x rows_in)) (a single wall grows
with the perimeter, and readings drop out), borderline when coverage < 0.8
or the median < 0.7 h, else ok (None when the result is not clean or
cells_all < 100). Nothing stuck: every measurable object has no plastic
while the bare-plate fit is fine.
"""
import math
import random
import unittest

import fl_synth as S
import regress_fakes as fakes

L = S.lidar
STRIPS = [96.0 + 26.0 * i for i in range(8)]       # X 82..308
YS = [84.0 + 2.0 * j for j in range(70)]           # Y 84..222


def square(x, y, w=40.0):
    return [(x, y), (x + w, y), (x + w, y + w), (x, y + w)]


ABC = [square(100, 100), square(170, 100), square(240, 100)]


def frame(x, y, x0, y0, w, wall):
    inside = x0 <= x <= x0 + w and y0 <= y <= y0 + w
    hole = x0 + wall < x < x0 + w - wall and y0 + wall < y < y0 + w - wall
    return inside and not hole


def case_fn(objects, fn, h0=0.2, bias=None, noise=0.0, seed=3):
    """Like case() but the plastic comes from fn(x, y) -> thickness (holes
    and recesses inside the outlines)."""
    gx = [L.BIN_MIN + (g + 0.5) * L.GROUP * L.BIN for g in range(L.NGROUPS)]
    rnd = random.Random(seed)
    z = 3.2
    before, after = {}, {}
    for sx in STRIPS:
        rb, ra = [], []
        for y in YS:
            ra.append([z - fn(sx - gx[g], y) + (rnd.gauss(0.0, noise)
                                                if noise else 0.0)
                       for g in range(L.NGROUPS)])
            rb.append([z] * L.NGROUPS)
        before[sx], after[sx] = rb, ra
    plan = {"strips": STRIPS, "ys": YS, "x_dir": -1.0, "z_before": z,
            "z_after": z, "height": h0, "step": 2.0,
            "objects": [{"name": "o%d" % i, "polygon": p}
                        for i, p in enumerate(objects)]}
    if bias is not None:
        plan["bias"] = bias
    return L.fl_analyze(plan, before, after)[0]


def case(layers, objects=None, noise=0.0, bias=None, seed=1):
    objects = objects or ABC
    plan, b, a = S.make(objects, STRIPS, YS, layer=layers)
    if noise:
        rnd = random.Random(seed)
        for x in a:
            a[x] = [[v + rnd.gauss(0.0, noise) for v in row] for row in a[x]]
    if bias is not None:
        plan["bias"] = bias
    res, tmap = L.fl_analyze(plan, b, a)
    return plan, res, tmap


class Verdicts(unittest.TestCase):
    def test_verdicts(self):
        plan, res, _ = case([0.20, 0.0, 0.12])
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertTrue(res["clean"])
        a, b, c = res["objects"]
        self.assertEqual(a["verdict"], "ok")
        self.assertGreaterEqual(a["coverage"], 0.95)
        self.assertGreaterEqual(a["cells_in"], 100)
        self.assertEqual(b["verdict"], "failed")
        self.assertEqual(b["coverage"], 0.0)
        self.assertIsNone(b["median"])
        self.assertEqual(c["verdict"], "borderline")
        self.assertAlmostEqual(c["median"], 0.12, delta=0.01)
        self.assertFalse(res.get("nothing_stuck"))
        for o in res["objects"]:
            self.assertEqual(o["printed_in"] > 0, o["median"] is not None)

    def test_all_good_is_ok(self):
        _, res, _ = case(0.20)
        self.assertEqual([o["verdict"] for o in res["objects"]], ["ok"] * 3)

    def test_noisy_no_verdict(self):
        objs = ABC + [square(100, 170)]
        _, res, _ = case([0.20, 0.20, 0.20, 0.45], objs)
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertFalse(res["clean"])
        self.assertGreater(res["p95"] - res["p05"], 0.15)
        self.assertEqual([o["verdict"] for o in res["objects"]], [None] * 4)

    def test_nothing_stuck(self):
        _, res, _ = case(0.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["nothing_stuck"])
        self.assertEqual(len(res["objects"]), 3)
        for o in res["objects"]:
            self.assertEqual(o["verdict"], "failed")
            self.assertIsNone(o["median"])
            self.assertEqual(o["coverage"], 0.0)

    def test_nothing_stuck_needs_a_fine_plate(self):
        _, res, _ = case(0.0, noise=0.05)
        self.assertFalse(res["ok"])
        self.assertFalse(res.get("nothing_stuck"))
        self.assertEqual([o["verdict"] for o in res["objects"]], [None] * 3)

    def test_small_object_no_verdict(self):
        objs = ABC + [square(100, 170, 8.0)]
        _, res, _ = case(0.20, objs)
        self.assertTrue(res["ok"], res.get("reason"))
        small = res["objects"][3]
        self.assertLess(small["cells_all"], 100)
        self.assertIsNone(small["verdict"])
        self.assertEqual(res["objects"][0]["verdict"], "ok")

    def test_small_stuck_objects_are_not_nothing_stuck(self):
        # tiny parts: too few cells to say anything, so no pause either
        objs = [square(100, 100, 8.0), square(170, 100, 8.0),
                square(240, 100, 8.0)]
        _, res, _ = case(0.0, objs)
        self.assertFalse(res["ok"])
        self.assertFalse(res.get("nothing_stuck"))
        self.assertEqual([o["verdict"] for o in res["objects"]], [None] * 3)

    def test_one_object_printed_is_not_nothing_stuck(self):
        _, res, _ = case([0.0, 0.0, 0.20])
        self.assertTrue(res["ok"])
        self.assertFalse(res.get("nothing_stuck"))
        self.assertEqual([o["verdict"] for o in res["objects"]],
                         ["failed", "failed", "ok"])

    def test_bias_in_coverage(self):
        objs = [square(100, 100)]
        _, with_b, _ = case(0.05, objs, bias=-0.037)
        _, without, _ = case(0.05, objs)
        # the plan says the LiDAR reads 37 um low: 0.05 raw is 0.087 true
        self.assertEqual(with_b["objects"][0]["coverage"], 1.0)
        self.assertEqual(without["objects"][0]["coverage"], 0.0)
        self.assertIsNone(without["objects"][0]["median"])
        self.assertAlmostEqual(with_b["objects"][0]["median"], 0.05, delta=0.01)


class VerdictRule(unittest.TestCase):
    def obj(self, cov, med, cells_all=1600, any_in=None, rows_in=None):
        if any_in is None:
            any_in = cells_all
        return {"cells_all": cells_all, "any_in": any_in,
                "rows_in": rows_in if rows_in is not None else 40,
                "cells_in": cells_all, "coverage": cov, "median": med}

    def test_thresholds(self):
        f = L.fl_verdict
        self.assertEqual(f(self.obj(1.0, 0.2), 0.2, 0.0, True), "ok")
        self.assertEqual(f(self.obj(0.8, 0.14), 0.2, 0.0, True), "ok")
        self.assertEqual(f(self.obj(0.79, 0.2), 0.2, 0.0, True), "borderline")
        self.assertEqual(f(self.obj(1.0, 0.139), 0.2, 0.0, True),
                         "borderline")
        # a thin or half covered object is a report, not a failure
        self.assertEqual(f(self.obj(0.2, 0.2), 0.2, 0.0, True), "borderline")
        self.assertEqual(f(self.obj(1.0, 0.079), 0.2, 0.0, True),
                         "borderline")
        self.assertEqual(f(self.obj(0.0, None, any_in=10), 0.2, 0.0, True),
                         "failed")

    def test_failed_means_no_plastic(self):
        f = L.fl_verdict
        # fewer than max(10, 2 % of the cells) thick cells
        self.assertEqual(f(self.obj(0.0, None, any_in=31, rows_in=100), 0.2,
                           0.0, True), "failed")
        self.assertEqual(f(self.obj(0.0, None, any_in=32, rows_in=100), 0.2,
                           0.0, True), "borderline")
        self.assertEqual(f(self.obj(0.0, None, 200, any_in=9), 0.2, 0.0,
                           True), "failed")
        self.assertEqual(f(self.obj(0.0, None, 200, any_in=10), 0.2, 0.0,
                           True), "borderline")

    def test_no_verdict(self):
        f = L.fl_verdict
        self.assertIsNone(f(self.obj(1.0, 0.2), 0.2, 0.0, False))
        self.assertIsNone(f(self.obj(1.0, 0.2, cells_all=99), 0.2, 0.0, True))
        self.assertEqual(f(self.obj(1.0, 0.2, cells_all=100), 0.2, 0.0, True),
                         "ok")

    def test_bias_moves_the_median(self):
        # raw 0.12 + 0.037 = 0.157 true: ok; raw 0.12 without bias: borderline
        f = L.fl_verdict
        self.assertEqual(f(self.obj(1.0, 0.12), 0.2, -0.037, True), "ok")
        self.assertEqual(f(self.obj(1.0, 0.12), 0.2, 0.0, True), "borderline")

    def test_rows_in_caps_the_limit(self):
        # a long thin wall: plastic grows with the perimeter (>= 1 cell per
        # row), the 2 % limit with the area; limit = max(10, min(2 %,
        # rows / 2)): half the rows, so dropped readings don't fail a part
        f = L.fl_verdict
        big = dict(cells_all=10000, rows_in=50, cells_in=10000, coverage=0.0,
                   median=None)
        self.assertEqual(f(dict(big, any_in=24), 0.2, 0.0, True), "failed")
        self.assertEqual(f(dict(big, any_in=25), 0.2, 0.0, True),
                         "borderline")
        few = dict(big, rows_in=4)                       # never below 10
        self.assertEqual(f(dict(few, any_in=9), 0.2, 0.0, True), "failed")
        self.assertEqual(f(dict(few, any_in=10), 0.2, 0.0, True),
                         "borderline")

    def test_stuck_helper(self):
        st = L._fl_stuck
        empty = self.obj(0.0, None, any_in=0)
        good = self.obj(1.0, 0.2)
        small = self.obj(0.0, None, cells_all=50, any_in=50)
        self.assertTrue(st([empty, empty], 0.01))
        self.assertTrue(st([empty, small], 0.01))      # small ones don't vote
        self.assertFalse(st([empty, good], 0.01))
        self.assertFalse(st([empty, empty], 0.04))     # plate not fine
        self.assertFalse(st([small], 0.01))            # nobody measurable
        self.assertFalse(st([], 0.01))


class HolesAndRecesses(unittest.TestCase):
    """The outlines are the slicer's outer ones: a hollow part is not a
    failed part (review round 1)."""
    OBJ2 = [square(100, 100), square(170, 100)]
    OBJ3 = ABC

    def verdicts(self, res):
        return [o["verdict"] for o in res["objects"]]

    def test_frame_next_to_a_solid_square(self):
        res = case_fn(self.OBJ2, lambda x, y: 0.2 if (
            100 <= x <= 140 and 100 <= y <= 140) or frame(
                x, y, 170, 100, 40, 6) else 0.0)
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertEqual(res["objects"][0]["verdict"], "ok")
        self.assertIn(res["objects"][1]["verdict"], ("ok", "borderline"))
        self.assertLess(res["objects"][1]["coverage"], 0.8)   # the hole
        self.assertFalse(res["nothing_stuck"])

    def test_l_shaped_part_in_a_square_outline(self):
        res = case_fn(self.OBJ2, lambda x, y: 0.2 if (
            100 <= x <= 140 and 100 <= y <= 140) or (
                170 <= x <= 210 and 100 <= y <= 115) or (
                    170 <= x <= 185 and 100 <= y <= 140) else 0.0)
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertIn(res["objects"][1]["verdict"], ("ok", "borderline"))

    def test_thin_wall_frames_only(self):
        res = case_fn(self.OBJ3, lambda x, y: 0.2 if any(
            frame(x, y, x0, 100, 40, 2.5) for x0 in (100, 170, 240))
            else 0.0)
        self.assertFalse(res.get("nothing_stuck"))
        self.assertNotIn("failed", self.verdicts(res))

    def test_all_empty_is_nothing_stuck(self):
        res = case_fn(self.OBJ3, lambda x, y: 0.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["nothing_stuck"])
        self.assertEqual(self.verdicts(res), ["failed"] * 3)

    def test_empty_plus_a_small_blob_is_not_nothing_stuck(self):
        # 10 x 12 mm of plastic (90 strict cells: the result is ok, but not
        # clean for lack of cells), the other outlines empty. Since round 2
        # the no-plastic limit is max(10, min(2 % of the cells, rows / 2)): a
        # blob of ~140 cells is plastic in any outline, so nothing is
        # excluded and nothing pauses (the conservative side).
        big = [square(100, 100, 100.0), square(220, 100, 40.0),
               square(220, 160, 40.0)]
        res = case_fn(big, lambda x, y: 0.2 if (
            110 <= x <= 120 and 110 <= y <= 122) else 0.0)
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertLess(res["cells"], 100)
        self.assertFalse(res["nothing_stuck"])
        self.assertNotIn("failed", self.verdicts(res))

    def cutter(self, w, wall, round_=False, y0=101.0):
        """A solid 40 mm square (so the result is clean) and a single-wall
        part (outline w x w, or a round one of diameter w, at y0)."""
        if round_:
            cx, cy, r = 150 + w / 2, y0 + w / 2, w / 2
            poly = [(cx + r * math.cos(a * math.pi / 32),
                     cy + r * math.sin(a * math.pi / 32)) for a in range(64)]
            wall_at = lambda x, y: r - wall <= math.hypot(x - cx, y - cy) <= r
        else:
            poly = square(150, y0, w)
            wall_at = lambda x, y: frame(x, y, 150, y0, w, wall)
        objs = [square(100, y0, 40.0), poly]
        return case_fn(objs, lambda x, y: 0.2 if (
            100 <= x <= 140 and y0 <= y <= y0 + 40) or wall_at(x, y) else 0.0)

    def test_single_wall_parts_are_not_failed(self):
        for w in (40.0, 60.0, 80.0, 100.0):
            for y0 in (100.0, 101.0):
                res = self.cutter(w, 0.45, y0=y0)
                self.assertTrue(res["ok"], res.get("reason"))
                self.assertNotEqual(res["objects"][1]["verdict"], "failed",
                                    (w, y0, res["objects"][1]))
                self.assertEqual(res["objects"][0]["verdict"], "ok")
        res = self.cutter(90.0, 0.45, round_=True)
        self.assertNotEqual(res["objects"][1]["verdict"], "failed",
                            res["objects"][1])

    def test_two_big_single_wall_parts_alone(self):
        objs = [square(90, 101, 100.0), square(200, 101, 100.0)]
        res = case_fn(objs, lambda x, y: 0.2 if frame(
            x, y, 90, 101, 100, 0.45) or frame(x, y, 200, 101, 100, 0.45)
            else 0.0)
        self.assertFalse(res["nothing_stuck"], res["objects"])
        self.assertNotIn("failed", self.verdicts(res))

    def test_single_wall_cut_off_with_dropped_readings(self):
        # a 100 mm single-wall part at X200 reaches only to X292 (the laser's
        # last strip): crossed once per row; 1 and 3 % of the readings drop
        # out (NaN). Never "failed".
        gx = [L.BIN_MIN + (g + 0.5) * L.GROUP * L.BIN
              for g in range(L.NGROUPS)]
        objs = [square(100, 101, 40.0), square(200, 101, 100.0)]
        fn = lambda x, y: 0.2 if (100 <= x <= 140 and 101 <= y <= 141) or \
            frame(x, y, 200, 101, 100, 0.45) else 0.0
        for drop in (0.01, 0.03):
            for seed in range(5):
                rnd = random.Random(seed)
                before, after = {}, {}
                for sx in STRIPS:
                    ra = [[float("nan") if rnd.random() < drop
                           else 3.2 - fn(sx - gx[g], y)
                           for g in range(L.NGROUPS)] for y in YS]
                    before[sx], after[sx] = [[3.2] * L.NGROUPS
                                             for y in YS], ra
                plan = {"strips": STRIPS, "ys": YS, "x_dir": -1.0,
                        "z_before": 3.2, "z_after": 3.2, "height": 0.2,
                        "step": 2.0, "objects": [
                            {"name": "o%d" % i, "polygon": p}
                            for i, p in enumerate(objs)]}
                res = L.fl_analyze(plan, before, after)[0]
                self.assertTrue(res["ok"], res.get("reason"))
                self.assertNotEqual(res["objects"][1]["verdict"], "failed",
                                    (drop, seed, res["objects"][1]))

    def test_empty_big_outline_with_noise_is_failed(self):
        res = case_fn([square(100, 100, 100.0), square(220, 100, 40.0)],
                      lambda x, y: 0.0, noise=0.01)
        self.assertTrue(res["nothing_stuck"])
        self.assertEqual(self.verdicts(res), ["failed", "failed"])

    def test_noisy_plate_threshold_is_capped(self):
        # h0 0.12, bias -0.037, bare plate 28 um rms: 3 x rms (0.084) must
        # not climb above half the layer (0.023): a good layer is no failure
        good = case_fn(self.OBJ3, lambda x, y: 0.12 if any(
            x0 <= x <= x0 + 40 and 100 <= y <= 140 for x0 in (100, 170, 240))
            else 0.0, h0=0.12, bias=-0.037, noise=0.028)
        self.assertGreater(good["drift"]["bare_rms"], 0.02)
        self.assertLessEqual(good["drift"]["bare_rms"], 0.03)
        self.assertFalse(good["nothing_stuck"])
        self.assertNotIn("failed", self.verdicts(good))
        # a thin reading (0.07 raw = 0.107 true) still counts as plastic
        thin = case_fn(self.OBJ3, lambda x, y: 0.07 if any(
            x0 <= x <= x0 + 40 and 100 <= y <= 140 for x0 in (100, 170, 240))
            else 0.0, h0=0.12, bias=-0.037, noise=0.028)
        for o in thin["objects"]:
            self.assertGreater(o["any_in"], 0.8 * o["cells_all"], o)

    def test_low_layer_threshold_floor(self):
        # h0 0.12, bias -0.037: 0.3 h + bias is ~0, so the noise of the bare
        # plate (7 um) would count as plastic without the floor (at 10 um the
        # cap 0.5 h + bias = 0.023 is 2.3 sigma: ~10-16 noise cells per part,
        # which reads borderline, not failed: round 3)
        empty = case_fn(self.OBJ3, lambda x, y: 0.0, h0=0.12, bias=-0.037,
                        noise=0.007)
        self.assertTrue(empty["nothing_stuck"])
        self.assertEqual(self.verdicts(empty), ["failed"] * 3)
        for o in empty["objects"]:
            self.assertLess(o["any_in"], 20)
        good = case_fn(self.OBJ3, lambda x, y: 0.12 if any(
            x0 <= x <= x0 + 40 and 100 <= y <= 140 for x0 in (100, 170, 240))
            else 0.0, h0=0.12, bias=-0.037, noise=0.01)
        self.assertTrue(good["ok"], good.get("reason"))
        self.assertEqual(self.verdicts(good), ["ok"] * 3)


class ApplyBias(unittest.TestCase):
    def test_apply_bias_keeps_none(self):
        _, res, _ = case([0.20, 0.0, 0.12])
        saved = {"fl_bias": {"dark_plate": {"PLA": -0.037}}}
        lid = fakes.make_lidar(service="helper:7131")
        lid._saved = lambda: saved
        med = res["objects"][0]["median"]
        self.assertEqual(lid._fl_apply_bias(res, "dark_plate", "PLA"), -0.037)
        self.assertIsNone(res["objects"][1]["median"])
        self.assertAlmostEqual(res["objects"][0]["median"], med + 0.037,
                               places=4)


class Say:
    def __init__(self):
        self.said = []
        self.error = RuntimeError

    def respond_info(self, m):
        self.said.append(m)


class PrinterSide(unittest.TestCase):
    """_fl_analyze puts the plate's bias in the plan and prints the
    objects (also one without plastic)."""

    def run_it(self, saved, res):
        lid = fakes.make_lidar(service="helper:7131")
        lid._saved = lambda: saved
        seen = []

        def svc(msg, timeout=0):
            seen.append(msg)
            return {"result": res}
        lid._svc = svc
        lid._fl_feedback = lambda *a: None
        lid.fl = {"file": "x", "filament": "PLA", "filament_name": "PLA",
                  "strips": [100.0], "y0": 0.0, "y1": 2.0, "step": 2.0,
                  "z_before": 3.0, "z_after": 3.0, "height": 0.2,
                  "objects": [], "id": "t1"}
        lid._fl_z_offset = lambda: 0.0
        g = Say()
        out = lid._fl_analyze(g)
        return seen[0]["plan"], g.said, out

    def result(self):
        # every key lidar.py reads (a partial reply skips the check: L1)
        return {"ok": True, "median": 0.12, "error": -0.08, "p05": 0.1,
                "p95": 0.2, "area_mm2": 100.0, "cells": 200, "height": 0.2,
                "drift": {"plane": [0.0, 0.0, 0.0], "bowl": 0.0,
                          "bare_rms": 0.005},
                "tilt_um_per_100mm": None, "objects": [
                    {"name": "a", "cells": 200, "cells_in": 400,
                     "cells_all": 450, "any_in": 200, "rows_in": 30,
                     "printed_in": 200, "coverage": 0.5, "median": 0.12,
                     "verdict": "borderline"},
                    {"name": "b", "cells": 0, "cells_in": 400,
                     "cells_all": 450, "any_in": 0, "rows_in": 30,
                     "printed_in": 0, "coverage": 0.0, "median": None,
                     "verdict": "failed"}]}

    def test_plan_gets_the_bias(self):
        saved = {"lidar_plate": "dark_plate",
                 "fl_bias": {"dark_plate": {"PLA": -0.037}}}
        plan, said, _ = self.run_it(saved, self.result())
        self.assertEqual(plan["bias"], -0.037)
        self.assertTrue(any("no plastic" in m and "failed" in m
                            for m in said), said)

    def test_nothing_stuck_line_both_paths(self):
        line = "no plastic found on any object (bare plate fit good)"
        # not ok (< 50 cells)
        r = self.result()
        r.update(ok=False, nothing_stuck=True, reason="too few solid cells")
        _, said, _ = self.run_it({}, r)
        self.assertTrue(any(line in m for m in said), said)
        # ok path (50-99 cells, only the count keeps it from being clean)
        r = self.result()
        r["nothing_stuck"] = True
        _, said, _ = self.run_it({}, r)
        self.assertTrue(any(line in m for m in said), said)
        # and not when nothing is stuck
        _, said, _ = self.run_it({}, self.result())
        self.assertFalse(any("no plastic found" in m for m in said), said)

    def test_plan_without_bias(self):
        plan, said, _ = self.run_it({}, self.result())
        self.assertEqual(plan["bias"], 0.0)

    def test_raised_line_both_paths(self):
        r = self.result()
        r["objects"][0].update(raised=12, raised_max=0.81)
        r["raised"] = ["a"]
        _, said, _ = self.run_it({}, r)
        self.assertTrue(any("raised: a, 12 cells above 0.40mm (highest"
                            " 0.81mm)" in m for m in said), said)
        r["ok"], r["reason"] = False, "too few solid cells"
        _, said, _ = self.run_it({}, r)
        self.assertTrue(any("raised: a" in m for m in said), said)
        # an older service: no raised key, no line
        _, said, _ = self.run_it({}, self.result())
        self.assertFalse(any("raised" in m for m in said), said)


class Raised(unittest.TestCase):
    """Plastic far above the layer in an outline (Creality's own check in
    the 1.3.5.19 middleware: >= 60 points of a row >= 0.4mm off the plate):
    res["raised"], per object raised / raised_max. A report only: the
    verdicts don't change."""

    def blob(self, x0, y0, w, hb):
        def fn(x, y):
            for o in ABC:
                if o[0][0] <= x <= o[0][0] + 40 and \
                        o[0][1] <= y <= o[0][1] + 40:
                    if x0 <= x <= x0 + w and y0 <= y <= y0 + w:
                        return hb
                    return 0.2
            return 0.0
        return fn

    def test_clean_layer_is_not_raised(self):
        _, res, _ = case(0.20, noise=0.02)
        self.assertEqual(res["raised"], [])
        for o in res["objects"]:
            self.assertEqual(o["raised"], 0)
            self.assertIsNone(o["raised_max"])

    def test_blob_in_the_middle(self):
        res = case_fn(ABC, self.blob(180.0, 110.0, 6.0, 0.9))
        self.assertEqual(res["raised"], ["o1"])
        o = res["objects"][1]
        self.assertGreaterEqual(o["raised"], L.FL_RAISED_CELLS)
        self.assertAlmostEqual(o["raised_max"], 0.9, delta=0.03)
        self.assertEqual(res["objects"][0]["raised"], 0)

    def test_curled_corner_on_the_outline(self):
        # at the edge (inside the erode margin) it still counts
        res = case_fn(ABC, self.blob(240.0, 100.0, 4.0, 0.6))
        self.assertEqual(res["raised"], ["o2"])

    def test_a_few_cells_are_not_raised(self):
        res = case_fn(ABC, self.blob(120.0, 120.0, 1.0, 0.9))
        o = res["objects"][0]
        self.assertGreater(o["raised"], 0)
        self.assertLess(o["raised"], L.FL_RAISED_CELLS)
        self.assertEqual(res["raised"], [])

    def test_threshold_follows_the_layer(self):
        # 0.6mm is raised for a 0.2mm layer, not for a 0.32mm one (2 x h)
        def fn(h):
            def f(x, y):
                for o in ABC:
                    if o[0][0] <= x <= o[0][0] + 40 and \
                            o[0][1] <= y <= o[0][1] + 40:
                        if 110 <= x <= 120 and 110 <= y <= 120:
                            return 0.6
                        return h
                return 0.0
            return f
        self.assertEqual(case_fn(ABC, fn(0.2))["raised"], ["o0"])
        self.assertEqual(case_fn(ABC, fn(0.32), h0=0.32)["raised"], [])

    def test_bias_comes_off(self):
        # the LiDAR reads 0.1mm high on this plate: 0.45 read = 0.35 true
        def f(x, y):
            for o in ABC:
                if o[0][0] <= x <= o[0][0] + 40 and \
                        o[0][1] <= y <= o[0][1] + 40:
                    if 110 <= x <= 120 and 110 <= y <= 120:
                        return 0.45
                    return 0.3
            return 0.0
        self.assertEqual(case_fn(ABC, f, bias=0.1)["raised"], [])
        self.assertEqual(case_fn(ABC, f)["raised"], ["o0"])

    def test_not_ok_result_still_says_raised(self):
        # one object, a narrow wall with a blob: too few solid cells
        def f(x, y):
            if 100 <= x <= 140 and 100 <= y <= 140:
                if 118 <= x <= 124 and 118 <= y <= 124:
                    return 1.5
                return 0.0
            return 0.0
        res = case_fn([square(100, 100)], f)
        self.assertFalse(res["ok"])
        self.assertEqual(res["raised"], ["o0"])
        self.assertAlmostEqual(res["objects"][0]["raised_max"], 1.5,
                               delta=0.01)


if __name__ == "__main__":
    unittest.main(verbosity=2)
