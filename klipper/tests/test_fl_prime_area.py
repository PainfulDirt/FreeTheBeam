"""The layer-2 prime keeps off the slicer's whole first layer: START_PRINT's
PRINT_MIN / PRINT_MAX (OrcaSlicer's first_layer_print_min / _max: brim and
skirt included, which the exclude_object outlines leave out) parsed by
print_area(), passed to fl_prime_plan(area=) and, through FIRST_LAYER_SCAN
PHASE=before, used by the prime after the scan (simulated printer of
regress_sim.py; that part is skipped without numpy)."""
import os
import shutil
import sys
import tempfile
import unittest

import fake_klipper  # noqa: F401  (klipper/ on sys.path)
import lidar

try:
    import numpy  # noqa: F401
except ImportError:  # pragma: no cover (CI installs it)
    numpy = None

PADS = [{"name": "pads", "polygon": [[45, 45], [255, 45], [255, 255],
                                     [45, 255], [45, 45]]}]


def box(x0, y0, x1, y1):
    return [{"name": "b", "polygon": [[x0, y0], [x1, y0], [x1, y1],
                                      [x0, y1], [x0, y0]]}]


def plan(objects, fits=lambda segs: True, **kw):
    args = dict(tip=5.0, purge=20.0, height=0.5, flow=12.0)
    args.update(kw)
    return lidar.fl_prime_plan(objects, fits=fits, **args)


class PrimeArea(unittest.TestCase):
    def test_area_moves_the_line_past_the_brim(self):
        # a thin tall part: outline Y148-152, but the slicer's first layer
        # (brim + skirt) reaches Y134-166: the purge must not land in the brim
        p = plan(box(70, 148, 230, 152), area=(56, 134, 244, 166))
        self.assertEqual(p["side"], "front")
        self.assertEqual((p["y0"], p["y1"]), (126.0, 126.0))
        # still centred on the objects
        self.assertEqual((p["x0"], p["x1"]), (140.0, 160.0))

    def test_area_inside_the_objects_changes_nothing(self):
        self.assertEqual(plan(PADS, area=(50, 50, 250, 250)), plan(PADS))

    def test_area_without_objects_is_not_enough(self):
        self.assertIsNone(plan([], area=(56, 134, 244, 166)))

    def test_area_none_is_the_old_plan(self):
        self.assertEqual(plan(PADS, area=None), plan(PADS))


class PrintArea(unittest.TestCase):
    """START_PRINT PRINT_MIN=x,y PRINT_MAX=x,y."""

    def test_parsed(self):
        self.assertEqual(lidar.print_area("56.9301,135.18", "243.07,164.82"),
                         (56.9301, 135.18, 243.07, 164.82))

    def test_missing_or_bad_is_none(self):
        for a, b in (("", ""), ("1,2", ""), ("1", "3,4"), ("a,b", "3,4"),
                     ("1,2,3", "3,4"), ("5,5", "1,1"), ("nan,1", "3,4"),
                     (None, None)):
            self.assertIsNone(lidar.print_area(a, b), (a, b))


@unittest.skipIf(numpy is None, "the simulator needs numpy")
class AreaInThePrint(unittest.TestCase):
    """FIRST_LAYER_SCAN PHASE=before PRINT_MIN= PRINT_MAX= keeps the area,
    the prime after the scan goes in front of it."""

    def setUp(self):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import regress_sim
        self.S = regress_sim
        self.tmp = tempfile.mkdtemp(prefix="ftb-fl-prime-")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_print(self, **area):
        S = self.S
        env, world, st = S.fl_setup(self.tmp)
        L = env.L
        L.cmd_FIRST_LAYER_SCAN(S.Gcmd(phase="before", height=0.2,
                                      filament_type="PLA",
                                      filament_name="PLA Test", **area))
        fl_area = L.fl.get("area")
        world.printed = True
        n0 = len(env.log)
        g = S.Gcmd(phase="after")
        L.cmd_FIRST_LAYER_SCAN(g)
        purge = [l for l in env.log[n0:] if "E20.000" in l]
        return fl_area, purge, g.msgs

    def test_prime_in_front_of_the_print_area(self):
        objs_y0 = min(p[1] for o in self.S.FL_OBJECTS for p in o["polygon"])
        a, purge, msgs = self.run_print()
        self.assertIsNone(a)
        self.assertEqual(len(purge), 1, purge)
        self.assertIn(" Y%.3f " % (objs_y0 - 8.0), purge[0])
        # a brim reaching 20 mm further to the front
        a, purge, msgs = self.run_print(print_min="110,%g" % (objs_y0 - 20),
                                        print_max="225,180")
        self.assertEqual(a, (110.0, objs_y0 - 20, 225.0, 180.0))
        self.assertEqual(len(purge), 1, purge)
        self.assertIn(" Y%.3f " % (objs_y0 - 28.0), purge[0])
        self.assertTrue(any("primed" in m and "front" in m for m in msgs),
                        msgs)

    def test_bad_area_is_ignored(self):
        a, purge, msgs = self.run_print(print_min="1,2", print_max="")
        self.assertIsNone(a)
        self.assertEqual(len(purge), 1, purge)


if __name__ == "__main__":
    unittest.main(verbosity=2)
