"""The first-layer after-scans never drive the nozzle down into a printed
part (lidar.py Lidar._fl_after, _fl_final_ok), on the simulated printer of
regress_sim.py.

FINAL=1 (END_PRINT) only scans after a one-layer print; the layer count of
print_stats (current_layer >= 1) decides, else the toolhead Z. Any
after-scan is skipped (and the check disarmed) when its scan height lies
below the nozzle. The bare-plate "before" scan is not touched by this.
Skipped without numpy.
"""
import os
import shutil
import sys
import tempfile
import unittest

try:
    import numpy  # noqa: F401
except ImportError:  # pragma: no cover (CI installs it)
    raise unittest.SkipTest("the simulator needs numpy")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import regress_sim as S  # noqa: E402

A2 = ("First-layer check: not run at the end of a multi-layer print (layer 2"
      " never called _FIRST_LAYER_AFTER)")

TMP = None


def setUpModule():
    global TMP
    TMP = tempfile.mkdtemp(prefix="ftb-fl-gate-")


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


class Say(S.Gcmd):
    def __init__(self, said, **p):
        S.Gcmd.__init__(self, **p)
        self.said = said

    def respond_info(self, m):
        self.said.append(m)


def armed_print(z, info=None):
    """An armed check, the toolhead at gcode Z `z`, print_stats `info`.
    -> (Lidar, the Z of every G0/G1 sent after arming)"""
    env, world, st = S.fl_setup(TMP, learn=0, state="printing")
    L = env.L
    L.cmd_FIRST_LAYER_SCAN(Say([], phase="before", height=0.2,
                               filament_type="PLA", filament_name="PLA Test"))
    assert L.get_status(0)["first_layer_armed"], "before-scan did not arm"
    world.printed = True
    gm = L.printer.lookup_object("gcode_move").get_status(0)
    gm["gcode_position"][:3] = [150.0, 145.0, z]
    if info is not None:
        st["info"] = info
    zs = []
    prev = L.gcode.run_script_from_command

    def run(script):
        for line in script.split("\n"):
            w = line.split()
            if w and w[0].upper() in ("G0", "G1"):
                for t in w[1:]:
                    if t.upper().startswith("Z"):
                        zs.append(float(t[1:]))
        prev(script)
    L.gcode.run_script_from_command = run
    return L, zs


class FinalGate(unittest.TestCase):
    def after(self, L, **p):
        said = []
        res = L.cmd_FIRST_LAYER_SCAN(Say(said, phase="after", **p))
        return res, said

    def test_final_tall_print_no_low_move(self):
        L, zs = armed_print(60.0)
        res, said = self.after(L, final=1)
        self.assertEqual(zs, [], "Z moves %s" % (zs,))
        self.assertIsNone(res)
        self.assertIn(A2, said)
        self.assertFalse(L.get_status(0)["first_layer_armed"])

    def test_final_one_layer_scans(self):
        L, zs = armed_print(0.4, {"total_layer": 1, "current_layer": 1})
        res, said = self.after(L, final=1)
        self.assertTrue(any(abs(z - 3.2) < 1e-6 for z in zs), zs)
        self.assertTrue(res and res.get("ok"), res)
        self.assertNotIn(A2, said)

    def test_final_layer_count_wins(self):
        L, zs = armed_print(0.6, {"total_layer": 10, "current_layer": 5})
        res, said = self.after(L, final=1)
        self.assertEqual(zs, [])
        self.assertIn(A2, said)
        self.assertFalse(L.get_status(0)["first_layer_armed"])

    def test_final_layer_zero_tall_part(self):
        # TOTAL_LAYER set, CURRENT_LAYER never: the Z rule decides
        L, zs = armed_print(60.0, {"total_layer": 300, "current_layer": 0})
        res, said = self.after(L, final=1)
        self.assertEqual(zs, [])
        self.assertIn(A2, said)
        self.assertFalse(L.get_status(0)["first_layer_armed"])

    def test_after_scan_never_below_nozzle(self):
        L, zs = armed_print(5.0)
        res, said = self.after(L)
        self.assertEqual([z for z in zs if z < 5.0 - 0.05], [], zs)
        self.assertEqual(zs, [])
        self.assertIsNone(res)
        self.assertTrue(any("skipped" in m for m in said), said)
        self.assertFalse(L.get_status(0)["first_layer_armed"])

    def test_layer2_after_scan_still_runs(self):
        L, zs = armed_print(0.4, {"total_layer": 100, "current_layer": 2})
        res, said = self.after(L)
        self.assertTrue(any(abs(z - 3.2) < 1e-6 for z in zs), zs)
        self.assertTrue(res and res.get("ok"), res)


if __name__ == "__main__":
    unittest.main(verbosity=2)
