"""The learned first-layer correction map, per plate, applied to LiDAR
meshes when First_Layer_Learn is on; the service side (fl_report per plate,
corrmap_get) too. Ported from the development K1 Max's tests (2026-12-21).
Run from the repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_corrmap.py'
"""
import json
import logging
import os
import shutil
import sys
import tempfile
import unittest

from lidar_fixture import FakeBedMesh, FakeGCmd, Recorder, \
    command_error, make_lidar

import lidar_checks
from lidar_checks import corrmap_at, corrmap_grid, corrmap_migrate


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


# --- bed_mesh's module as _load_mesh uses it: ZMesh, BedMeshError --------
class BedMeshError(Exception):
    pass


class ZMesh:
    def __init__(self, params, name):
        self.params = params
        self.name = name
        self.matrix = None
        self.zero_ref = None

    def build_mesh(self, matrix):
        self.matrix = [list(r) for r in matrix]

    def set_zero_reference(self, x, y):
        self.zero_ref = (x, y)


class MeshBedMesh(FakeBedMesh):
    """FakeBedMesh whose module (this one) has ZMesh and BedMeshError."""

    def __init__(self):
        FakeBedMesh.__init__(self)
        self.bmc.orig_config = {"algo": "bicubic", "mesh_x_pps": 2,
                                "mesh_y_pps": 2, "tension": 0.2}
        self.bmc.zero_ref_pos = None


class FakePin:
    def __init__(self, value):
        self.value = value

    def get_status(self, eventtime):
        return {"value": self.value}


# --- pure helpers (lidar_checks) ----------------------------------------
class TestCorrmapPure(unittest.TestCase):

    def test_migrate_v1(self):
        v1 = {"cell": 10.0, "cells": {"155,175": [0.02, 4]},
              "updated": "2026-11-01T10:00"}
        v2 = corrmap_migrate(v1)
        self.assertEqual(v2["version"], 2)
        self.assertEqual(v2["cell"], 10.0)
        self.assertEqual(list(v2["plates"]), ["unknown"])
        # v1 keys were the cell centres in mm; v2 keys are cell indices
        self.assertEqual(v2["plates"]["unknown"], {"15,17": [0.02, 4]})

    def test_migrate_v2_unchanged(self):
        v2 = {"version": 2, "cell": 10.0,
              "plates": {"Cool Plate": {"1,2": [0.01, 3]}}}
        self.assertEqual(corrmap_migrate(v2), v2)

    def test_migrate_garbage(self):
        for doc in (None, [], "x", {"cells": "x"}):
            m = corrmap_migrate(doc)
            self.assertEqual(m["version"], 2)
            self.assertIsInstance(m["plates"], dict)

    def test_grid_min_prints(self):
        g = corrmap_grid({"0,0": [0.01, 3], "1,0": [0.02, 2],
                          "2,0": [-0.01, 4]})
        self.assertIn((0, 0), g)
        self.assertNotIn((1, 0), g)
        self.assertIn((2, 0), g)

    def test_grid_mean_removed(self):
        g = corrmap_grid({"0,0": [0.03, 5], "1,0": [0.01, 5]})
        self.assertEqual(sorted(g), [(0, 0), (1, 0)])
        self.assertAlmostEqual(g[(0, 0)], 0.01, places=6)
        self.assertAlmostEqual(g[(1, 0)], -0.01, places=6)

    def test_grid_clamped(self):
        cells = dict(("%d,0" % i, [0.0, 9]) for i in range(10))
        cells["10,0"] = [0.4, 9]
        g = corrmap_grid(cells)
        self.assertLessEqual(g[(10, 0)], 0.05)
        self.assertAlmostEqual(g[(10, 0)], 0.05)
        self.assertTrue(all(abs(v) <= 0.05 for v in g.values()))

    def test_grid_bad_entries_skipped(self):
        g = corrmap_grid({"a,b": [0.1, 5], "0,0": [0.01, 5], "1,1": "x",
                          "2,2": [None, 5], "3,3": [0.02, True]})
        self.assertEqual(list(g), [(0, 0)])
        self.assertEqual(corrmap_grid(None), {})

    def test_at_bilinear(self):
        g = {(0, 0): 0.02, (1, 0): 0.0}
        self.assertAlmostEqual(corrmap_at(g, 10.0, 5.0), 0.01)
        self.assertAlmostEqual(corrmap_at(g, 5.0, 5.0), 0.02)
        # a missing neighbour counts as 0 (D11)
        self.assertAlmostEqual(corrmap_at(g, 5.0, 10.0), 0.01)
        self.assertEqual(corrmap_at({}, 100.0, 100.0), 0.0)


# --- _load_mesh -----------------------------------------------------------
XS = [5.0, 15.0, 25.0]
YS = [5.0, 15.0]
MATRIX = [[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]]
CELLS = {"0,0": [0.03, 5], "1,0": [0.01, 5], "2,1": [0.02, 2]}


class TestLoadMesh(unittest.TestCase):

    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.bm = MeshBedMesh()
        self.printer.add_object("bed_mesh", self.bm)
        self.gcode = self.printer.lookup_object("gcode")
        self.reqs = []

        def svc(req, timeout=30.0):
            self.reqs.append(req)
            if req.get("cmd") == "corrmap_get":
                return {"ok": True, "cell": 10.0, "cells": CELLS}
            return {"ok": True}
        self.lidar._svc = Recorder(fn=svc)
        self.gcmd = FakeGCmd(self.gcode, "LIDAR_BED_MESH")

    def _switch(self, value):
        self.printer.add_object("output_pin First_Layer_Learn",
                                FakePin(value))

    def _load(self):
        self.lidar._load_mesh(self.gcmd, self.bm, "default", XS, YS,
                              MATRIX)
        return self.bm.mesh.matrix

    def test_module_has_zmesh(self):
        # sanity: _load_mesh finds ZMesh through the bed_mesh's module
        self.assertIs(sys.modules[type(self.bm).__module__].ZMesh, ZMesh)

    def test_load_mesh_applies_when_switch_on(self):
        self._switch(1)
        self.lidar.job_ctx = {"plate": "Textured PEI Plate"}
        self.lidar.job_ctx_time = self.printer.reactor.monotonic()
        got = self._load()
        grid = corrmap_grid(CELLS)
        for j, y in enumerate(YS):
            for i, x in enumerate(XS):
                self.assertAlmostEqual(
                    got[j][i], MATRIX[j][i] - corrmap_at(grid, x, y, 10.0))
        # a positive cell (too thick) lowers the mesh there
        self.assertLess(got[0][0], MATRIX[0][0])
        req = [r for r in self.reqs if r.get("cmd") == "corrmap_get"]
        self.assertEqual(req, [{"cmd": "corrmap_get",
                                "plate": "Textured PEI Plate"}])
        self.assertIn("First-layer correction map: 2 cells, plate"
                      " Textured PEI Plate", self.gcode.responses)

    def test_load_mesh_before_zero_reference(self):
        # the map goes in before the mesh is made relative to the zero
        # reference: the node at the reference stays 0
        self._switch(1)
        self.bm.bmc.zero_ref_pos = (5.0, 5.0)
        got = self._load()
        grid = corrmap_grid(CELLS)
        want = [[v - corrmap_at(grid, x, y) for x, v in zip(XS, row)]
                for y, row in zip(YS, MATRIX)]
        # one shift for the whole mesh (the zero reference), the map's
        # shape kept
        z0 = want[0][0] - got[0][0]
        for j in range(len(YS)):
            for i in range(len(XS)):
                self.assertAlmostEqual(got[j][i], want[j][i] - z0)
        # the shift is the corrected mesh's own height at the reference
        rh = self.lidar.module.ref_height
        self.assertAlmostEqual(z0, rh(XS, YS, want, (5.0, 5.0)))
        self.assertNotAlmostEqual(z0, rh(XS, YS, MATRIX, (5.0, 5.0)))

    def test_load_mesh_switch_off_unchanged(self):
        for pin in (None, 0):
            self.reqs[:] = []
            if pin is not None:
                self._switch(pin)
            self.assertEqual(self._load(), MATRIX)
            self.assertEqual([r for r in self.reqs
                              if r.get("cmd") == "corrmap_get"], [])

    def test_load_mesh_switch_from_saved_variable(self):
        # mainline Klipper without virtual pins: sw_first_layer_learn
        self.printer.lookup_object("save_variables").allVariables[
            "sw_first_layer_learn"] = 1
        got = self._load()
        self.assertNotEqual(got, MATRIX)
        self.assertEqual(len([r for r in self.reqs
                              if r.get("cmd") == "corrmap_get"]), 1)

    def test_load_mesh_benchmark_unchanged(self):
        self._switch(1)
        self.lidar._load_mesh(self.gcmd, self.bm, "bench_L4", XS, YS,
                              MATRIX)
        self.assertEqual(self.bm.mesh.matrix, MATRIX)
        self.assertEqual(self.reqs, [])

    def test_load_mesh_no_service_unchanged(self):
        self._switch(1)
        self.lidar.service = None
        self.assertEqual(self._load(), MATRIX)
        self.assertEqual(self.reqs, [])

    def test_load_mesh_corrmap_failure_ignored(self):
        self._switch(1)
        for exc in (command_error("LiDAR service: unknown command"),
                    ValueError("bad")):
            self.gcode.responses[:] = []
            self.lidar._svc = Recorder(raises=exc)
            self.assertEqual(self._load(), MATRIX)
            self.assertTrue(any("correction map skipped" in r
                                for r in self.gcode.responses),
                            self.gcode.responses)

    def test_load_mesh_bad_reply_ignored(self):
        self._switch(1)
        self.lidar._svc = Recorder(result={"ok": True, "cell": "x",
                                           "cells": {"0,0": [0.1, 9]}})
        self.assertEqual(self._load(), MATRIX)
        self.assertTrue(any("correction map skipped" in r
                            for r in self.gcode.responses))

    def test_load_mesh_default_plate(self):
        self._switch(1)
        self._load()
        req = [r for r in self.reqs if r.get("cmd") == "corrmap_get"]
        self.assertEqual(req[0]["plate"], "unknown")


class TestFlAnalyzeMeta(unittest.TestCase):

    def test_meta_has_plate(self):
        lidar, printer = make_lidar()
        lidar.job_ctx = {"plate": "Cool Plate"}
        lidar.job_ctx_time = printer.reactor.monotonic()
        lidar.fl = {"id": "f1", "file": "a.gcode", "filament": "PLA",
                    "filament_name": "PLA", "strips": [100.0], "y0": 50.0,
                    "y1": 60.0, "step": 0.5, "z_before": 3.0,
                    "z_after": 3.2, "height": 0.2, "objects": []}
        lidar._fl_z_offset = lambda: 0.0
        lidar._fl_key = lambda fl: "PLA|0.4"
        lidar._svc = Recorder(raises=command_error("stop"))
        gcode = printer.lookup_object("gcode")
        lidar._fl_analyze(FakeGCmd(gcode, "X"))
        req = lidar._svc.calls[0][0][0]
        self.assertEqual(req["cmd"], "fl_analyze")
        self.assertEqual(req["meta"]["plate"], "Cool Plate")
        self.assertIs(req["meta"]["corrmap_applied"], False)

    def test_meta_says_map_applied(self):
        # review fix: the service folds residual + applied map, so it needs
        # to know that this print's mesh had the map taken off
        lidar, printer = make_lidar()
        printer.add_object("output_pin First_Layer_Learn", FakePin(1))
        lidar.job_ctx = {"plate": "Cool Plate"}
        lidar.job_ctx_time = printer.reactor.monotonic()
        gcode = printer.lookup_object("gcode")
        lidar._svc = Recorder(result={"ok": True, "cell": 10.0,
                                      "cells": CELLS})
        lidar._corrmap_apply(FakeGCmd(gcode, "X"), XS, YS, MATRIX)
        lidar.fl = {"id": "f1", "file": "a.gcode", "filament": "PLA",
                    "filament_name": "PLA", "strips": [100.0], "y0": 50.0,
                    "y1": 60.0, "step": 0.5, "z_before": 3.0,
                    "z_after": 3.2, "height": 0.2, "objects": []}
        lidar._fl_z_offset = lambda: 0.0
        lidar._fl_key = lambda fl: "PLA|0.4"
        lidar._svc = Recorder(raises=command_error("stop"))
        lidar._fl_analyze(FakeGCmd(gcode, "X"))
        self.assertIs(lidar._svc.calls[0][0][0]["meta"]["corrmap_applied"],
                      True)
        # another plate (or job): not this map
        lidar.job_ctx = {"plate": "Textured PEI Plate"}
        lidar._fl_analyze(FakeGCmd(gcode, "X"))
        self.assertIs(lidar._svc.calls[1][0][0]["meta"]["corrmap_applied"],
                      False)


# --- service: fl_report per plate, corrmap_get --------------------------
class TestServiceCorrmap(unittest.TestCase):

    def setUp(self):
        import lidar
        import lidar_service
        self.lidar_mod, self.ls = lidar, lidar_service
        self.dir = tempfile.mkdtemp(prefix="lidar_corrmap_test_")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.coarse = []
        real_analyze, real_html = lidar.fl_analyze, lidar_service.fl_html

        def fl_analyze(plan, before, after):
            return ({"ok": True, "coarse": list(self.coarse)}, {})

        def restore():
            lidar.fl_analyze = real_analyze
            lidar_service.fl_html = real_html
        self.addCleanup(restore)
        lidar.fl_analyze = fl_analyze
        lidar_service.fl_html = lambda *a: "<html></html>"

    def _report(self, plate, coarse, fid="f1", applied=None):
        self.coarse = coarse
        fl = {"before": {100.0: {50.0: [0.0]}},
              "after": {100.0: {50.0: [0.0]}}}
        plan = {"height": 0.2, "objects": []}
        meta = {"time": "2026-12-21T10:00"}
        if applied is not None:
            meta["corrmap_applied"] = applied
        if plate is not None:
            meta["plate"] = plate
        return self.ls.fl_report(self.dir, fid, plan, fl, meta)

    def _map(self):
        with open(os.path.join(self.dir, "firstlayer", "corrmap.json")) as f:
            return json.load(f)

    def _get(self, plate):
        class Mw:
            def call(self, msg, timeout=15.0):
                return {}
        svc = self.ls.Service(mw=Mw(), data_dir=self.dir)
        return svc.handle({"cmd": "corrmap_get", "plate": plate})

    def test_fl_report_writes_per_plate(self):
        # coarse entries: cell centre x, y (mm), value, points
        self._report("Cool Plate", [[155.0, 175.0, 0.02, 30]])
        self._report("Textured PEI Plate", [[155.0, 175.0, -0.01, 30]],
                     "f2")
        self._report("Cool Plate", [[155.0, 175.0, 0.04, 30],
                                    [25.0, 35.0, 0.01, 30]], "f3")
        cm = self._map()
        self.assertEqual(cm["version"], 2)
        cool = cm["plates"]["Cool Plate"]
        pei = cm["plates"]["Textured PEI Plate"]
        self.assertEqual(cool["15,17"][1], 2)
        self.assertAlmostEqual(cool["15,17"][0], 0.7 * 0.02 + 0.3 * 0.04)
        self.assertEqual(cool["2,3"], [0.01, 1])
        self.assertEqual(pei, {"15,17": [-0.01, 1]})

    def test_learned_map_converges_to_the_error(self):
        # review fix: the residuals are measured on prints whose mesh had
        # the map taken off; folding them alone settles at half the error
        err = {(15, 17): 0.03, (2, 3): -0.03}
        for k in range(40):
            try:
                cells = self._map()["plates"]["Cool Plate"]
            except (IOError, OSError, KeyError):
                cells = {}
            grid = corrmap_grid(cells)
            coarse = [[(i + 0.5) * 10.0, (j + 0.5) * 10.0,
                       e - grid.get((i, j), 0.0), 30]
                      for (i, j), e in err.items()]
            self._report("Cool Plate", coarse, "f%d" % k,
                         applied=bool(grid))
        grid = corrmap_grid(self._map()["plates"]["Cool Plate"])
        for c, e in err.items():
            self.assertAlmostEqual(grid[c], e, delta=0.002)

    def test_fl_report_no_plate_is_unknown(self):
        self._report(None, [[5.0, 5.0, 0.01, 30]])
        self.assertEqual(self._map()["plates"], {"unknown": {"0,0":
                                                             [0.01, 1]}})

    def test_fl_report_migrates_v1(self):
        d = os.path.join(self.dir, "firstlayer")
        os.makedirs(d)
        with open(os.path.join(d, "corrmap.json"), "w") as f:
            json.dump({"cell": 10.0, "cells": {"155,175": [0.02, 4]}}, f)
        self._report("Cool Plate", [[155.0, 175.0, 0.01, 30]])
        cm = self._map()
        self.assertEqual(cm["plates"]["unknown"], {"15,17": [0.02, 4]})
        self.assertEqual(cm["plates"]["Cool Plate"], {"15,17": [0.01, 1]})

    def test_corrmap_get(self):
        self._report("Cool Plate", [[155.0, 175.0, 0.02, 30]])
        res = self._get("Cool Plate")
        self.assertEqual(res, {"ok": True, "cell": 10.0,
                               "cells": {"15,17": [0.02, 1]}})
        self.assertEqual(self._get("Other")["cells"], {})

    def test_corrmap_get_no_file(self):
        res = self._get("Cool Plate")
        self.assertEqual(res, {"ok": True, "cell": 10.0, "cells": {}})

    def test_corrmap_get_v1_file(self):
        d = os.path.join(self.dir, "firstlayer")
        os.makedirs(d)
        with open(os.path.join(d, "corrmap.json"), "w") as f:
            json.dump({"cell": 10.0, "cells": {"155,175": [0.02, 4]}}, f)
        self.assertEqual(self._get("unknown")["cells"],
                         {"15,17": [0.02, 4]})


if __name__ == "__main__":
    unittest.main()
