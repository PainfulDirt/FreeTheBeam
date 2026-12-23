"""Nozzle keys in lidar.py: its per-filament data (fl_bias, fl_zoffset,
fl_line_ramp, lidar_flow, filament_pa) is read and written under
"<name>|<nozzle %.1f>". A value saved under an old key without "|"
(FreeTheBeam 0.6.0) is read as the 0.4 nozzle's when the new key has none;
other nozzles never read it; new values are always written under the new
key. Ported from the development K1 Max's tests (2026-12-21). Run from the
repo root:

    python3 -m unittest discover -s klipper/tests -p 'test_lidar_nozzle_keys.py'
"""
import ast
import logging
import shutil
import tempfile
import unittest

import klippy_stub as ks
from lidar_fixture import FakeGCmd, make_lidar, run_command


def setUpModule():
    logging.disable(logging.CRITICAL)


def tearDownModule():
    logging.disable(logging.NOTSET)


def saved_value(printer, var):
    """The VALUE of the last SAVE_VARIABLE VARIABLE=<var> script."""
    tag = "SAVE_VARIABLE VARIABLE=%s VALUE=" % (var,)
    for script in reversed(printer.lookup_object("gcode").scripts):
        for line in script.split("\n"):
            if line.startswith(tag):
                return ast.literal_eval(ast.literal_eval(line[len(tag):]))
    raise AssertionError("no SAVE_VARIABLE for %s" % (var,))


def with_store(saved):
    """A lidar with the real filament_store registered on its printer."""
    lidar, printer = make_lidar(saved=saved)
    mod = ks.load_plugin("klipper/filament_store.py")
    fs = mod.load_config(ks.FakeConfig({}, printer, name="filament_store"))
    printer.add_object("filament_store", fs)
    return lidar, printer


class TestKeyHelpers(unittest.TestCase):
    def setUp(self):
        self.lidar, self.printer = make_lidar()
        self.mod = self.lidar.module

    def test_legacy_key(self):
        lk = self.mod.legacy_filament_key
        self.assertEqual(lk("PLA|0.4"), "PLA")
        self.assertEqual(lk("PLA_@My_Printer|0.40"), "PLA_@My_Printer")
        self.assertIsNone(lk("PLA|0.6"))
        self.assertIsNone(lk("PLA"))
        self.assertIsNone(lk("|0.4"))

    def test_table_get(self):
        tg = self.mod.filament_table_get
        self.assertEqual(tg({"PLA": 1}, "PLA|0.4"), 1)
        self.assertEqual(tg({"PLA": 1, "PLA|0.4": 2}, "PLA|0.4"), 2)
        self.assertIsNone(tg({"PLA": 1}, "PLA|0.6"))
        self.assertIsNone(tg({"PLA": 1}, "PETG|0.4"))
        self.assertIsNone(tg(None, "PLA|0.4"))
        self.assertIsNone(tg("garbage", "PLA|0.4"))


class TestWithoutStore(unittest.TestCase):
    """No filament_store plugin: lidar.py builds and resolves keys itself."""

    def test_fl_key_appends_saved_nozzle(self):
        lidar, _ = make_lidar(saved={"nozzle_diameter": 0.6})
        self.assertEqual(lidar._fl_key({"filament_name": "PLA Basic"}),
                         "PLA_Basic|0.6")
        lidar, _ = make_lidar()
        self.assertEqual(lidar._fl_key({"filament_name": "PLA Basic"}),
                         "PLA_Basic|0.4")
        self.assertEqual(lidar._fl_key({}), "unknown|0.4")
        # an already full key (last_filament_name) is kept
        self.assertEqual(lidar._fl_key({"filament_name": "PLA|0.6"}),
                         "PLA|0.6")

    def test_bad_saved_nozzle_is_04(self):
        for bad in ("x", None, float("nan"), -1, 5.0):
            lidar, _ = make_lidar(saved={"nozzle_diameter": bad})
            self.assertEqual(lidar._fl_key({"filament_name": "PLA"}),
                             "PLA|0.4", bad)

    def test_pf_key(self):
        lidar, _ = make_lidar()
        self.assertEqual(lidar._pf_key({"filament_name": "PLA Basic"}),
                         "PLA_Basic|0.4")
        self.assertEqual(lidar._pf_key({"filament_type": "PETG"}),
                         "PETG|0.4")
        self.assertEqual(lidar._pf_key({}), "unknown|0.4")

    def test_old_key_read_as_04(self):
        lidar, _ = make_lidar(saved={
            "fl_bias": {"pei": {"PLA": -0.03}},
            "fl_zoffset": {"PLA": 0.012},
            "fl_line_ramp": {"PLA": [-0.9, -1.1]}})
        self.assertEqual(lidar._fl_bias_for("pei", "PLA|0.4"), -0.03)
        self.assertEqual(lidar._fs_lookup("fl_zoffset", "PLA|0.4"), 0.012)
        self.assertAlmostEqual(lidar._fl_ramp_for("PLA|0.4"), -0.001)

    def test_new_key_wins(self):
        lidar, _ = make_lidar(saved={
            "fl_bias": {"pei": {"PLA": -0.03, "PLA|0.4": -0.01}},
            "fl_zoffset": {"PLA": 0.012, "PLA|0.4": 0.02}})
        self.assertEqual(lidar._fl_bias_for("pei", "PLA|0.4"), -0.01)
        self.assertEqual(lidar._fs_lookup("fl_zoffset", "PLA|0.4"), 0.02)

    def test_no_fallback_for_other_nozzles(self):
        lidar, _ = make_lidar(saved={
            "fl_bias": {"pei": {"PLA": -0.03}},
            "fl_zoffset": {"PLA": 0.012},
            "fl_line_ramp": {"PLA": [-0.9]}})
        self.assertIsNone(lidar._fl_bias_for("pei", "PLA|0.6"))
        self.assertIsNone(lidar._fs_lookup("fl_zoffset", "PLA|0.6"))
        self.assertIsNone(lidar._fl_ramp_for("PLA|0.2"))

    def test_ramp_store_continues_old_list_under_new_key(self):
        lidar, printer = make_lidar(saved={"fl_line_ramp": {"PLA": [-1.0]}})
        res = {"ok": True, "line_ramp_fitted": True, "line_ramp": -0.8}
        lidar._fl_ramp_store("PLA|0.4", res)
        t = saved_value(printer, "fl_line_ramp")
        self.assertEqual(t["PLA|0.4"], [-1.0, -0.8])
        self.assertEqual(t["PLA"], [-1.0])
        lidar._fl_ramp_store("PLA|0.6", res)
        self.assertEqual(saved_value(printer, "fl_line_ramp")["PLA|0.6"],
                         [-0.8])

    def test_fl_feedback_writes_new_key(self):
        lidar, printer = make_lidar(saved={"fl_zoffset": {"PLA": 0.01}})
        printer.add_object("output_pin First_Layer_Learn",
                           _Pin(1))
        lidar.fl = {"filament_name": "PLA"}
        res = {"ok": True, "cells": 200, "height": 0.2, "error": 0.02,
               "p05": 0.15, "p95": 0.25, "drift": {"bare_rms": 0.01},
               "objects": []}
        g = FakeGCmd(printer.lookup_object("gcode"))
        lidar._fl_feedback(g, res, 0.01)
        t = saved_value(printer, "fl_zoffset")
        self.assertEqual(t["PLA|0.4"], 0.0)
        self.assertEqual(t["PLA"], 0.01)

    def test_pf_save_flow_reads_old_zoffset_writes_new_key(self):
        lidar, printer = make_lidar(saved={"fl_zoffset": {"PLA": 0.02},
                                           "lidar_flow": {"PLA": 0.95}})
        lidar._pf_save_flow("PLA|0.4", {"f": 0.97, "flow": 1.03}, "ir")
        t = saved_value(printer, "lidar_flow")
        self.assertEqual(t["PLA|0.4"]["z"], 0.02)
        self.assertEqual(t["PLA|0.4"]["f"], 0.97)
        self.assertEqual(t["PLA"], 0.95)
        lidar._pf_save_flow("PLA|0.6", {"f": 0.97, "flow": 1.03}, "ir")
        self.assertEqual(saved_value(printer, "lidar_flow")["PLA|0.6"]["z"],
                         0.0)

    def test_first_layer_bias_set_writes_new_key(self):
        lidar, printer = make_lidar(saved={
            "lidar_plate": "pei", "fl_bias": {"pei": {"PLA_Basic": -0.03}}})
        run_command(printer, "FIRST_LAYER_BIAS", VALUE="-0.02",
                    FILAMENT="PLA Basic")
        t = saved_value(printer, "fl_bias")
        self.assertEqual(t["pei"]["PLA_Basic|0.4"], -0.02)
        self.assertEqual(t["pei"]["PLA_Basic"], -0.03)

    def test_first_layer_bias_uses_last_filament_full_key(self):
        lidar, printer = make_lidar(saved={
            "lidar_plate": "pei", "last_filament_name": "PLA|0.6"})
        run_command(printer, "FIRST_LAYER_BIAS", VALUE="-0.02")
        self.assertEqual(saved_value(printer, "fl_bias"),
                         {"pei": {"PLA|0.6": -0.02}})

    def test_first_layer_bias_needs_a_filament(self):
        lidar, printer = make_lidar(saved={"lidar_plate": "pei"})
        with self.assertRaises(ks.command_error):
            run_command(printer, "FIRST_LAYER_BIAS", VALUE="-0.02")

    def test_first_layer_bias_clear_04_removes_old_key_too(self):
        lidar, printer = make_lidar(saved={
            "lidar_plate": "pei",
            "fl_bias": {"pei": {"PLA": -0.03, "PLA|0.4": -0.02,
                                "PETG": 0.01}}})
        run_command(printer, "FIRST_LAYER_BIAS", CLEAR="1", FILAMENT="PLA")
        self.assertEqual(saved_value(printer, "fl_bias"),
                         {"pei": {"PETG": 0.01}})

    def test_first_layer_bias_clear_other_nozzle_keeps_old_key(self):
        lidar, printer = make_lidar(saved={
            "lidar_plate": "pei", "nozzle_diameter": 0.6,
            "fl_bias": {"pei": {"PLA": -0.03, "PLA|0.6": -0.02}}})
        run_command(printer, "FIRST_LAYER_BIAS", CLEAR="1", FILAMENT="PLA")
        self.assertEqual(saved_value(printer, "fl_bias"),
                         {"pei": {"PLA": -0.03}})


class _Pin:
    def __init__(self, value):
        self.value = value

    def get_status(self, eventtime=None):
        return {"value": self.value}


class TestBenchmarkKeys(unittest.TestCase):
    """A benchmark file written before the nozzle keys holds an old key."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="lidar_bench_")
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def _rig(self, saved, bench):
        lidar, printer = make_lidar(saved=saved)
        lidar.data_dir = self.tmp
        lidar._bench_write(bench)
        lidar._bench_prompt = lambda b: None
        return lidar, printer

    def _bench(self, key, name):
        return {"job": "j1", "key": key, "filament_name": name,
                "saved": [], "superseded": [],
                "results": {"flow": {"ir": {"ok": True, "f": 0.97,
                                            "flow": 1.03}}}}

    def test_old_benchmark_key_saved_as_04(self):
        lidar, printer = self._rig({"last_filament_name": "PLA|0.4"},
                                   self._bench("PLA", "PLA"))
        run_command(printer, "LIDAR_FLOW_SAVE", METHOD="IR")
        self.assertEqual(list(saved_value(printer, "lidar_flow")),
                         ["PLA|0.4"])

    def test_benchmark_for_other_nozzle_refused(self):
        lidar, printer = self._rig({"last_filament_name": "PLA|0.6"},
                                   self._bench("PLA|0.4", "PLA"))
        with self.assertRaises(ks.command_error):
            run_command(printer, "LIDAR_FLOW_SAVE", METHOD="IR")

    def test_same_filament_and_nozzle_saved(self):
        lidar, printer = self._rig({"last_filament_name": "PLA|0.6"},
                                   self._bench("PLA|0.6", "PLA"))
        run_command(printer, "LIDAR_FLOW_SAVE", METHOD="IR")
        self.assertIn("PLA|0.6", saved_value(printer, "lidar_flow"))

    def test_supersede_matches_old_benchmark_key(self):
        lidar, printer = self._rig({}, self._bench("PLA", "PLA"))
        lidar._bench_supersede("flow", "PLA|0.4")
        self.assertEqual(lidar._bench_read()["superseded"], ["flow"])
        lidar._bench_write(self._bench("PLA", "PLA"))
        lidar._bench_supersede("flow", "PLA|0.6")
        self.assertEqual(lidar._bench_read()["superseded"], [])


class TestWithStore(unittest.TestCase):
    """filament_store present: its key() and lookup() are used."""

    def test_key_and_legacy_read(self):
        lidar, _ = with_store({"fl_bias": {"pei": {"PLA": -0.03}},
                               "fl_zoffset": {"PLA": 0.012}})
        key = lidar._fl_key({"filament_name": "PLA"})
        self.assertEqual(key, "PLA|0.4")
        self.assertEqual(lidar._fl_bias_for("pei", key), -0.03)
        self.assertEqual(lidar._fs_lookup("fl_zoffset", key), 0.012)

    def test_other_nozzle(self):
        lidar, _ = with_store({"nozzle_diameter": 0.6,
                               "fl_zoffset": {"PLA": 0.012}})
        key = lidar._fl_key({"filament_name": "PLA"})
        self.assertEqual(key, "PLA|0.6")
        self.assertIsNone(lidar._fs_lookup("fl_zoffset", key))
        self.assertEqual(lidar._pf_key({"filament_name": "PLA"}), "PLA|0.6")


if __name__ == "__main__":
    unittest.main()
