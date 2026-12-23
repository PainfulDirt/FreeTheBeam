"""filament_store: nozzle keys, clamps, export. Ported from the development
K1 Max's tests (2026-12-21), without its nozzle hours and shrinkage.

    python3 -m unittest discover -s klipper/tests -p test_filament_store_nozzle.py
"""
import json
import os
import shlex
import shutil
import tempfile
import unittest
from unittest import mock

from klippy_stub import (FakeConfig, FakePrinter, FakeSaveVariables,
                         command_error)
from plugin_fakes import (FakeGCmd, FakePrintStats,
                          FakeStartReport, ScriptedGCode, load)

OLD = {  # values saved by 0.6.0 (keys without a nozzle)
    "fl_zoffset": {"PLA_@My_Printer": 0.0152},
    "lidar_flow": {"PLA_Matte_@My_Printer": {
        "f": 0.9615, "dfdh": 0.0, "z": 0.0, "t": "2026-11-08",
        "source": "bands_user"}},
}


class FakePin:
    def __init__(self, value):
        self.value = value

    def get_status(self, eventtime=None):
        return {"value": self.value}


class Rig:
    def __init__(self, variables=None, learn=None, state="standby",
                 filename=""):
        self.mod = load("filament_store")
        self.gcode = ScriptedGCode()
        self.printer = FakePrinter(gcode=self.gcode)
        self.sv = FakeSaveVariables(variables)
        self.printer.add_object("save_variables", self.sv)
        self.printer.add_object("print_stats",
                                FakePrintStats(state, filename))
        if learn is not None:
            self.printer.add_object("output_pin First_Layer_Learn",
                                    FakePin(learn))
        self.report = FakeStartReport()
        self.printer.add_object("start_report", self.report)
        self.fs = self.mod.load_config(
            FakeConfig({}, self.printer, name="filament_store"))
        self.gcode.on("SAVE_VARIABLE", self._save)

    def _save(self, line):
        params = dict(w.split("=", 1) for w in shlex.split(line)[1:])
        self.sv.cmd_SAVE_VARIABLE(FakeGCmd(params, self.gcode))

    def cmd(self, name, **params):
        self.gcode.commands[name](FakeGCmd(params, self.gcode))
        return self.gcode.responses

    def status(self):
        return self.fs.get_status(0.0)


class TestKeys(unittest.TestCase):
    def setUp(self):
        self.mod = load("filament_store")

    def test_split_key(self):
        sk = self.mod.split_key
        self.assertEqual(sk("PLA_@My_Printer"), ("PLA_@My_Printer", None))
        self.assertEqual(sk("PLA_@My_Printer|0.6"),
                         ("PLA_@My_Printer", 0.6))
        self.assertEqual(sk("A|B|0.6"), ("A|B", 0.6))
        self.assertEqual(sk("PETG|"), ("PETG|", None))
        self.assertEqual(sk("PETG|nan"), ("PETG|nan", None))
        self.assertEqual(sk("|0.4"), ("|0.4", None))

    def test_nozzle_text(self):
        self.assertEqual(self.mod.nozzle_text(0.4), "0.4")
        self.assertEqual(self.mod.nozzle_text(1), "1.0")
        self.assertEqual(self.mod.NOZZLE_SEP, "|")

    def test_key_appends_saved_nozzle(self):
        r = Rig({"nozzle_diameter": 0.6})
        self.assertEqual(r.fs.key("PLA @My Printer"),
                         "PLA_@My_Printer|0.6")
        r = Rig({})
        self.assertEqual(r.fs.key("PLA @My Printer"),
                         "PLA_@My_Printer|0.4")
        self.assertEqual(r.fs.key("", "PETG"), "PETG|0.4")
        self.assertEqual(r.fs.key("", ""), "unknown|0.4")

    def test_key_bad_saved_nozzle(self):
        for bad in ("abc", 0.0, 5.0, None, [0.4]):
            r = Rig({"nozzle_diameter": bad})
            self.assertEqual(r.fs.key("PLA"), "PLA|0.4", bad)

    def test_key_idempotent(self):
        r = Rig({"nozzle_diameter": 0.4})
        self.assertEqual(r.fs.key("PLA|0.6"), "PLA|0.6")
        self.assertEqual(r.fs.key(r.fs.key("PLA @My Printer")),
                         "PLA_@My_Printer|0.4")

    def test_key_prefers_applied_nozzle(self):
        r = Rig({"nozzle_diameter": 0.4})
        r.cmd("FILAMENT_APPLY", NAME="PLA", NOZZLE="0.6")
        self.assertEqual(r.fs.key("PETG"), "PETG|0.6")
        r.cmd("FILAMENT_APPLY", CLEAR="1")
        self.assertEqual(r.fs.key("PETG"), "PETG|0.4")

    def test_filament_key_unchanged(self):
        # export readers may mirror this normalisation
        self.assertEqual(self.mod.filament_key('My "best" PLA'), "My_best_PLA")
        self.assertEqual((self.mod.FLOW_MIN, self.mod.FLOW_MAX), (0.8, 1.2))


class TestResolve(unittest.TestCase):
    def setUp(self):
        self.resolve = load("filament_store").resolve

    def test_resolve_exact(self):
        self.assertEqual(self.resolve({"PLA|0.6": 1, "PLA": 2}, "PLA|0.6", {}),
                         (1, "PLA|0.6", "exact"))

    def test_resolve_legacy_04(self):
        t = {"PLA_@My_Printer": 0.0152}
        self.assertEqual(self.resolve(t, "PLA_@My_Printer|0.4", {}),
                         (0.0152, "PLA_@My_Printer", "legacy"))
        self.assertEqual(self.resolve(t, "PLA_@My_Printer|0.6", {}),
                         (None, None, None))

    def test_resolve_new_key_beats_legacy(self):
        t = {"PLA": 1, "PLA|0.4": 2}
        self.assertEqual(self.resolve(t, "PLA|0.4", {}), (2, "PLA|0.4",
                                                           "exact"))

    def test_resolve_version_and_alias(self):
        self.assertEqual(self.resolve({"PLA_Matte|0.4": 1},
                                      "PLA_Matte_v2|0.4", {}),
                         (1, "PLA_Matte|0.4", "version"))
        self.assertEqual(self.resolve({"PLA|0.6": 2}, "Silk|0.6",
                                      {"Silk": "PLA"}),
                         (2, "PLA|0.6", "alias"))
        self.assertEqual(self.resolve({"PLA_Matte_@My_Printer": 3},
                                      "PLA_Matte_@My_Printer_v2|0.4", {}),
                         (3, "PLA_Matte_@My_Printer", "legacy"))
        # an alias to a legacy key, on the 0.4 nozzle only
        self.assertEqual(self.resolve({"PLA": 4}, "Silk|0.4",
                                      {"Silk": "PLA"}),
                         (4, "PLA", "legacy"))
        self.assertEqual(self.resolve({"PLA": 4}, "Silk|0.6",
                                      {"Silk": "PLA"}),
                         (None, None, None))

    def test_resolve_key_without_nozzle_is_04(self):
        self.assertEqual(self.resolve({"PLA|0.4": 5}, "PLA", {}),
                         (5, "PLA|0.4", "exact"))
        self.assertEqual(self.resolve({"PLA": 6}, "PLA", {}),
                         (6, "PLA", "legacy"))

    def test_resolve_bad_tables(self):
        self.assertEqual(self.resolve(None, "PLA|0.4", {}), (None, None, None))
        self.assertEqual(self.resolve({"PLA|0.4": 1}, "PLA|0.4", None),
                         (1, "PLA|0.4", "exact"))


class TestApply(unittest.TestCase):
    def test_apply_nozzle_param(self):
        r = Rig({})
        r.cmd("FILAMENT_APPLY", NAME="PLA", NOZZLE="0.6")
        self.assertEqual(r.fs.cur_key, "PLA|0.6")
        self.assertEqual(r.status()["key"], "PLA|0.6")
        self.assertEqual(r.status()["nozzle"], 0.6)
        self.assertIn(
            "SAVE_VARIABLE VARIABLE=last_filament_name VALUE=\"'PLA|0.6'\"",
            r.gcode.lines)
        self.assertEqual(r.sv.allVariables["last_filament_name"], "PLA|0.6")

    def test_apply_bad_nozzle(self):
        for bad in ("abc", "0.05", "3", "nan"):
            r = Rig({})
            r.cmd("FILAMENT_APPLY", NAME="PLA", NOZZLE=bad)
            self.assertEqual(r.fs.cur_key, "PLA|0.4", bad)
            self.assertIn("!! Filament: NOZZLE=%s not understood, using 0.4"
                          % bad, r.gcode.responses)

    def test_apply_bad_nozzle_uses_saved(self):
        r = Rig({"nozzle_diameter": 0.6})
        r.cmd("FILAMENT_APPLY", NAME="PLA", NOZZLE="abc")
        self.assertEqual(r.fs.cur_key, "PLA|0.6")
        self.assertIn("!! Filament: NOZZLE=abc not understood, using 0.6",
                      r.gcode.responses)

    def test_apply_empty_nozzle_uses_saved(self):
        r = Rig({"nozzle_diameter": 0.6})
        r.cmd("FILAMENT_APPLY", NAME="PLA", NOZZLE="")
        self.assertEqual(r.fs.cur_key, "PLA|0.6")
        r = Rig({})
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertEqual(r.fs.cur_key, "PLA|0.4")

    def test_apply_legacy_values_on_04(self):
        r = Rig(dict(OLD, filament_pa={"PLA_@My_Printer": 0.04}), learn=1)
        r.cmd("FILAMENT_APPLY", NAME="PLA @My Printer", NOZZLE="0.4")
        self.assertIn("SET_GCODE_OFFSET Z=0.015", r.gcode.lines)
        self.assertIn("SET_PRESSURE_ADVANCE ADVANCE=0.0400 FORCE=1",
                      r.gcode.lines)
        self.assertEqual(r.status()["pa_source"], "PLA_@My_Printer")
        r = Rig(dict(OLD, filament_pa={"PLA_@My_Printer": 0.04}), learn=1)
        r.cmd("FILAMENT_APPLY", NAME="PLA @My Printer", NOZZLE="0.6")
        self.assertIn("SET_GCODE_OFFSET Z=0.000", r.gcode.lines)
        self.assertEqual(r.gcode.lines_starting("SET_PRESSURE_ADVANCE"), [])

    def test_flow_clamped(self):
        r = Rig({"lidar_flow": {"PLA|0.4": 0.5}})
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("M221 S125.0", r.gcode.lines)
        self.assertTrue(any("clamped" in m for m in r.gcode.responses),
                        r.gcode.responses)
        r = Rig({"lidar_flow": {"PLA|0.4": 2.0}})
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("M221 S83.3", r.gcode.lines)
        self.assertTrue(any("(clamped from 2.000)" in m
                            for m in r.gcode.responses), r.gcode.responses)

    def test_flow_not_clamped_says_nothing(self):
        r = Rig({"lidar_flow": {"PLA|0.4": 0.96}})
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("M221 S104.2", r.gcode.lines)
        self.assertFalse(any("clamped" in m for m in r.gcode.responses))

    def test_flow_unusable(self):
        for bad in (-1.0, 0.0, "abc", float("nan")):
            r = Rig({"lidar_flow": {"PLA|0.4": bad}})
            r.cmd("FILAMENT_APPLY", NAME="PLA")
            self.assertIn("M221 S100.0", r.gcode.lines, bad)

    def test_flow_factor_clamps_numbers(self):
        mod = load("filament_store")
        self.assertEqual(mod.flow_factor(0.5, 0.0), 0.8)
        self.assertEqual(mod.flow_factor(2.0, 0.0), 1.2)
        self.assertEqual(mod.flow_factor({"f": 2.0}, 0.0), 1.2)
        self.assertEqual(mod.flow_factor(0.97, 0.0), 0.97)

    def test_zoffset_clamped(self):
        r = Rig({"fl_zoffset": {"PLA|0.4": 0.5}}, learn=1)
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.150", r.gcode.lines)
        self.assertTrue(any("(clamped from +0.500)" in m
                            for m in r.gcode.responses), r.gcode.responses)
        r = Rig({"fl_zoffset": {"PLA|0.4": -0.5}}, learn=1)
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=-0.150", r.gcode.lines)
        self.assertEqual(r.report.steps[-1][1]["z_offset"], -0.15)

    def test_failed_m221_reported(self):
        r = Rig({})

        def fail(line):
            raise command_error("M221 refused")
        r.gcode.on("M221", fail)
        with mock.patch.object(r.mod.logging, "exception"):
            r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertIn("!! Filament: M221 S100.0 failed: M221 refused",
                      r.gcode.responses)
        name, kw = r.report.steps[-1]
        self.assertEqual(name, "filament")
        self.assertEqual(kw["failed"], ["M221 S100.0"])
        # the rest still ran
        self.assertIn("SET_GCODE_OFFSET Z=0.000", r.gcode.lines)

    def test_no_failed_when_all_ran(self):
        r = Rig({})
        r.cmd("FILAMENT_APPLY", NAME="PLA")
        self.assertNotIn("failed", r.report.steps[-1][1])


class TestStatusCommands(unittest.TestCase):
    def test_status_lists_nozzles(self):
        r = Rig(dict(OLD, filament_pa={"PETG|0.6": 0.05}))
        r.cmd("FILAMENT_STATUS")
        out = "\n".join(r.gcode.responses)
        self.assertIn("PLA_@My_Printer (0.4, old key): Z offset +0.015", out)
        self.assertIn("PETG (0.6): PA 0.0500", out)

    def test_status_nozzle_filter(self):
        r = Rig(dict(OLD, filament_pa={"PETG|0.6": 0.05}))
        r.cmd("FILAMENT_STATUS", NOZZLE="0.6")
        out = "\n".join(r.gcode.responses)
        self.assertIn("PETG (0.6)", out)
        self.assertNotIn("PLA_@My_Printer", out)

    def test_status_one(self):
        r = Rig({"filament_pa": {"PETG|0.6": 0.05}})
        r.cmd("FILAMENT_STATUS", NAME="PETG", NOZZLE="0.6")
        out = "\n".join(r.gcode.responses)
        self.assertIn("Filament PETG (0.6): START_PRINT would use", out)
        self.assertIn("Pressure advance 0.0500", out)

    def test_alias_strips_nozzle(self):
        r = Rig({})
        r.cmd("FILAMENT_ALIAS", NAME="Silk|0.6", TO="PLA|0.6")
        self.assertEqual(r.sv.allVariables["filament_alias"], {"Silk": "PLA"})


class TestExport(unittest.TestCase):
    def setUp(self):
        self.mod = load("filament_store")

    def test_export_payload(self):
        v = dict(OLD, filament_pa={"PETG|0.6": 0.05})
        p = self.mod.export_payload(v, now=0.0)
        self.assertEqual(p["version"], 1)
        self.assertRegex(p["exported"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d$")
        f = p["filaments"]
        self.assertEqual(f["PLA_@My_Printer|0.4"]["z_offset"], 0.0152)
        self.assertEqual(f["PLA_Matte_@My_Printer|0.4"]["flow"], 0.9615)
        self.assertEqual(f["PETG|0.6"], {"pa": 0.05, "flow": None,
                                         "z_offset": None})
        self.assertEqual(sorted(f), ["PETG|0.6", "PLA_@My_Printer|0.4",
                                     "PLA_Matte_@My_Printer|0.4"])

    def test_export_new_key_wins(self):
        v = {"filament_pa": {"PLA": 0.03, "PLA|0.4": 0.05},
             "lidar_flow": {"PLA": 0.95}}
        f = self.mod.export_payload(v)["filaments"]
        self.assertEqual(f, {"PLA|0.4": {"pa": 0.05, "flow": 0.95,
                                         "z_offset": None}})

    def test_export_values(self):
        v = {"lidar_flow": {"A|0.4": 2.0, "B|0.4": "x",
                            "C|0.4": {"f": 1.0, "dfdh": 1.0, "z": 0.0}},
             "fl_zoffset": {"C|0.4": 0.05, "D|0.4": 0.5},
             "filament_pa": {"A|0.4": "bad"}}
        f = self.mod.export_payload(v)["filaments"]
        self.assertEqual(f["A|0.4"]["flow"], 1.2)
        self.assertIsNone(f["A|0.4"]["pa"])
        self.assertIsNone(f["B|0.4"]["flow"])
        # corrected to the filament's own Z offset: 1.0 + 1.0 * (0 - 0.05)
        self.assertAlmostEqual(f["C|0.4"]["flow"], 0.95)
        self.assertEqual(f["D|0.4"]["z_offset"], 0.15)

    def test_export_ignores_corrupt_tables(self):
        p = self.mod.export_payload({"filament_pa": "oops", "lidar_flow": None})
        self.assertEqual(p["filaments"], {})
        self.assertEqual(self.mod.export_payload(None)["filaments"], {})

    def test_export_writes_atomically(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp)
        r = Rig(dict(OLD))
        r.fs.export_path = os.path.join(tmp, "filament_store_export.json")
        r.cmd("FILAMENT_STORE_EXPORT")
        with open(r.fs.export_path) as f:
            data = json.load(f)
        self.assertEqual(data["version"], 1)
        self.assertEqual(len(data["filaments"]), 2)
        self.assertEqual(os.listdir(tmp), ["filament_store_export.json"])
        self.assertTrue(any(r.fs.export_path in m and "2 filament" in m
                            for m in r.gcode.responses), r.gcode.responses)

    def test_export_write_failure_is_command_error(self):
        r = Rig(dict(OLD))
        r.fs.export_path = "/nonexistent-dir/x/export.json"
        with mock.patch.object(r.mod.logging, "exception"):
            with self.assertRaises(command_error):
                r.cmd("FILAMENT_STORE_EXPORT")


class TestExportPath(unittest.TestCase):
    """FreeTheBeam: the export goes next to printer.cfg, or export_path."""

    def test_default_next_to_printer_cfg(self):
        mod = load("filament_store")
        printer = FakePrinter(gcode=ScriptedGCode())
        printer.start_args["config_file"] = "/home/pi/printer_data/config/" \
            "printer.cfg"
        fs = mod.load_config(FakeConfig({}, printer, name="filament_store"))
        self.assertEqual(fs.export_path, "/home/pi/printer_data/config/"
                         "filament_store_export.json")

    def test_option(self):
        mod = load("filament_store")
        printer = FakePrinter(gcode=ScriptedGCode())
        fs = mod.load_config(FakeConfig({"export_path": "/tmp/x.json"},
                                        printer, name="filament_store"))
        self.assertEqual(fs.export_path, "/tmp/x.json")

    def test_status_has_no_hours(self):
        self.assertEqual(sorted(Rig({}).status()),
                         ["key", "nozzle", "pa", "pa_source"])


if __name__ == "__main__":
    unittest.main()
