"""lidar.py reads the per-filament data through the optional filament_store
plugin and writes to the exact key (Lidar._fstore, _fs_lookup, _fl_key,
_fl_ramp_for, _fl_bias_for, _fl_ramp_store, _pf_save_pa).

Reads (line ramp, LiDAR bias, filament key) go through
printer.lookup_object("filament_store"): alias and " vN" hits count.
Without the plugin only the exact key counts. A PA from a calibration is
saved per filament (filament_pa) and applied live; lidar_pa is not written.
"""
import ast
import unittest

import regress_fakes as fakes
import filament_store  # noqa: E402  (klipper/ on sys.path via fakes)


class FakeStore:
    """What lidar.py uses of the plugin, with the real resolution rules."""

    def __init__(self, saved):
        self.saved = saved
        self.calls = []

    def key(self, name, ftype=""):
        # the full key with the nozzle (no nozzle saved: 0.4)
        k = filament_store.filament_key(name, ftype)
        if filament_store.split_key(k)[1] is None:
            k += "|0.4"
        return k

    def lookup(self, dataset, key, plate=None):
        self.calls.append((dataset, key, plate))
        table = self.saved.get(dataset)
        if dataset == "fl_bias":
            table = (table or {}).get(plate) if plate else None
        return filament_store.resolve(table, key,
                                      self.saved.get("filament_alias"))


class Gcode(fakes.Gcode):
    def __init__(self):
        fakes.Gcode.__init__(self)
        self.said = []

    def respond_info(self, m):
        self.said.append(m)


def make(saved, plugin=True):
    objs = {"save_variables": fakes.Obj(allVariables=saved)}
    if plugin:
        objs["filament_store"] = FakeStore(saved)
    return fakes.make_lidar(objs, gcode=Gcode())


class Reads(unittest.TestCase):
    SAVED = {"fl_line_ramp": {"X": [-0.8, -1.2, -0.9]},
             "fl_bias": {"dark_plate": {"X": -0.037}},
             "filament_alias": {"Y": "X"}}

    def test_ramp_and_bias_by_version_with_the_plugin(self):
        L = make(self.SAVED)
        self.assertAlmostEqual(L._fl_ramp_for("X_v2"), -0.0009)
        self.assertEqual(L._fl_bias_for("dark_plate", "X_v2"), -0.037)
        self.assertIsNone(L._fl_bias_for("rough_plate", "X_v2"))
        self.assertIsNone(L._fl_bias_for(None, "X_v2"))
        self.assertIsNone(L._fl_ramp_for("Z"))
        self.assertIn(("fl_bias", "X_v2", "dark_plate"),
                      L.printer.objs["filament_store"].calls)

    def test_ramp_and_bias_by_alias_with_the_plugin(self):
        L = make(self.SAVED)
        self.assertAlmostEqual(L._fl_ramp_for("Y"), -0.0009)
        self.assertEqual(L._fl_bias_for("dark_plate", "Y"), -0.037)

    def test_without_the_plugin_only_exact_keys_count(self):
        L = make(self.SAVED, plugin=False)
        self.assertAlmostEqual(L._fl_ramp_for("X"), -0.0009)
        self.assertEqual(L._fl_bias_for("dark_plate", "X"), -0.037)
        self.assertIsNone(L._fl_ramp_for("X_v2"))
        self.assertIsNone(L._fl_bias_for("dark_plate", "X_v2"))
        self.assertIsNone(L._fl_ramp_for("Y"))
        self.assertIsNone(L._fl_bias_for("dark_plate", "Y"))
        self.assertIsNone(L._fl_bias_for("rough_plate", "X"))

    def test_without_the_plugin_or_saved_variables(self):
        L = fakes.make_lidar({}, gcode=Gcode())
        self.assertIsNone(L._fl_ramp_for("X"))
        self.assertIsNone(L._fl_bias_for("dark_plate", "X"))

    def test_key(self):
        for plugin in (True, False):
            L = make({}, plugin)
            self.assertEqual(L._fl_key({"filament_name": 'PLA "Matte" @My'
                                        ' Printer', "filament": "PLA"}),
                             "PLA_Matte_@My_Printer|0.4", plugin)
            self.assertEqual(L._fl_key({"filament_name": "",
                                        "filament": "PLA"}), "PLA|0.4",
                             plugin)
            self.assertEqual(L._fl_key({}), "unknown|0.4", plugin)


class Writes(unittest.TestCase):
    def test_pa_saved_per_filament(self):
        L = make({})
        L._pf_save_pa("PLA_Matte", {"pa": 0.042}, "camera")
        s = "\n".join(L.gcode.scripts)
        self.assertIn("SET_PRESSURE_ADVANCE ADVANCE=0.0420", s)
        self.assertIn("SAVE_VARIABLE VARIABLE=filament_pa "
                      "VALUE=\"{'PLA_Matte':0.042}\"", s)
        self.assertNotIn("lidar_pa", s)
        self.assertIn("PLA_Matte", L.gcode.said[-1])

    def test_pa_keeps_the_other_filaments(self):
        saved = {"filament_pa": {"PETG": 0.05, "PLA_Matte": 0.03}}
        L = make(saved)
        L._pf_save_pa("PLA_Matte", {"pa": 0.0404}, "LiDAR")
        line = [l for l in "\n".join(L.gcode.scripts).splitlines()
                if l.startswith("SAVE_VARIABLE")][0]
        val = ast.literal_eval(line.split("VALUE=", 1)[1].strip('"'))
        self.assertEqual(val, {"PETG": 0.05, "PLA_Matte": 0.0404})

    def test_writes_stay_on_the_exact_key(self):
        # a line ramp fitted for "X_v2" is stored under "X_v2", not under the
        # "X" the read fell back to
        saved = {"fl_line_ramp": {"X": [-1.0]}}
        L = make(saved)
        L._fl_ramp_store("X_v2", {"ok": True, "line_ramp": -0.7,
                                  "line_ramp_fitted": True})
        val = ast.literal_eval(L.gcode.scripts[-1].split("VALUE=", 1)[1]
                               .strip('"'))
        self.assertEqual(val, {"X": [-1.0], "X_v2": [-0.7]})


if __name__ == "__main__":
    unittest.main(verbosity=2)
