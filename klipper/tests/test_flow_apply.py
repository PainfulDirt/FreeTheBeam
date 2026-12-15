"""lidar.example.cfg's _LIDAR_FLOW_APPLY and _LIDAR_PRINT_SCAN rendered like
Klipper does (jinja2 with { } delimiters). _LIDAR_FLOW_APPLY is a wrapper of
filament_store.py's FILAMENT_APPLY now (the flow arithmetic: flow per
filament corrected by the learned fl_zoffset, clamped, 100 % in the
calibration print, is tested in test_filament_store.py); key_of() gives the
key START_PRINT's filament step uses for a slicer name. The PA/flow print's
bare step in START_PRINT (file prints only).
Skipped without jinja2."""
import configparser
import os
import re
import unittest

try:
    import jinja2
except ImportError:  # pragma: no cover
    jinja2 = None

import fake_klipper  # noqa: F401  (klipper/ on sys.path)
import filament_store  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, "..", "lidar.example.cfg")


def macro_source(name):
    """The macro's gcode as Klipper's config reader gets it (comment lines
    between sections dropped, indentation removed)."""
    cp = configparser.RawConfigParser(strict=False)
    cp.read(CFG)
    return cp.get("gcode_macro " + name, "gcode")


def render_flow_apply(params):
    """The (wrapper) macro _LIDAR_FLOW_APPLY rendered: its G-code lines."""
    env = jinja2.Environment("{%", "%}", "{", "}", extensions=["jinja2.ext.do"])
    t = env.from_string(macro_source("_LIDAR_FLOW_APPLY"))
    out = t.render(params=params, printer={})
    return [l.strip() for l in out.splitlines()
            if l.strip() and not l.strip().startswith("#")]


def key_of(name):
    """The key START_PRINT's filament step uses for a slicer name: the
    FILAMENT_APPLY line _LIDAR_FLOW_APPLY renders, through the plugin's own
    key rule (filament_store.filament_key)."""
    line = render_flow_apply({"FILAMENT_NAME": name})[0]
    got = re.match(r'FILAMENT_APPLY NAME="(.*)" TYPE=""$', line).group(1)
    return filament_store.filament_key(got)


def render_print_scan(filename, fl_check=0):
    env = jinja2.Environment("{%", "%}", "{", "}", extensions=["jinja2.ext.do"])
    t = env.from_string(macro_source("_LIDAR_PRINT_SCAN"))
    out = t.render(params={}, x=0, y0=0, y1=0, printer={
        "print_stats": {"filename": filename, "state": "printing"}, "extruder": {"target": 150.0},
        "output_pin First_Layer_Check": {"value": fl_check}})
    return [l.strip() for l in out.splitlines() if l.strip() and not l.strip().startswith("#")]


@unittest.skipIf(jinja2 is None, "jinja2 not installed")
class PrintScanTests(unittest.TestCase):
    def test_calibration_bare_step_in_start_print(self):
        self.assertEqual(render_print_scan("lidar_pa_flow_test.gcode", fl_check=1),
                         ["LIDAR_PA_FLOW_STEP STEP=BARE"])

    def test_other_print_first_layer_check(self):
        out = render_print_scan("part.gcode", fl_check=1)
        self.assertTrue(any(l.startswith("FIRST_LAYER_SCAN PHASE=before") for l in out))
        self.assertEqual(render_print_scan("part.gcode", fl_check=0), [])

    def test_lidar_pa_test_keeps_its_scan(self):
        env = jinja2.Environment("{%", "%}", "{", "}")
        t = env.from_string(macro_source("_LIDAR_PRINT_SCAN"))
        out = t.render(params={}, x=142.0, y0=97.0, y1=223.0, printer={
            "print_stats": {"filename": "lidar_pa_test.gcode",
                            "state": "printing"},
            "extruder": {"target": 220.0},
            "output_pin First_Layer_Check": {"value": 0}})
        lines = [l.strip() for l in out.splitlines() if l.strip()]
        self.assertEqual(lines, ["M104 S150",
                                 "LIDAR_SCAN NAME=pa_base X=142.0 Y0=97.0 Y1=223.0"])


@unittest.skipIf(jinja2 is None, "jinja2 not installed")
class FlowApplyWrapperTests(unittest.TestCase):
    """The macro only forwards to FILAMENT_APPLY."""

    def test_wrapper_renders_filament_apply(self):
        self.assertEqual(
            render_flow_apply({"FILAMENT_NAME": "PLA Matte",
                               "FILAMENT_TYPE": "PLA"}),
            ['FILAMENT_APPLY NAME="PLA Matte" TYPE="PLA"'])
        self.assertEqual(render_flow_apply({}),
                         ['FILAMENT_APPLY NAME="" TYPE=""'])

    def test_key_rule(self):
        self.assertEqual(key_of('PLA "Matte" @My Printer'),
                         "PLA_Matte_@My_Printer")
        self.assertEqual(key_of("PLA 'Matte'"), "PLA_Matte")


if __name__ == "__main__":
    unittest.main()
