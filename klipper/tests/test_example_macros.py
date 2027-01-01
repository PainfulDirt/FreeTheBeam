"""The switch macros in klipper/lidar.example.cfg must work without the
[output_pin] switches (mainline Klipper has no virtual pins): then they read
the saved variables instead. Rendered with jinja2 the way Klipper does."""
import configparser
import os
import unittest

try:
    import jinja2
except ImportError:  # pragma: no cover
    jinja2 = None

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, "..", "lidar.example.cfg")


class Status(dict):
    """printer[...] like Klipper's GetStatusWrapperJinja: a missing object
    raises KeyError (jinja2 makes it undefined), `in` works."""


def load_macros():
    cp = configparser.RawConfigParser(strict=False)
    cp.read(CFG)
    return dict((s, cp.get(s, "gcode")) for s in cp.sections()
                if cp.has_option(s, "gcode"))


def render(section, saved, pins=None, params=None, fstore=None,
           status=None, **variables):
    env = jinja2.Environment("{%", "%}", "{", "}")
    printer = Status({
        "save_variables": {"variables": saved},
        "gcode_macro LIDAR_MESH": {"print_level": 3},
        "print_stats": {"filename": variables.pop("filename", "part.gcode"),
                        "state": variables.pop("state", "printing")},
        "configfile": {"settings": {"extruder": {"pressure_advance": 0.04}}},
        "toolhead": {"homed_axes": "xyz"},
        "heater_bed": {"target": 60.0},
        "extruder": {"target": 220.0},
        "lidar": {"first_layer_armed": variables.pop("armed", False)},
    })
    if fstore is not None:
        printer["filament_store"] = fstore
    printer.update(status or {})
    for name, value in (pins or {}).items():
        printer["output_pin " + name] = {"value": value}
    ctx = dict(variables, printer=printer, params=params or {})
    out = env.from_string(load_macros()[section]).render(**ctx)
    return [ln.strip() for ln in out.splitlines() if ln.strip()]


@unittest.skipIf(jinja2 is None, "jinja2 not installed")
class SwitchesWithoutPins(unittest.TestCase):
    def test_mesh_switch_from_saved_variable(self):
        out = render("gcode_macro _LIDAR_START_PRINT_MESH",
                     {"sw_lidar_mesh": 1})
        self.assertEqual(out, ["LIDAR_BED_MESH LEVEL=3 ADAPTIVE=1 FALLBACK=1"])

    def test_mesh_switch_off_without_pin_or_variable(self):
        out = render("gcode_macro _LIDAR_START_PRINT_MESH", {})
        self.assertEqual(out, ["BED_MESH_CALIBRATE ADAPTIVE=1"])

    def test_probe_mesh_keeps_the_callers_other_params(self):
        # Simple AF's _START_PRINT_BED_MESH calls BED_MESH_CALIBRATE with
        # START_PRINT=1; the installer's hook puts this macro in its place
        out = render("gcode_macro _LIDAR_START_PRINT_MESH", {},
                     params={"ADAPTIVE": "0", "START_PRINT": "1"})
        self.assertEqual(out, ["BED_MESH_CALIBRATE ADAPTIVE=0 START_PRINT=1"])

    def test_pin_wins_over_saved_variable(self):
        out = render("gcode_macro _LIDAR_START_PRINT_MESH",
                     {"sw_lidar_mesh": 0}, pins={"LiDAR_Mesh": 1.0})
        self.assertEqual(out, ["LIDAR_BED_MESH LEVEL=3 ADAPTIVE=1 FALLBACK=1"])

    def test_first_layer_check_from_saved_variable(self):
        out = render("gcode_macro _LIDAR_PRINT_SCAN",
                     {"sw_first_layer_check": 1}, x=0, y0=0, y1=0)
        self.assertTrue(out[-1].startswith("FIRST_LAYER_SCAN PHASE=before"),
                        out)
        self.assertEqual(render("gcode_macro _LIDAR_PRINT_SCAN", {},
                                x=0, y0=0, y1=0), [])

    def test_old_filament_macros_are_filament_apply(self):
        # the learned offset and flow moved to filament_store.py (0.6.0);
        # the 0.5 macro names stay as wrappers
        for m in ("_FIRST_LAYER_OFFSET", "_LIDAR_FLOW_APPLY"):
            out = render("gcode_macro " + m, {}, params={
                "FILAMENT_NAME": "PLA Matte", "FILAMENT_TYPE": "PLA"})
            self.assertEqual(out, ['FILAMENT_APPLY NAME="PLA Matte"'
                                   ' TYPE="PLA"'], m)

    def test_first_layer_scan_passes_the_print_area(self):
        out = render("gcode_macro _LIDAR_PRINT_SCAN",
                     {"sw_first_layer_check": 1}, x=0, y0=0, y1=0,
                     params={"PRINT_MIN": "90.5,80", "PRINT_MAX": "200,170"})
        self.assertTrue(out[-1].endswith(
            " PRINT_MIN=90.5,80 PRINT_MAX=200,170"), out)
        out = render("gcode_macro _LIDAR_PRINT_SCAN",
                     {"sw_first_layer_check": 1}, x=0, y0=0, y1=0,
                     params={"PRINT_MIN": "90.5,80"})
        self.assertNotIn("PRINT_MIN", out[-1])

    def test_preflight_runs_with_a_lidar_switch_on(self):
        sw = {"gcode_macro _LIDAR_SWITCHES": {"map": {
            "LiDAR_Mesh": "sw_lidar_mesh",
            "First_Layer_Check": "sw_first_layer_check",
            "First_Layer_Learn": "sw_first_layer_learn"}}}
        ctx = dict(switches=["LiDAR_Mesh", "First_Layer_Check",
                             "First_Layer_Learn"], status=sw,
                   rawparams='PLATE="Cool Plate" NOZZLE=0.4')
        self.assertEqual(render("gcode_macro _LIDAR_PREFLIGHT", {}, **ctx),
                         [])
        out = render("gcode_macro _LIDAR_PREFLIGHT",
                     {"sw_first_layer_learn": 1}, **ctx)
        self.assertEqual(out, ['LIDAR_PREFLIGHT PLATE="Cool Plate"'
                               ' NOZZLE=0.4'])
        out = render("gcode_macro _LIDAR_PREFLIGHT", {},
                     pins={"LiDAR_Mesh": 1.0}, **ctx)
        self.assertEqual(len(out), 1)

    def test_failed_preflight_skips_the_lidar_steps(self):
        st = {"lidar": {"preflight_ok": False, "first_layer_armed": False}}
        out = render("gcode_macro _LIDAR_START_PRINT_MESH",
                     {"sw_lidar_mesh": 1}, status=st)
        self.assertEqual(out[-1], "BED_MESH_CALIBRATE ADAPTIVE=1")
        self.assertIn("pre-flight failed", out[0])
        self.assertEqual(render("gcode_macro _LIDAR_PRINT_SCAN",
                                {"sw_first_layer_check": 1}, x=0, y0=0,
                                y1=0, status=st), [])
        # not run (None) or passed: the LiDAR steps run
        for ok in (None, True):
            st = {"lidar": {"preflight_ok": ok, "first_layer_armed": False}}
            out = render("gcode_macro _LIDAR_START_PRINT_MESH",
                         {"sw_lidar_mesh": 1}, status=st)
            self.assertEqual(out, ["LIDAR_BED_MESH LEVEL=3 ADAPTIVE=1"
                                   " FALLBACK=1"], ok)
            out = render("gcode_macro _LIDAR_PRINT_SCAN",
                         {"sw_first_layer_check": 1}, x=0, y0=0, y1=0,
                         status=st)
            self.assertTrue(out[-1].startswith("FIRST_LAYER_SCAN"), ok)

    def test_plate_check_last_in_print_scan(self):
        params = {"PLATE": "Textured PEI"}
        out = render("gcode_macro _LIDAR_PRINT_SCAN",
                     {"sw_first_layer_check": 1, "sw_plate_check": 1},
                     x=0, y0=0, y1=0, params=params)
        self.assertTrue(out[-2].startswith("FIRST_LAYER_SCAN"), out)
        self.assertEqual(out[-1],
                         'LIDAR_PLATE_CHECK PLATE="Textured PEI" ABORT=1')
        out = render("gcode_macro _LIDAR_PRINT_SCAN", {}, x=0, y0=0, y1=0,
                     pins={"Plate_Check": 1.0})
        self.assertEqual(out, ['LIDAR_PLATE_CHECK PLATE="" ABORT=1'])
        # off, or outside a print: nothing
        self.assertEqual(render("gcode_macro _LIDAR_PRINT_SCAN", {},
                                x=0, y0=0, y1=0), [])
        self.assertEqual(render("gcode_macro _LIDAR_PRINT_SCAN",
                                {"sw_plate_check": 1}, x=0, y0=0, y1=0,
                                state="standby"), [])

    def test_soak_hook(self):
        self.assertEqual(render("gcode_macro _LIDAR_SOAK", {}, options=""),
                         [])
        out = render("gcode_macro _LIDAR_SOAK", {"sw_lidar_soak": 1},
                     options="")
        self.assertEqual(out, ["LIDAR_SOAK"])
        out = render("gcode_macro _LIDAR_SOAK", {}, options="INTERVAL=30",
                     pins={"LiDAR_Soak": 1.0})
        self.assertEqual(out, ["LIDAR_SOAK INTERVAL=30"])

    def test_purge_hook(self):
        area = {"PRINT_MIN": "100,100", "PRINT_MAX": "200,200"}
        # off: your purge, or nothing
        self.assertEqual(render("gcode_macro _LIDAR_PURGE", {},
                                params=area, line_purge="LINE_PURGE"),
                         ["LINE_PURGE"])
        self.assertEqual(render("gcode_macro _LIDAR_PURGE", {},
                                params=area, line_purge=""), [])
        # on: the patch, your purge as its fallback
        out = render("gcode_macro _LIDAR_PURGE", {"sw_purge_check": 1},
                     params=area, line_purge="LINE_PURGE")
        self.assertEqual(out, ['LIDAR_PURGE_CHECK PRINT_MIN=100,100'
                               ' PRINT_MAX=200,200 FALLBACK="LINE_PURGE"'])
        out = render("gcode_macro _LIDAR_PURGE", {}, params=area,
                     line_purge="", pins={"Purge_Check": 1.0})
        self.assertEqual(out, ['LIDAR_PURGE_CHECK PRINT_MIN=100,100'
                               ' PRINT_MAX=200,200 FALLBACK=""'])
        # on without the print area: your purge
        self.assertEqual(render("gcode_macro _LIDAR_PURGE",
                                {"sw_purge_check": 1},
                                line_purge="LINE_PURGE"), ["LINE_PURGE"])

    def test_purge_patch_macro(self):
        st = {"configfile": {"settings": {"extruder": {
            "filament_diameter": 1.75}}},
            "toolhead": {"max_velocity": 300.0}}
        out = render("gcode_macro _LIDAR_PURGE_PATCH", {}, status=st,
                     spacing=0.45, speed=20,
                     params={"X": "100", "Y": "80", "W": "20", "D": "12",
                             "HEIGHT": "0.2"})
        self.assertEqual(out[:4], ["SAVE_GCODE_STATE NAME=_lidar_purge_patch",
                                   "G90", "M83", "G0 X100.0 Y77.0 F9000.0"])
        self.assertEqual(out[4], "G0 Z0.2 F1200")
        self.assertTrue(out[5].startswith("G1 X120.0 E"), out[5])
        rows = [ln for ln in out if ln.startswith("G1 Y")]
        self.assertEqual(len(rows), int(12 / 0.45) + 1)
        self.assertEqual(out[-1], "RESTORE_GCODE_STATE"
                         " NAME=_lidar_purge_patch")
        # the patch's rows stay inside it
        ys = [float(ln.split("Y")[1].split()[0]) for ln in rows]
        self.assertGreaterEqual(min(ys), 80.0)
        self.assertLessEqual(max(ys), 92.0)
        # the prime line twice the flow of a row, the rows alternating; in
        # all about the patch's volume plus the prime line (filament mm)
        e = 0.2 * 0.45 / (3.14159 * (1.75 / 2) ** 2)
        ex = [ln for ln in out if ln.startswith("G1 X")]
        es = [float(ln.split(" E")[1].split()[0]) for ln in ex]
        self.assertAlmostEqual(es[0], 20 * e * 2, places=4)
        for v in es[1:]:
            self.assertAlmostEqual(v, 20 * e, places=4)
        xs = [float(ln.split("X")[1].split()[0]) for ln in ex[1:4]]
        self.assertEqual(xs, [100.0, 120.0, 100.0])
        vol = 20 * (int(12 / 0.45) + 1 + 2) * 0.45 * 0.2
        self.assertAlmostEqual(sum(es), vol / (3.14159 * 0.875 ** 2),
                               places=2)
        self.assertEqual(out[-2], "G0 Z2.2 F1200")

    def test_layer_check_hook(self):
        self.assertEqual(render("gcode_macro _LIDAR_LAYER_CHECK", {},
                                params={"LAYER": "10"}, layers=[]), [])
        self.assertEqual(render("gcode_macro _LIDAR_LAYER_CHECK", {},
                                params={"LAYER": "10"}, layers=[10, 50]),
                         ["LIDAR_LAYER_CHECK LAYER=10"])
        self.assertEqual(render("gcode_macro _LIDAR_LAYER_CHECK", {},
                                params={"LAYER": "11"}, layers=[10, 50]), [])
        self.assertEqual(render("gcode_macro _LIDAR_LAYER_CHECK", {},
                                params={"LAYER": "10"}, layers=[10],
                                state="paused"), [])

    def test_action_switch_is_restored(self):
        c = configparser.RawConfigParser(strict=False)
        c.read(CFG)
        self.assertIn('"First_Layer_Action": "sw_first_layer_action"',
                      c.get("gcode_macro _LIDAR_SWITCHES", "variable_map"))
        self.assertEqual(c.get("output_pin First_Layer_Action", "value"),
                         "0")
        # every switch that acts on a print is off by default
        for sec in c.sections():
            if sec.startswith("output_pin "):
                self.assertEqual(c.get(sec, "value"), "0", sec)

    def test_switch_map_and_preflight_switches(self):
        # ported from the development K1 Max's config integration tests:
        # every mapped switch exists, each with its own variable, and each
        # switch _LIDAR_PREFLIGHT watches is mapped (read without pins)
        c = configparser.RawConfigParser(strict=False)
        c.read(CFG)
        m = eval(c.get("gcode_macro _LIDAR_SWITCHES", "variable_map"),
                 {}, {})
        self.assertEqual(len(set(m.values())), len(m))
        for pin in m:
            self.assertIn("output_pin " + pin, c.sections())
            self.assertTrue(c.get("output_pin " + pin, "pin").startswith(
                "virtual_pin:"), pin)
        sw = eval(c.get("gcode_macro _LIDAR_PREFLIGHT", "variable_switches"),
                  {}, {})
        for p in ("LiDAR_Mesh", "First_Layer_Check", "First_Layer_Learn",
                  "Plate_Check", "LiDAR_Soak", "Purge_Check"):
            self.assertIn(p, sw)
        for p in sw:
            self.assertIn(p, m)
            out = render("gcode_macro _LIDAR_PREFLIGHT", {m[p]: 1},
                         switches=sw, rawparams="PLATE=x",
                         status={"gcode_macro _LIDAR_SWITCHES": {"map": m}})
            self.assertEqual(out, ["LIDAR_PREFLIGHT PLATE=x"], p)


@unittest.skipIf(jinja2 is None, "jinja2 not installed")
class CalibrationMacros(unittest.TestCase):
    def test_print_scan_only_in_a_file_print(self):
        # START_PRINT run from a command sees the last job's filename
        for fn in ("lidar_pa_flow_test.gcode", "part.gcode"):
            self.assertEqual(render("gcode_macro _LIDAR_PRINT_SCAN",
                                    {"sw_first_layer_check": 1}, x=0, y0=0,
                                    y1=0, filename=fn, state="standby"), [])
        out = render("gcode_macro _LIDAR_PRINT_SCAN", {}, x=0, y0=0, y1=0,
                     filename="lidar_pa_flow_test.gcode")
        self.assertEqual(out, ["LIDAR_PA_FLOW_STEP STEP=BARE"])

    def test_pa_calibration_method(self):
        out = render("gcode_macro LIDAR_PA_CALIBRATION", {},
                     params={"EXTRUDER_TEMP": "215", "METHOD": "both",
                             "FILAMENT_NAME": "PLA Matte", "PA_STEP": "0.005"})
        self.assertEqual(len(out), 1)
        self.assertTrue(out[0].startswith(
            'LIDAR_PA_CALIBRATE EXTRUDER_TEMP=215.0 BED_TEMP=60.0'
            ' FILAMENT_NAME="PLA Matte" FILAMENT_TYPE=""'), out)
        self.assertIn("PA_STEP=0.005", out[0])
        self.assertTrue(out[0].endswith("METHOD=BOTH"), out)
        # no METHOD: the plugin picks (camera if on, else LiDAR strips)
        out = render("gcode_macro LIDAR_PA_CALIBRATION", {})
        self.assertNotIn("METHOD", out[0])
        out = render("gcode_macro LIDAR_PA_CALIBRATION", {},
                     params={"METHOD": "foo"})
        self.assertTrue(out[0].startswith("RESPOND TYPE=error"), out)

    def test_flow_calibration_defaults_to_benchmark(self):
        out = render("gcode_macro LIDAR_FLOW_CALIBRATION", {})
        self.assertTrue(out[0].startswith(
            "LIDAR_PA_FLOW_CALIBRATE TESTS=FLOW FLOW_METHOD=BOTH"), out)
        out = render("gcode_macro LIDAR_FLOW_CALIBRATION", {},
                     params={"METHOD": "lidar"})
        self.assertIn("FLOW_METHOD=LIDAR", out[0])

    def test_mesh_calibration_axis_and_reset(self):
        out = render("gcode_macro LIDAR_MESH_CALIBRATION", {},
                     params={"AXIS": "y", "POINTS": "5", "RESET": "1"})
        self.assertIn("LIDAR_PLATE RESET_RUNS=1", out)
        self.assertIn("LIDAR_TWIST_CALIBRATE AXIS=Y POINTS=5", out)
        self.assertNotIn("LIDAR_TWIST_CALIBRATE AXIS=X", out)
        out = render("gcode_macro LIDAR_MESH_CALIBRATION", {})
        self.assertIn("LIDAR_TWIST_CALIBRATE AXIS=X", out)
        self.assertIn("LIDAR_TWIST_CALIBRATE AXIS=Y", out)
        out = render("gcode_macro LIDAR_MESH_CALIBRATION", {},
                     params={"AXIS": "X", "GRID": "7,5"})
        self.assertTrue(out[0].startswith("RESPOND TYPE=error"), out)

    def test_xy_check_meshes_first_and_not_in_a_print(self):
        run = "gcode_macro LIDAR_XY_CHECK_RUN"
        out = render(run, {}, params={"MOTOR": "a", "REVERSE": "0"},
                     state="standby")
        self.assertLess(out.index("LIDAR_MESH LEVEL=1"),
                        out.index("LIDAR_XY_CHECK MOTOR=A REVERSE=0"))
        out = render(run, {}, params={"MOTOR": "X"}, state="standby")
        self.assertEqual(len(out), 1)
        self.assertIn("MOTOR=A, B or BOTH", out[0])
        for state in ("printing", "paused"):
            out = render(run, {}, params={"MOTOR": "A"}, state=state)
            self.assertEqual(len(out), 1)
            self.assertIn("not available while printing", out[0])

    def test_cancelled_calibration_restores_pa(self):
        out = render("gcode_macro _LIDAR_PRINT_CANCEL", {},
                     fstore={"key": "PLA", "pa": 0.036, "pa_source": "PLA"},
                     filename="lidar_pa_flow_test.gcode")
        self.assertIn("SET_PRESSURE_ADVANCE ADVANCE=0.036", out)
        self.assertIn("M221 S100", out)
        out = render("gcode_macro _LIDAR_PRINT_CANCEL", {},
                     filename="lidar_pa_flow_test.gcode")
        self.assertIn("SET_PRESSURE_ADVANCE ADVANCE=0.04", out)
        self.assertEqual(render("gcode_macro _LIDAR_PRINT_CANCEL", {}),
                         ["FIRST_LAYER_SCAN PHASE=cancel"])

    def test_touch_temp_waits_for_a_cooling_nozzle(self):
        def touch_temp(temp, wipe=None):
            return render("gcode_macro _LIDAR_TOUCH_TEMP", {}, status={
                "extruder": {"temperature": temp, "target": 0.0},
                "configfile": {"settings": {"lidar": {
                    "touch_temp": 150.0, "touch_wipe_gcode": wipe}}}})
        self.assertEqual(touch_temp(230.0), [
            "M104 S150", "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155",
            "M109 S150"])
        self.assertEqual(touch_temp(25.0, "CLEAN_NOZZLE"),
                         ["M109 S150", "CLEAN_NOZZLE"])
        self.assertEqual(touch_temp(155.0), ["M109 S150"])

    def test_first_layer_after_primes(self):
        self.assertEqual(render("gcode_macro _FIRST_LAYER_AFTER", {},
                                prime_tip=5, prime_purge=20), [])
        out = render("gcode_macro _FIRST_LAYER_AFTER", {}, prime_tip=5,
                     prime_purge=20, armed=True)
        self.assertEqual(out, ["FIRST_LAYER_SCAN PHASE=after TIP=5 PRIME=20"])


if __name__ == "__main__":
    unittest.main()
