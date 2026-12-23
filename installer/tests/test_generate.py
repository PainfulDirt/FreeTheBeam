"""installer/ftb/generate.py: the files the installer writes into
<config>/freethebeam/. They must parse like Klipper reads them, the [lidar]
section must load into lidar.py, and the Simple AF hooks must render."""
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "klipper", "tests"))
import fakeroot  # noqa: E402
from ftb import ask, detect, generate, klipcfg  # noqa: E402
import lidar_fixture  # noqa: E402

try:
    import jinja2
except ImportError:  # pragma: no cover
    jinja2 = None


def quiet(*a):
    pass


def machine(kind, extra=None, **given):
    root = tempfile.mkdtemp()
    if kind == "k1":
        fakeroot.k1(root, extra)
        env = detect.detect(root)
    else:
        given.setdefault("x_offset", 30)
        given.setdefault("y_offset", 0)
        given.setdefault("mount_height", 20.5)
        given.setdefault("orientation", "turned")
        fakeroot.pi(root, extra)
        env = detect.detect(root, home="/home/pi")
    a = ask.collect(env, ask.Asker(given, interactive=False, out=quiet))
    return env, a


def write_all(env, texts):
    """The generated files into the fake config, printer.cfg including
    freethebeam.cfg: read back the way Klipper would."""
    d = env.path(env.ftb_dir)
    os.makedirs(d, exist_ok=True)
    for name, text in dict(texts, **{"user.cfg": generate.user_cfg()}).items():
        with open(os.path.join(d, name), "w") as f:
            f.write(text)
    p = env.path(env.printer_cfg)
    with open(p) as f:
        t = f.read()
    with open(p, "w") as f:
        f.write(klipcfg.add_include(t, generate.INCLUDE))
    return klipcfg.read_config(p)


class Files(unittest.TestCase):
    def test_files_parse(self):
        for kind in ("k1", "pi"):
            with self.subTest(kind):
                env, a = machine(kind)
                texts, notes = generate.files(env, a, REPO)
                for name in texts:
                    self.assertFalse(name.startswith("/"), name)
                cfg = write_all(env, texts)
                self.assertEqual(cfg.missing, [])
                self.assertEqual(cfg.errors, [])
                self.assertTrue(cfg.has("lidar"))
                self.assertTrue(cfg.has("gcode_macro _LIDAR_PRINT_SCAN"))
                self.assertTrue(cfg.has("filament_store"))

    def test_main_cfg_order(self):
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        inc = [ln for ln in texts["freethebeam.cfg"].splitlines()
               if ln.startswith("[include")]
        self.assertEqual(inc, ["[include lidar.cfg]", "[include macros.cfg]",
                               "[include hooks.cfg]", "[include user.cfg]"])
        env, a = machine("pi")
        texts, notes = generate.files(env, a, REPO)
        self.assertNotIn("hooks.cfg", texts)
        self.assertNotIn("[include hooks.cfg]", texts["freethebeam.cfg"])

    def test_user_cfg_is_not_regenerated(self):
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        self.assertNotIn("user.cfg", texts)
        self.assertIn("[lidar]", generate.user_cfg())


class LidarSection(unittest.TestCase):
    def section(self, env, a):
        texts, notes = generate.files(env, a, REPO)
        d = tempfile.mkdtemp()
        p = os.path.join(d, "lidar.cfg")
        with open(p, "w") as f:
            f.write(texts["lidar.cfg"])
        return klipcfg.read_config(p)

    def test_lidar_cfg_loads_into_plugin(self):
        env, a = machine("pi")
        cfg = self.section(env, a)
        L, printer = lidar_fixture.make_lidar(cfg.section("lidar"))
        self.assertEqual(L.x_offset, 30.0)
        self.assertEqual(L.y_offset, 0.0)
        self.assertEqual(L.x_dir, 1.0)
        self.assertEqual(L.scan_z, 6.0)
        self.assertEqual(L.service, "127.0.0.1:7132")
        self.assertFalse(L.service_local)

    def test_k1_lidar_section(self):
        env, a = machine("k1")
        cfg = self.section(env, a)
        L, printer = lidar_fixture.make_lidar(cfg.section("lidar"))
        self.assertEqual((L.x_offset, L.y_offset, L.x_dir),
                         (-36.0, -21.2, -1.0))
        self.assertEqual(L.service, "127.0.0.1:7131")
        self.assertTrue(L.service_local)
        self.assertEqual(cfg.get("lidar", "twist_y"), "145")
        self.assertEqual(cfg.get("lidar", "ytwist_x"), "100, 200")
        self.assertEqual(cfg.get("lidar", "touch"), "load_cell")
        self.assertEqual(cfg.get("gcode_shell_command k1_lidar_start",
                                 "command"),
                         REPO + "/k1max/lidar-start.sh")
        self.assertTrue(cfg.has("gcode_macro LIDAR_DRIVER"))

    def test_remote_helper_service(self):
        env, a = machine("k1", helper="remote", helper_ip="192.168.1.34")
        cfg = self.section(env, a)
        self.assertEqual(cfg.get("lidar", "service"), "192.168.1.34:7131")
        self.assertIsNone(cfg.get("lidar", "service_local"))

    def test_gcode_touch(self):
        env, a = machine("pi", printer="ender3v3se")
        cfg = self.section(env, a)
        self.assertEqual(cfg.get("lidar", "touch"), "gcode")
        self.assertEqual(cfg.get("lidar", "touch_gcode"), "NOZZLE_TOUCH")
        self.assertEqual(cfg.get("lidar", "touch_result"),
                         "nozzle_touch:last_touch_z")

    def test_save_variables_added_when_missing(self):
        env, a = machine("pi")
        cfg = self.section(env, a)
        self.assertEqual(cfg.get("save_variables", "filename"),
                         "/home/pi/printer_data/config/variables.cfg")
        self.assertTrue(cfg.has("exclude_object"))
        env, a = machine("k1")
        cfg = self.section(env, a)
        self.assertFalse(cfg.has("save_variables"))
        self.assertFalse(cfg.has("virtual_pins"))     # start_end.cfg has it

    def test_virtual_pins_section_added_when_missing(self):
        env, a = machine("k1", {
            "usr/data/printer_data/config/start_end.cfg":
                "[gcode_macro START_PRINT]\ngcode:\n  G28\n"})
        cfg = self.section(env, a)
        self.assertTrue(cfg.has("virtual_pins"))

    def test_zero_ref_override_only_with_bed_mesh(self):
        env, a = machine("pi")
        cfg = self.section(env, a)
        self.assertEqual(cfg.get("bed_mesh", "zero_reference_position"),
                         "117.5, 117.5")
        env, a = machine("pi", zero_ref="none")
        self.assertFalse(self.section(env, a).has("bed_mesh"))


class Macros(unittest.TestCase):
    def example(self):
        with open(os.path.join(REPO, "klipper", "lidar.example.cfg")) as f:
            return f.read()

    def test_macros_skip_user_defined(self):
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro LIDAR_MESH]\ngcode:\n  G28\n"})
        text, skipped = generate.macros_cfg(env, self.example())
        self.assertNotIn("[gcode_macro LIDAR_MESH]", text)
        self.assertIn("gcode_macro LIDAR_MESH", [s for s, why in skipped])
        self.assertIn("[gcode_macro _LIDAR_PRINT_SCAN]", text)
        self.assertIn("virtual_pin:", text)

    def test_own_files_dont_count_as_user_defined(self):
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        write_all(env, texts)
        env = detect.detect(env.root)
        texts2, notes2 = generate.files(env, a, REPO)
        self.assertEqual(texts2, texts)
        self.assertEqual(notes2, notes)

    def test_macros_no_virtual_pins(self):
        env, a = machine("pi")
        text, skipped = generate.macros_cfg(env, self.example())
        self.assertNotIn("virtual_pin:", text)
        self.assertIn("output_pin LiDAR_Mesh", [s for s, why in skipped])
        # the switch macros stay: they read the saved variables then
        self.assertIn("[gcode_macro _LIDAR_SWITCHES]", text)


class Hooks(unittest.TestCase):
    def test_hooks_only_free(self):
        env, a = machine("k1")
        text, manual = generate.hooks_cfg(env)
        self.assertNotIn("[gcode_macro _SAF_ON_CANCEL]", text)
        self.assertIn(("_SAF_ON_CANCEL", "_LIDAR_PRINT_CANCEL"),
                      [(m, line) for m, line, f in manual])
        for m in ("_SAF_START_PRINT_START", "_SAF_START_PRINT_BEFORE_BED_MESH",
                  "_SAF_START_PRINT_AFTER_BED_MESH", "_SAF_END_PRINT_START",
                  "_SAF_LINE_PURGE", "_START_PRINT_BED_MESH"):
            self.assertIn("[gcode_macro %s]" % (m,), text)
        # Simple AF's own mesh macro, with the LiDAR's in place of the probe
        self.assertIn("_LIDAR_START_PRINT_MESH ADAPTIVE=1", text)
        self.assertNotIn("BED_MESH_CALIBRATE", text.replace(
            "# ", "").split("[gcode_macro _START_PRINT_BED_MESH]")[1])

    def test_user_mesh_macro_left_alone(self):
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro _START_PRINT_BED_MESH]\ngcode:\n"
                "  BED_MESH_CALIBRATE\n"})
        text, manual = generate.hooks_cfg(env)
        self.assertNotIn("[gcode_macro _START_PRINT_BED_MESH]", text)
        self.assertIn("_START_PRINT_BED_MESH", [m for m, line, f in manual])

    def test_hooks_on_a_host_are_manual(self):
        env, a = machine("pi")
        text, manual = generate.hooks_cfg(env)
        self.assertEqual(text, "")
        self.assertIn("START_PRINT", [m for m, line, f in manual])

    @unittest.skipIf(jinja2 is None, "jinja2 not installed")
    def test_hooks_render(self):
        env, a = machine("k1")
        text, manual = generate.hooks_cfg(env)
        d = tempfile.mkdtemp()
        p = os.path.join(d, "hooks.cfg")
        with open(p, "w") as f:
            f.write(text)
        cfg = klipcfg.read_config(p)
        jenv = jinja2.Environment("{%", "%}", "{", "}")
        src = cfg.get("gcode_macro _SAF_START_PRINT_AFTER_BED_MESH", "gcode")
        out = jenv.from_string(src).render(
            params={"FILAMENT_NAME": "PLA Basic", "FILAMENT_TYPE": "PLA",
                    "NOZZLE": "0.4", "BED_TEMP": "60"},
            rawparams="BED_TEMP=60", printer={})
        lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
        self.assertEqual(lines, [
            'FILAMENT_APPLY NAME="PLA Basic" TYPE="PLA" NOZZLE="0.4"',
            "_LIDAR_PRINT_SCAN BED_TEMP=60"])
        src = cfg.get("gcode_macro _SAF_LINE_PURGE", "gcode")
        out = jenv.from_string(src).render(params={}, rawparams="",
                                           printer={})
        self.assertEqual(out.split(), ["_LIDAR_PURGE", "PRINT_MIN=",
                                       "PRINT_MAX="])
        self.assertEqual(cfg.get("gcode_macro _LIDAR_PURGE",
                                 "variable_line_purge"), '"_LINE_PURGE"')


class Moonraker(unittest.TestCase):
    def test_moonraker_host_services(self):
        env, a = machine("pi")
        texts, notes = generate.files(env, a, REPO)
        self.assertIn("managed_services: klipper lidar-direct lidar-helper",
                      texts["moonraker.conf"])
        self.assertIn("path: " + REPO, texts["moonraker.conf"])
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        self.assertIn("managed_services: klipper\n", texts["moonraker.conf"])

    def test_no_update_manager(self):
        env, a = machine("k1", update_manager=False)
        texts, notes = generate.files(env, a, REPO)
        self.assertNotIn("moonraker.conf", texts)


class NextSteps(unittest.TestCase):
    def test_next_steps_lists_manual_and_slicer(self):
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        t = texts["next-steps.txt"]
        self.assertIn("_SAF_ON_CANCEL", t)
        self.assertIn("_LIDAR_PRINT_CANCEL", t)
        self.assertIn("first_layer_print_min", t)
        self.assertIn("{if layer_num == 1}_FIRST_LAYER_AFTER{endif}", t)
        self.assertLess(t.index("LIDAR_TIMING"),
                        t.index("LIDAR_OFFSET_CALIBRATION"))

    def test_next_steps_host_start_print_lines(self):
        env, a = machine("pi")
        texts, notes = generate.files(env, a, REPO)
        t = texts["next-steps.txt"]
        self.assertIn("_LIDAR_PREFLIGHT {rawparams}", t)
        self.assertIn("_LIDAR_START_PRINT_MESH", t)
        self.assertIn("SAVE_VARIABLE VARIABLE=sw_lidar_mesh VALUE=1", t)


if __name__ == "__main__":
    unittest.main()
