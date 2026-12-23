"""installer/ftb/generate.py: the files the installer writes into
<config>/freethebeam/. They must parse like Klipper reads them, the [lidar]
section must load into lidar.py, and the Simple AF hooks must render."""
import json
import os
import re
import shutil
import sys
import tempfile
import unittest
from unittest import mock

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


def again(env, a):
    """The upgrade: detect the machine again and collect with the saved
    answers (install.json: JSON, so tuples come back as lists)."""
    saved = json.loads(json.dumps(a))
    if env.target == "k1":
        env = detect.detect(env.root)
    else:
        env = detect.detect(env.root, home="/home/pi")
    return env, ask.collect(env, ask.Asker(saved, interactive=False,
                                           out=quiet))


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

    def test_hooks_line_purge_is_the_users(self):
        # Simple AF runs a user's LINE_PURGE ("the old way") in place of
        # _LINE_PURGE: with Purge_Check off, _LIDAR_PURGE runs that one
        env, a = machine("k1")
        text = generate.hooks_cfg(env)[0]
        self.assertIn('[gcode_macro _LIDAR_PURGE]\nvariable_line_purge:'
                      ' "_LINE_PURGE"\n', text)
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro PAUSE]\ngcode:\n\n"
                "[gcode_macro LINE_PURGE]\ngcode:\n  G1 X10 E5\n"})
        text = generate.hooks_cfg(env)[0]
        self.assertIn("[gcode_macro _SAF_LINE_PURGE]", text)
        self.assertIn('[gcode_macro _LIDAR_PURGE]\nvariable_line_purge:'
                      ' "LINE_PURGE"\n', text)
        self.assertNotIn('"_LINE_PURGE"', text)

    def test_hooks_users_lidar_purge_left_alone(self):
        # the user's own _LIDAR_PURGE (their variable_line_purge): hooks.cfg,
        # read after it, must not set the variable again
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro PAUSE]\ngcode:\n\n"
                "[gcode_macro _LIDAR_PURGE]\n"
                'variable_line_purge: "MY_PURGE"\ngcode:\n  MY_PURGE\n'})
        text = generate.hooks_cfg(env)[0]
        self.assertIn("[gcode_macro _SAF_LINE_PURGE]", text)
        self.assertNotIn("_LIDAR_PURGE]", text)
        self.assertNotIn("variable_line_purge", text)

    def test_hooks_users_lidar_purge_without_a_purge(self):
        # a manual install's copy of lidar.example.cfg's _LIDAR_PURGE (its
        # variable_line_purge "", or none): our _SAF_LINE_PURGE calls it,
        # so without the variable no purge would run with Purge_Check off
        for own, var, want in (
                ("", 'variable_line_purge: ""\n', '"_LINE_PURGE"'),
                ("", "variable_line_purge: ''\n", '"_LINE_PURGE"'),
                ("", "", '"_LINE_PURGE"'),
                ("[gcode_macro LINE_PURGE]\ngcode:\n  G1 X10 E5\n\n",
                 'variable_line_purge: ""\n', '"LINE_PURGE"')):
            with self.subTest(own=own, var=var):
                env, a = machine("k1", {
                    "usr/data/printer_data/config/client.cfg":
                        "[gcode_macro PAUSE]\ngcode:\n\n" + own +
                        "[gcode_macro _LIDAR_PURGE]\n" + var +
                        "gcode:\n  {% if line_purge %}{line_purge}"
                        "{% endif %}\n"})
                text = generate.hooks_cfg(env)[0]
                purge = "[gcode_macro _LIDAR_PURGE]\nvariable_line_purge: "
                self.assertIn(purge + want + "\n", text)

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
        # Moonraker takes klipper, moonraker or the entry's own name only:
        # freethebeam.service restarts the driver and the helper
        self.assertIn("managed_services: klipper freethebeam\n",
                      texts["moonraker.conf"])
        self.assertIn("path: " + REPO, texts["moonraker.conf"])
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        self.assertIn("managed_services: klipper\n", texts["moonraker.conf"])

    def test_moonraker_instance_unit(self):
        # --instance 2: Klipper's unit is klipper-2, Moonraker's managed
        # service too
        root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, root, True)
        fakeroot.pi(root, {
            "home/pi/printer_2_data/config/printer.cfg":
                fakeroot.PI_PRINTER_CFG,
            "home/pi/printer_2_data/config/mainsail.cfg":
                "[gcode_macro CANCEL_PRINT]\ngcode:\n",
            "home/pi/printer_2_data/config/moonraker.conf": "[server]\n",
            "etc/systemd/system/klipper-2.service": "[Service]\n"})
        env = detect.detect(root, home="/home/pi", instance="2")
        self.assertEqual(env.klipper_unit, "klipper-2")
        a = ask.collect(env, ask.Asker(
            {"x_offset": 30, "y_offset": 0, "mount_height": 20.5},
            interactive=False, out=quiet))
        conf = generate.files(env, a, REPO)[0]["moonraker.conf"]
        # Moonraker maps "klipper" to its own instance's unit (klipper-2)
        self.assertIn("\nmanaged_services: klipper freethebeam\n", conf)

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

    def test_next_steps_host_where_per_line(self):
        # each START_PRINT line says where it goes, not only the first
        env, a = machine("pi")
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        lines = t.splitlines()
        for macro, line, where in generate.HOST_HOOKS:
            want = "       %s    # %s" % (line, where)
            self.assertIn(want, lines)
        self.assertIn("   [gcode_macro START_PRINT]:", lines)
        self.assertIn("   [gcode_macro CANCEL_PRINT] (mainsail.cfg):", lines)
        self.assertNotIn("(first thing)", t)

    def test_next_steps_k1_file_on_header(self):
        env, a = machine("k1")
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        lines = t.splitlines()
        i = lines.index("   [gcode_macro _SAF_ON_CANCEL] (tuning.cfg):")
        self.assertEqual(lines[i + 1], "       _LIDAR_PRINT_CANCEL")

    def test_next_steps_k1_users_line_purge_hint(self):
        # the user's own _SAF_LINE_PURGE: _LIDAR_PURGE goes in place of
        # their purge (else it purges twice with Purge_Check on)
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro PAUSE]\ngcode:\n\n"
                "[gcode_macro _SAF_LINE_PURGE]\ngcode:\n  _LINE_PURGE\n"})
        lines = generate.files(env, a, REPO)[0]["next-steps.txt"] \
            .splitlines()
        i = lines.index("   [gcode_macro _SAF_LINE_PURGE] (client.cfg):")
        self.assertEqual(lines[i + 1], "       %s    # %s" % (
            generate.PURGE, generate.PURGE_HINT))
        self.assertIn("in place of your purge", generate.PURGE_HINT)
        # without the hooks: the same hint
        env, a = machine("k1", hooks=False)
        lines = generate.files(env, a, REPO)[0]["next-steps.txt"] \
            .splitlines()
        self.assertIn("       %s    # %s" % (generate.PURGE,
                                             generate.PURGE_HINT), lines)
        # (the host's list has it as its "where")
        self.assertIn(("START_PRINT", generate.PURGE, generate.PURGE_HINT),
                      generate.HOST_HOOKS)

    def test_next_steps_timing_needs_the_service(self):
        # LIDAR_TIMING runs on the helper service: not without one
        for kind, given in (("k1", {"helper": "none"}),
                            ("pi", {"helper": "none"})):
            with self.subTest(kind=kind):
                env, a = machine(kind, **given)
                t = generate.files(env, a, REPO)[0]["next-steps.txt"]
                self.assertNotIn("LIDAR_TIMING", t)
                self.assertIn("LIDAR_OFFSET_CALIBRATION", t)
        for kind, given in (("k1", {}), ("k1", {"helper": "remote",
                                                "helper_ip": "10.0.0.2"}),
                            ("pi", {})):
            with self.subTest(kind=kind, given=given):
                env, a = machine(kind, **given)
                t = generate.files(env, a, REPO)[0]["next-steps.txt"]
                self.assertLess(t.index("LIDAR_TIMING"),
                                t.index("LIDAR_OFFSET_CALIBRATION"))

    def test_manual_lines_already_there_not_listed(self):
        # a manually set-up K1: the hook's line is in the user's macro
        env, a = machine("k1", {
            "usr/data/printer_data/config/tuning.cfg": (
                "[load_cell_probe]\nsensor_type: hx711\n\n"
                "[bed_mesh]\nmesh_min: 5,5\nmesh_max: 300,300\n"
                "zero_reference_position: 153, 173.3\n\n"
                "[gcode_macro _SAF_ON_CANCEL]\ngcode:\n  M117 cancelled\n"
                "  {% if true %}_lidar_print_cancel{% endif %}\n\n"
                "[gcode_macro _SAF_START_PRINT_BEFORE_BED_MESH]\ngcode:\n"
                "  _LIDAR_PREFLIGHT {rawparams}\n")})
        texts, notes = generate.files(env, a, REPO)
        self.assertEqual(notes["manual"], [
            ("_SAF_START_PRINT_BEFORE_BED_MESH", "_LIDAR_SOAK",
             "tuning.cfg")])
        t = texts["next-steps.txt"]
        self.assertNotIn("_SAF_ON_CANCEL]", t)
        self.assertNotIn("       _LIDAR_PREFLIGHT", t)
        self.assertIn("       _LIDAR_SOAK", t)
        # without the hooks: all 9 lines (6 macros) are the user's already
        hooks = "".join(
            "[gcode_macro %s]\ngcode:\n%s\n" % (
                m, "".join("  %s\n" % (ln,) for ln in lines))
            for m, lines, why in generate.SAF_HOOKS)
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg": hooks,
            "usr/data/printer_data/config/tuning.cfg": (
                "[load_cell_probe]\nsensor_type: hx711\n")}, hooks=False)
        texts, notes = generate.files(env, a, REPO)
        self.assertEqual([m for m, line, w in notes["manual"]],
                         ["_START_PRINT_BED_MESH"])

    def test_host_lines_already_there_not_listed(self):
        env, a = machine("pi", {
            "home/pi/printer_data/config/printer.cfg":
                fakeroot.PI_PRINTER_CFG +
                "\n[gcode_macro START_PRINT]\ngcode:\n  _LIDAR_PRINT_START\n"
                "  G28\n  {% if params.X %}\n  _LIDAR_PREFLIGHT {rawparams}"
                "\n  {% endif %}\n",
            "home/pi/printer_data/config/mainsail.cfg":
                "[gcode_macro CANCEL_PRINT]\ngcode:\n"
                "  _LIDAR_PRINT_CANCEL\n  CANCEL_PRINT_BASE\n"})
        texts, notes = generate.files(env, a, REPO)
        got = [(m, line.split()[0]) for m, line, w in notes["manual"]]
        self.assertNotIn(("START_PRINT", "_LIDAR_PRINT_START"), got)
        self.assertNotIn(("START_PRINT", "_LIDAR_PREFLIGHT"), got)
        self.assertIn(("START_PRINT", "_LIDAR_SOAK"), got)
        self.assertIn(("END_PRINT", "_LIDAR_PRINT_END"), got)
        self.assertNotIn("CANCEL_PRINT", [m for m, line in got])
        t = texts["next-steps.txt"]
        self.assertNotIn("[gcode_macro CANCEL_PRINT]", t)
        self.assertIn("   [gcode_macro START_PRINT] (printer.cfg):",
                      t.splitlines())

    def test_k1_soak_note(self):
        # Simple AF homes Z before the bed heats: how to home after the soak
        env, a = machine("k1")
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        soak = [ln for ln in t.splitlines() if "_LIDAR_SOAK" in ln]
        self.assertEqual(len(soak), 1, soak)
        self.assertIn("LiDAR_Soak", soak[0])
        self.assertIn("[gcode_macro _SAF_START_PRINT_BEFORE_BED_MESH]",
                      soak[0])
        self.assertIn("hooks.cfg into user.cfg", soak[0])
        self.assertIn("G28 Z", soak[0])
        # the user's own hook: the Z home goes into theirs
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro _SAF_START_PRINT_BEFORE_BED_MESH]\ngcode:\n"
                "  _LIDAR_PREFLIGHT {rawparams}\n  _LIDAR_SOAK\n"})
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        soak = [ln for ln in t.splitlines() if "LiDAR_Soak:" in ln]
        self.assertEqual(len(soak), 1, soak)
        self.assertNotIn("user.cfg", soak[0])
        self.assertIn("client.cfg", soak[0])
        # a host: the manual line says where the soak goes
        env, a = machine("pi")
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        self.assertNotIn("LiDAR_Soak:", t)

    def test_users_lidar_named(self):
        # a manual 0.x [lidar] is read before freethebeam/lidar.cfg
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg": (
                "[gcode_macro PAUSE]\ngcode:\n\n"
                "[lidar]\nx_offset: -35.5\nscan_z: 3.5\n"
                "service: 192.168.1.34:7131\nmesh_min: 10, 10\n"
                "mesh_max: 260, 255\ntwist_y: 150\ntouch: probe\n"
                "captures: 5\n")})
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        self.assertIn("your [lidar] in client.cfg is still read before"
                      " freethebeam/lidar.cfg", t)
        self.assertIn("options set in both: x_offset, scan_z, service,"
                      " mesh_min, mesh_max, twist_y, touch; remove your"
                      " section when you're happy", t)
        self.assertIn("captures", t.split("options set in both")[1])
        env, a = machine("k1")
        t = generate.files(env, a, REPO)[0]["next-steps.txt"]
        self.assertNotIn("your [lidar]", t)

    def test_users_lidar_only_lists_what_installer_doesnt_write(self):
        # helper none: no service in freethebeam/lidar.cfg, but copying the
        # user's into user.cfg would turn the helper back on
        for svc in ("service: 192.168.1.34:7131\n",
                    "service: 127.0.0.1:7131\nservice_local: True\n"):
            with self.subTest(svc):
                env, a = machine("k1", {
                    "usr/data/printer_data/config/client.cfg":
                        "[gcode_macro PAUSE]\ngcode:\n\n[lidar]\n" + svc +
                        "captures: 5\n"}, helper="none")
                t = generate.files(env, a, REPO)[0]["next-steps.txt"]
                only = [ln for ln in t.splitlines()
                        if ln.startswith("   only in yours")]
                self.assertEqual(len(only), 1, t)
                self.assertTrue(only[0].endswith(": captures"), only[0])
                left = [ln for ln in t.splitlines()
                        if "your answers leave out" in ln]
                self.assertEqual(len(left), 1, t)
                self.assertIn("service", left[0])

    def test_lidar_options_all_known(self):
        # LIDAR_OPTIONS lists every option the generated [lidar] can have
        for kind, given in (("k1", {}), ("k1", {"helper": "remote",
                                                "helper_ip": "10.0.0.2"}),
                            ("pi", {"printer": "ender3v3se"}),
                            ("pi", {"helper": "none", "mount_height": 22})):
            env, a = machine(kind, **given)
            opts = set(generate._lidar_options(a))
            self.assertLessEqual(opts, set(generate.LIDAR_OPTIONS))


class Upgrade(unittest.TestCase):
    def test_upgrade_same_texts(self):
        # install, detect again, collect with the saved answers: the same
        # files (the [bed_mesh] zero reference included)
        for kind in ("pi", "k1"):
            with self.subTest(kind):
                env, a = machine(kind)
                texts, notes = generate.files(env, a, REPO)
                if kind == "pi":
                    self.assertIn("[bed_mesh]\nzero_reference_position:"
                                  " 117.5, 117.5", texts["lidar.cfg"])
                write_all(env, texts)
                env2, a2 = again(env, a)
                texts2, notes2 = generate.files(env2, a2, REPO)
                self.assertEqual(texts2, texts)
                self.assertEqual(notes2, notes)

    def test_upgrade_keeps_users_lidar_answers(self):
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[lidar]\nx_offset: -35.5\nservice: 192.168.1.34:7131\n"})
        texts, notes = generate.files(env, a, REPO)
        write_all(env, texts)
        env2, a2 = again(env, a)
        self.assertEqual(generate.files(env2, a2, REPO)[0], texts)

    def test_saved_answers_win_after_users_lidar_removed(self):
        # a manual [lidar] gave the answers; the user removes it, as
        # next-steps says; the upgrade (saved answers, given) writes the
        # same files
        cases = {
            "k1": ("usr/data/printer_data/config/client.cfg",
                   "[gcode_macro PAUSE]\ngcode:\n\n",
                   "[lidar]\nx_offset: -35.5\nscan_z: 3.25\nx_dir: 1\n"
                   "service: 192.168.1.34:7131\nmesh_min: 10, 10\n"
                   "mesh_max: 260, 255\ntwist_y: 150\nytwist_x: 90, 210\n"
                   "touch: probe\n"),
            "pi": ("home/pi/printer_data/config/mainsail.cfg",
                   "[gcode_macro CANCEL_PRINT]\ngcode:\n\n",
                   "[lidar]\nx_offset: 30\ntwist_y: 150\n"
                   "ytwist_x: 50, 100\n"),
        }
        for kind, (name, keep, lidar) in sorted(cases.items()):
            with self.subTest(kind):
                env, a = machine(kind, {name: keep + lidar})
                texts, notes = generate.files(env, a, REPO)
                self.assertIn("twist_y: 150\n", texts["lidar.cfg"])
                write_all(env, texts)
                with open(os.path.join(env.root, name), "w") as f:
                    f.write(keep)
                env2, a2 = again(env, a)
                texts2, notes2 = generate.files(env2, a2, REPO)
                self.assertEqual(sorted(texts2), sorted(texts))
                for f in texts:
                    if f != "next-steps.txt":     # its [lidar] item goes
                        self.assertEqual(texts2[f], texts[f], f)
                self.assertEqual(notes2, notes)
                self.assertNotIn("your [lidar]", texts2["next-steps.txt"])

    def test_no_timestamps(self):
        env, a = machine("k1")
        with mock.patch("time.strftime", return_value="2001-01-01 01:01"):
            t1 = generate.files(env, a, REPO)[0]
        with mock.patch("time.strftime", return_value="2002-02-02 02:02"):
            t2 = generate.files(env, a, REPO)[0]
        self.assertEqual(t1, t2)
        for name, text in t1.items():
            self.assertIsNone(re.search(r"\d{4}-\d\d-\d\d", text), name)


class MeshHook(unittest.TestCase):
    def test_mesh_hook_sha(self):
        env, a = machine("k1")
        texts, notes = generate.files(env, a, REPO)
        sha = generate.mesh_hook_sha(env)
        self.assertRegex(sha, r"^[0-9a-f]{16}$")
        self.assertIn("sha256 %s)" % (sha,), texts["hooks.cfg"])
        self.assertEqual(notes["saf_mesh_sha"], sha)
        # (read back from the copy's header: a kept hooks.cfg)
        self.assertEqual(generate.copied_mesh_sha(texts["hooks.cfg"]), sha)
        self.assertIsNone(generate.copied_mesh_sha("[gcode_macro X]\n"))
        self.assertIn("after a Simple AF update run sh install.sh upgrade"
                      " (hooks.cfg copies Simple AF's _START_PRINT_BED_MESH)",
                      texts["next-steps.txt"])
        # Simple AF changed its macro: another sha
        p = env.path(env.config_dir + "/start_end.cfg")
        with open(p, "a") as f:
            f.write("  G1 Z5\n")
        self.assertNotEqual(generate.mesh_hook_sha(env), sha)

    def test_no_mesh_hook_no_sha(self):
        env, a = machine("pi")
        texts, notes = generate.files(env, a, REPO)
        self.assertIsNone(generate.mesh_hook_sha(env))
        self.assertIsNone(notes["saf_mesh_sha"])
        self.assertNotIn("after a Simple AF update", texts["next-steps.txt"])
        # the user's own mesh macro: nothing copied
        env, a = machine("k1", {
            "usr/data/printer_data/config/client.cfg":
                "[gcode_macro _START_PRINT_BED_MESH]\ngcode:\n"
                "  BED_MESH_CALIBRATE\n"})
        texts, notes = generate.files(env, a, REPO)
        self.assertIsNone(notes["saf_mesh_sha"])
        self.assertNotIn("after a Simple AF update", texts["next-steps.txt"])


class Checkout(unittest.TestCase):
    def test_update_manager_in_a_worktree(self):
        # a git worktree (or submodule) has a .git file, not a folder
        repo = tempfile.mkdtemp()
        for d in ("klipper", "k1max"):
            os.symlink(os.path.join(REPO, d), os.path.join(repo, d))
        with open(os.path.join(repo, ".git"), "w") as f:
            f.write("gitdir: /somewhere/.git/worktrees/x\n")
        env, a = machine("k1")
        texts, notes = generate.files(env, a, repo)
        self.assertIn("path: " + repo, texts["moonraker.conf"])


if __name__ == "__main__":
    unittest.main()
