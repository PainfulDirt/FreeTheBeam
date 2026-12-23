"""installer/ftb/ask.py: the questions, interactive or from defaults and an
answers file, and the answer set collect() builds from the machine."""
import ipaddress
import os
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import fakeroot  # noqa: E402
from ftb import ask, detect  # noqa: E402


def scripted(lines):
    it = iter(lines)
    return lambda prompt="": next(it)


class Quiet:
    def __init__(self):
        self.lines = []

    def __call__(self, *a):
        self.lines.append(" ".join(str(x) for x in a))

    def text(self):
        return "\n".join(self.lines)


class TestAsker(unittest.TestCase):
    def test_asker_noninteractive_defaults(self):
        a = ask.Asker(interactive=False, out=Quiet())
        self.assertEqual(a.ask("x", "X?", -36.0, "float"), -36.0)
        self.assertEqual(a.ask("b", "B?", True, "bool"), True)
        self.assertEqual(a.ask("p", "P?", (1.0, 2.0), "pair"), (1.0, 2.0))
        self.assertEqual(a.answers, {"x": -36.0, "b": True, "p": (1.0, 2.0)})

    def test_given_answers_win_and_are_parsed(self):
        a = ask.Asker({"x": "12.5", "p": [3, 4], "c": "probe", "b": "no",
                       "n": "none"}, interactive=False, out=Quiet())
        self.assertEqual(a.ask("x", "X?", 0.0, "float"), 12.5)
        self.assertEqual(a.ask("p", "P?", None, "pair"), (3.0, 4.0))
        self.assertEqual(a.ask("c", "C?", "none", "choice",
                               choices=["probe", "none"]), "probe")
        self.assertIs(a.ask("b", "B?", True, "bool"), False)
        self.assertIsNone(a.ask("n", "N?", (1.0, 1.0), "pair",
                                allow_none=True))

    def test_bad_given_answer_raises(self):
        a = ask.Asker({"x": "abc", "c": "laser"}, interactive=False,
                      out=Quiet())
        with self.assertRaises(ask.AskError) as cm:
            a.ask("x", "X?", 0.0, "float")
        self.assertIn("x", str(cm.exception))
        with self.assertRaises(ask.AskError):
            a.ask("c", "C?", "none", "choice", choices=["probe", "none"])

    def test_asker_reask_on_bad_float(self):
        out = Quiet()
        a = ask.Asker(interactive=True, inp=scripted(["abc", "", "7"]),
                      out=out)
        # "abc" is refused, "" takes the default... of the second question
        self.assertEqual(a.ask("x", "X?", 1.5, "float"), 1.5)
        self.assertIn("not a number", out.text())
        self.assertEqual(a.ask("y", "Y?", 0.0, "float"), 7.0)

    def test_check_refuses_and_reasks(self):
        out = Quiet()
        a = ask.Asker(interactive=True, inp=scripted(["-1", "20"]), out=out)
        v = a.ask("h", "H?", 23.5, "float",
                  check=lambda v: "must be > 0" if v <= 0 else None)
        self.assertEqual(v, 20.0)
        self.assertIn("must be > 0", out.text())

    def test_check_noninteractive_raises(self):
        a = ask.Asker({"h": -1}, interactive=False, out=Quiet())
        with self.assertRaises(ask.AskError):
            a.ask("h", "H?", 23.5, "float",
                  check=lambda v: "must be > 0" if v <= 0 else None)

    def test_defaults_replace_the_default(self):
        # install.json's answers: the defaults of the next install
        a = ask.Asker(interactive=False, out=Quiet(),
                      defaults={"x": 5, "p": [3, 4], "c": "probe"})
        self.assertEqual(a.ask("x", "X?", 1.0, "float"), 5.0)
        self.assertEqual(a.ask("p", "P?", (1.0, 2.0), "pair"), (3.0, 4.0))
        self.assertEqual(a.ask("c", "C?", "none", "choice",
                               choices=["probe", "none"]), "probe")
        self.assertEqual(a.ask("y", "Y?", 2.0, "float"), 2.0)
        # a quiet key (never asked) gets its saved default too
        self.assertEqual(a.ask("x", "X?", 1.0, "float", quiet=True), 5.0)

    def test_given_answers_win_over_defaults(self):
        a = ask.Asker({"x": 7}, interactive=False, out=Quiet(),
                      defaults={"x": 5})
        self.assertEqual(a.ask("x", "X?", 1.0, "float"), 7.0)

    def test_defaults_shown_and_taken_with_enter(self):
        prompts = []

        def inp(prompt=""):
            prompts.append(prompt)
            return ""
        a = ask.Asker(interactive=True, inp=inp, out=Quiet(),
                      defaults={"ip": "192.168.1.34"})
        self.assertEqual(a.ask("ip", "Helper IP", None), "192.168.1.34")
        self.assertIn("[192.168.1.34]", prompts[0])

    def test_unusable_defaults_ignored(self):
        # a saved answer this question can't take (any more): the usual
        # default
        a = ask.Asker(interactive=False, out=Quiet(), defaults={
            "c": "remote", "s": None, "h": -1, "f": "abc", "z": None})
        self.assertEqual(a.ask("c", "C?", "none", "choice",
                               choices=["probe", "none"]), "none")
        self.assertEqual(a.ask("s", "S?", "NOZZLE_TOUCH"), "NOZZLE_TOUCH")
        self.assertEqual(a.ask("h", "H?", 23.5, "float",
                               check=lambda v: "> 0" if v <= 0 else None),
                         23.5)
        self.assertEqual(a.ask("f", "F?", 1.0, "float"), 1.0)
        # none where none is allowed is a value
        self.assertIsNone(a.ask("z", "Z?", (1.0, 2.0), "pair",
                                allow_none=True))


class TestCollect(unittest.TestCase):
    def k1(self, extra=None, **given):
        root = fakeroot.k1(tempfile.mkdtemp(), extra)
        env = detect.detect(root)
        out = Quiet()
        a = ask.collect(env, ask.Asker(given, interactive=False, out=out))
        return a, out

    def pi(self, extra=None, usb=fakeroot.PI_USB, **given):
        root = fakeroot.pi(tempfile.mkdtemp(), extra, usb=usb)
        env = detect.detect(root, home="/home/pi")
        out = Quiet()
        a = ask.collect(env, ask.Asker(given, interactive=False, out=out))
        return a, out

    def test_collect_k1_all_defaults(self):
        a, out = self.k1()
        self.assertEqual(a["target"], "k1")
        self.assertEqual(a["printer"], "k1max")
        self.assertEqual((a["x_offset"], a["y_offset"], a["x_dir"]),
                         (-36.0, -21.2, -1))
        self.assertEqual((a["scan_z"], a["offset_z"]), (3.0, 3.0))
        self.assertEqual(a["mesh_min"], (5.0, 5.0))
        self.assertEqual(a["mesh_max"], (270.0, 265.0))
        self.assertEqual(a["twist_y"], 145.0)
        self.assertEqual(a["ytwist_x"], (100.0, 200.0))
        self.assertEqual(a["touch"], "load_cell")
        self.assertEqual(a["helper"], "local")
        self.assertIsNone(a["zero_ref"])     # the config has one
        self.assertTrue(a["hooks"])
        self.assertTrue(a["update_manager"])
        self.assertTrue(a["webcam"])
        self.assertTrue(a["restart"])
        self.assertTrue(a["camera"])
        self.assertEqual(a["warnings"], [])

    def test_collect_k1_remote_helper(self):
        a, out = self.k1(helper="remote", helper_ip="192.168.1.34")
        self.assertEqual((a["helper"], a["helper_ip"]),
                         ("remote", "192.168.1.34"))

    def test_collect_k1_remote_helper_needs_ip(self):
        with self.assertRaises(ask.AskError):
            self.k1(helper="remote")

    def test_ip_written_out_as_it_is_compared(self):
        # the bridge and the service compare the peer's address as text:
        # "192.168.001.40" never equals "192.168.1.40". Python before 3.8.12
        # takes leading zeros: such an IPv4Address is mocked in here
        class Lenient(ipaddress.IPv4Address):
            def __init__(self, address):
                if isinstance(address, str):
                    address = ".".join(str(int(p)) if p.isdigit() else p
                                       for p in address.split("."))
                super().__init__(address)
        for patch in (False, True):
            with self.subTest(lenient=patch), mock.patch.object(
                    ask.ipaddress, "IPv4Address",
                    Lenient if patch else ipaddress.IPv4Address):
                self.assertTrue(ask.is_ip("192.168.1.40"))
                self.assertTrue(ask.is_ip("10.0.0.2"))
                self.assertFalse(ask.is_ip("192.168.001.40"))
                self.assertFalse(ask.is_ip("010.0.0.2"))
                self.assertFalse(ask.is_ip(" 10.0.0.2"))
                self.assertFalse(ask.is_ip("10.0.0.2\n"))

    def test_collect_k1_remote_helper_name_refused(self):
        # the K1's bridge lets in only the helper's address (the peer's
        # IPv4 address): a host name would never connect
        for name in ("helper.local", "pi4", "10.0.1", "fd00::34"):
            with self.subTest(name=name):
                with self.assertRaises(ask.AskError) as cm:
                    self.k1(helper="remote", helper_ip=name)
                msg = str(cm.exception)
                self.assertIn("helper_ip", msg)
                self.assertIn("IP address", msg)
                self.assertNotIn("or a host name", msg)
        # interactive: said why, asked again
        root = fakeroot.k1(tempfile.mkdtemp())
        env = detect.detect(root)
        out = Quiet()
        typed = iter(["helper.local", "192.168.1.34"])

        def inp(prompt=""):
            return next(typed) if "IP address" in prompt else ""
        a = ask.collect(env, ask.Asker({"helper": "remote"}, inp=inp,
                                       out=out))
        self.assertEqual(a["helper_ip"], "192.168.1.34")
        self.assertIn("IP address", out.text())

    def test_ruler_text_only_when_the_mount_is_asked(self):
        # --yes, an answers file, upgrade: nothing is asked, no ruler
        a, out = self.pi()
        self.assertNotIn("Where the LiDAR sits", out.text())
        root = fakeroot.pi(tempfile.mkdtemp())
        env = detect.detect(root, home="/home/pi")
        # interactive, the mount given: not asked either
        out = Quiet()
        ask.collect(env, ask.Asker(
            {"x_offset": 30, "y_offset": 0, "orientation": "turned",
             "mount_height": 20.5}, inp=lambda prompt="": "", out=out))
        self.assertNotIn("Where the LiDAR sits", out.text())
        # interactive, the mount asked
        out = Quiet()
        ask.collect(env, ask.Asker(inp=lambda prompt="": "", out=out))
        self.assertIn("Where the LiDAR sits", out.text())

    def test_collect_pi_mount_answers(self):
        a, out = self.pi(x_offset=30, y_offset=0, mount_height=20.5,
                         orientation="turned")
        self.assertEqual(a["printer"], "generic")
        self.assertEqual((a["x_offset"], a["y_offset"]), (30.0, 0.0))
        self.assertEqual((a["scan_z"], a["offset_z"]), (6.0, 6.0))
        self.assertEqual(a["x_dir"], 1)
        self.assertFalse(a["camera"])
        self.assertEqual(a["touch"], "probe")          # [bltouch]
        self.assertEqual(a["helper"], "same_host")
        self.assertEqual(a["driver_serial"], "5A1F012345")
        self.assertEqual(a["mesh_min"], (10.0, 10.0))  # [bed_mesh]'s
        self.assertEqual(a["mesh_max"], (190.0, 225.0))
        # no zero reference in [bed_mesh]: the Z home spot is offered
        self.assertEqual(a["zero_ref"], (117.5, 117.5))
        self.assertFalse(a["hooks"])
        self.assertFalse(a["webcam"])

    def test_collect_pi_coverage_warning(self):
        a, out = self.pi(x_offset=-150, y_offset=0, mount_height=23.5)
        self.assertTrue(any("%" in w for w in a["warnings"]))
        self.assertIn("reaches only", out.text())

    def test_collect_pi_module_too_low_refused(self):
        with self.assertRaises(ask.AskError):
            self.pi(mount_height=-2)

    def test_collect_pi_no_module_needs_serial(self):
        with self.assertRaises(ask.AskError) as cm:
            self.pi(usb=())
        self.assertIn("driver_serial", str(cm.exception))
        a, out = self.pi(usb=(), driver_serial="ABC123")
        self.assertEqual(a["driver_serial"], "ABC123")

    def test_collect_ender_preset_touch_gcode(self):
        a, out = self.pi(printer="ender3v3se")
        self.assertEqual(a["touch"], "gcode")
        self.assertEqual(a["touch_gcode"], "NOZZLE_TOUCH")
        self.assertEqual(a["touch_result"], "nozzle_touch:last_touch_z")
        self.assertEqual(a["mesh_max"], (215.0, 215.0))

    def test_collect_ignores_own_files(self):
        # a second run: freethebeam/ is included and has its own [bed_mesh]
        # override; the decisions come from the user's files only
        ftb = "home/pi/printer_data/config/freethebeam/"
        a, out = self.pi({
            "home/pi/printer_data/config/printer.cfg":
                fakeroot.PI_PRINTER_CFG +
                "\n[include freethebeam/freethebeam.cfg]\n",
            ftb + "freethebeam.cfg": "[include lidar.cfg]\n",
            ftb + "lidar.cfg": (
                "[bed_mesh]\nzero_reference_position: 1, 2\n"
                "mesh_min: 50, 50\nmesh_max: 100, 100\n\n"
                "[load_cell_probe]\nsensor_type: hx711\n")},
            x_offset=30, y_offset=0, mount_height=20.5)
        self.assertEqual(a["zero_ref"], (117.5, 117.5))   # asked again
        self.assertEqual(a["mesh_min"], (10.0, 10.0))
        self.assertEqual(a["mesh_max"], (190.0, 225.0))
        self.assertEqual(a["touch"], "probe")              # not load_cell

    def test_collect_bed_mesh_only_in_own_files(self):
        ftb = "home/pi/printer_data/config/freethebeam/"
        cfg = fakeroot.PI_PRINTER_CFG.replace(
            "[bed_mesh]\nmesh_min: 10, 10\nmesh_max: 190, 225\n", "")
        a, out = self.pi({
            "home/pi/printer_data/config/printer.cfg":
                cfg + "\n[include freethebeam/lidar.cfg]\n",
            ftb + "lidar.cfg": "[bed_mesh]\nzero_reference_position: 1, 2\n"},
            x_offset=30, y_offset=0, mount_height=20.5)
        self.assertIsNone(a["zero_ref"])
        self.assertTrue(any("no [bed_mesh]" in w for w in a["warnings"]))

    USER_LIDAR = ("[gcode_macro PAUSE]\ngcode:\n\n"
                  "[lidar]\nx_offset: -35.5\nscan_z: 3.25\n"
                  "service: 192.168.1.34:7131\nmesh_min: 10, 10\n"
                  "mesh_max: 260, 255\ntwist_y: 150\ntouch: probe\n"
                  "captures: 5\n")

    def test_collect_takes_users_lidar(self):
        # a manual 0.x install: its [lidar] gives the defaults, the preset
        # the rest
        a, out = self.k1({"usr/data/printer_data/config/client.cfg":
                          self.USER_LIDAR})
        self.assertEqual(a["printer"], "k1max")
        self.assertEqual((a["x_offset"], a["y_offset"], a["x_dir"]),
                         (-35.5, -21.2, -1))
        self.assertEqual((a["scan_z"], a["offset_z"]), (3.25, 3.25))
        self.assertEqual((a["helper"], a["helper_ip"]),
                         ("remote", "192.168.1.34"))
        self.assertEqual((a["mesh_min"], a["mesh_max"]),
                         ((10.0, 10.0), (260.0, 255.0)))
        self.assertEqual((a["twist_y"], a["ytwist_x"]),
                         (150.0, (100.0, 200.0)))
        self.assertEqual(a["touch"], "probe")
        self.assertIn("client.cfg", out.text())
        # given answers still win
        a, out = self.k1({"usr/data/printer_data/config/client.cfg":
                          self.USER_LIDAR}, x_offset=-30, helper="local")
        self.assertEqual((a["x_offset"], a["helper"], a["helper_ip"]),
                         (-30.0, "local", None))

    def test_collect_users_lidar_local_service(self):
        a, out = self.k1({"usr/data/printer_data/config/client.cfg":
                          "[lidar]\nservice: 127.0.0.1:7131\n"
                          "service_local: True\nx_dir: 1\n"})
        self.assertEqual(a["helper"], "local")
        self.assertEqual(a["x_dir"], 1)
        self.assertEqual((a["x_offset"], a["scan_z"]), (-36.0, 3.0))
        self.assertEqual(a["touch"], "load_cell")     # the preset's

    def test_collect_users_lidar_host(self):
        a, out = self.pi({"home/pi/printer_data/config/mainsail.cfg":
                          "[gcode_macro CANCEL_PRINT]\ngcode:\n\n"
                          "[lidar]\nx_offset: 30\ny_offset: 0\nx_dir: 1\n"
                          "scan_z: 6\nservice: 127.0.0.1:7132\n"
                          "touch: gcode\ntouch_gcode: MY_TOUCH\n"
                          "touch_result: my_touch:z\nytwist_x: 50, 100, 150"
                          "\n"})
        self.assertEqual((a["x_offset"], a["y_offset"], a["x_dir"]),
                         (30.0, 0.0, 1))
        self.assertEqual(a["scan_z"], 6.0)
        self.assertEqual(a["helper"], "same_host")
        self.assertEqual((a["touch"], a["touch_gcode"], a["touch_result"]),
                         ("gcode", "MY_TOUCH", "my_touch:z"))
        self.assertEqual(a["ytwist_x"], (50.0, 100.0, 150.0))

    def test_given_answers_win_over_preset_mount(self):
        # an answers file (or install.json) on a K1 Max: the preset's
        # mount and calibration lines are only defaults
        a, out = self.k1(x_offset=-30, y_offset=-20, orientation="turned",
                         mount_height=23.25, twist_y=100,
                         ytwist_x="80, 160, 240")
        self.assertEqual((a["x_offset"], a["y_offset"], a["x_dir"]),
                         (-30.0, -20.0, 1))
        self.assertEqual((a["scan_z"], a["offset_z"]), (3.2, 3.2))
        self.assertEqual((a["twist_y"], a["ytwist_x"]),
                         (100.0, (80.0, 160.0, 240.0)))
        self.assertFalse(a["camera"])
        # install.json has the values too: scan_z kept as it was
        a, out = self.k1(x_dir=1, scan_z=3.25, twist_y=None, ytwist_x="none")
        self.assertEqual((a["x_dir"], a["scan_z"]), (1, 3.25))
        self.assertEqual((a["orientation"], a["mount_height"]),
                         ("turned", 23.25))
        self.assertEqual((a["twist_y"], a["ytwist_x"]), (None, None))
        # a JSON list
        a, out = self.k1(ytwist_x=[90, 210])
        self.assertEqual(a["ytwist_x"], (90.0, 210.0))

    def test_k1_enter_only_asks_no_mount(self):
        # the stock mount: Enter only, no mount or twist questions
        root = fakeroot.k1(tempfile.mkdtemp())
        env = detect.detect(root)
        prompts = []

        def inp(prompt=""):
            prompts.append(prompt)
            return ""
        a = ask.collect(env, ask.Asker(interactive=True, inp=inp,
                                       out=Quiet()))
        self.assertEqual((a["x_offset"], a["x_dir"], a["scan_z"]),
                         (-36.0, -1, 3.0))
        self.assertEqual(a["twist_y"], 145.0)
        for p in prompts:
            for w in ("offset", "Orientation", "Height", "twist"):
                self.assertNotIn(w, p)

    def test_collect_saved_answers_are_the_defaults(self):
        # a second interactive install, Enter only: the saved answers
        root = fakeroot.k1(tempfile.mkdtemp())
        env = detect.detect(root)
        saved = {"helper": "remote", "helper_ip": "192.168.1.34",
                 "x_offset": -30.0, "mesh_max": [260, 255],
                 "twist_y": None, "hooks": False}
        a = ask.collect(env, ask.Asker(interactive=True,
                                       inp=lambda prompt="": "",
                                       out=Quiet(), defaults=saved))
        self.assertEqual((a["helper"], a["helper_ip"]),
                         ("remote", "192.168.1.34"))
        self.assertEqual(a["x_offset"], -30.0)
        self.assertEqual(a["mesh_max"], (260.0, 255.0))
        self.assertIsNone(a["twist_y"])
        self.assertFalse(a["hooks"])
        self.assertEqual(a["ytwist_x"], (100.0, 200.0))

    def test_collect_found_serial_wins_over_a_saved_one(self):
        # another module plugged in since: the one found is the default
        root = fakeroot.pi(tempfile.mkdtemp(), usb=("NEWMODULE99",))
        env = detect.detect(root, home="/home/pi")
        out = Quiet()
        a = ask.collect(env, ask.Asker(interactive=False, out=out,
                                       defaults={"driver_serial": "OLD1"}))
        self.assertEqual(a["driver_serial"], "NEWMODULE99")
        self.assertIn("module serial: saved OLD1, found NEWMODULE99: using"
                      " NEWMODULE99", out.text())
        # interactive: the prompt offers the one found
        prompts = []
        a = ask.collect(env, ask.Asker(
            interactive=True, out=Quiet(), defaults={"driver_serial": "OLD1"},
            inp=lambda p="": prompts.append(p) or ""))
        self.assertEqual(a["driver_serial"], "NEWMODULE99")
        self.assertTrue(any("[NEWMODULE99]" in p for p in prompts
                            if "serial" in p), prompts)
        # a given serial that is plugged in wins, without a word
        root2 = fakeroot.pi(tempfile.mkdtemp(), usb=("NEWMODULE99", "B2"))
        env2 = detect.detect(root2, home="/home/pi")
        out = Quiet()
        a = ask.collect(env2, ask.Asker({"driver_serial": "B2"},
                                        interactive=False, out=out,
                                        defaults={"driver_serial": "X"}))
        self.assertEqual(a["driver_serial"], "B2")
        self.assertNotIn("module serial", out.text())
        # nothing found (or the same one): the saved one
        root = fakeroot.pi(tempfile.mkdtemp(), usb=())
        env = detect.detect(root, home="/home/pi")
        out = Quiet()
        a = ask.collect(env, ask.Asker(interactive=False, out=out,
                                       defaults={"driver_serial": "OLD1"}))
        self.assertEqual(a["driver_serial"], "OLD1")
        self.assertNotIn("module serial", out.text())

    def test_collect_serial_none_of_the_modules_found(self):
        # given or saved, a serial that isn't plugged in while modules are:
        # --yes refuses, naming the ones found; interactive asks among them
        two = fakeroot.pi(tempfile.mkdtemp(), usb=("BBB", "CCC"))
        one = fakeroot.pi(tempfile.mkdtemp(), usb=("BBB",))
        for root, given, saved in ((two, {}, "OLD1"),
                                   (two, {"driver_serial": "OLD1"}, None),
                                   (one, {"driver_serial": "OLD1"}, "BBB")):
            env = detect.detect(root, home="/home/pi")
            found = ", ".join(env.usb)
            with self.subTest(usb=env.usb, given=given, saved=saved):
                with self.assertRaises(ask.AskError) as cm:
                    ask.collect(env, ask.Asker(
                        dict(given), interactive=False, out=Quiet(),
                        defaults={"driver_serial": saved}))
                e = str(cm.exception)
                self.assertIn("driver_serial", e)
                self.assertIn("OLD1", e)
                self.assertIn(found, e)
                self.assertIn("--answers", e)
                prompts = []
                answers = iter(["nope", "BBB"])
                out = Quiet()

                def inp(p=""):
                    prompts.append(p)
                    return next(answers) if "serial" in p else ""
                a = ask.collect(env, ask.Asker(
                    dict(given), interactive=True, out=out, inp=inp,
                    defaults={"driver_serial": saved}))
                self.assertEqual(a["driver_serial"], "BBB")
                self.assertIn("OLD1", out.text())
                self.assertEqual(len([p for p in prompts if "serial" in p]),
                                 2)
                self.assertIn("(%s)" % (found,), out.text())

    def test_collect_two_modules_saved_one_plugged_in(self):
        root = fakeroot.pi(tempfile.mkdtemp(), usb=("BBB", "CCC"))
        env = detect.detect(root, home="/home/pi")
        out = Quiet()
        a = ask.collect(env, ask.Asker(interactive=False, out=out,
                                       defaults={"driver_serial": "CCC"}))
        self.assertEqual(a["driver_serial"], "CCC")

    def test_asker_defaults_not_a_dict(self):
        a = ask.Asker(interactive=False, out=Quiet(), defaults=[1])
        self.assertEqual(a.ask("x", "X", 3, "int"), 3)

    def test_collect_missing_stepper_clear_error(self):
        root = fakeroot.pi(tempfile.mkdtemp(), {
            "home/pi/printer_data/config/printer.cfg":
                "[include gone.cfg]\n[printer]\nkinematics: corexy\n"})
        env = detect.detect(root, home="/home/pi")
        with self.assertRaises(detect.DetectError) as cm:
            ask.collect(env, ask.Asker({}, interactive=False, out=Quiet()))
        self.assertIn("[stepper_x]", str(cm.exception))
        self.assertIn("gone.cfg", str(cm.exception))

    def test_collect_refuses_delta(self):
        root = fakeroot.pi(tempfile.mkdtemp(), {
            "home/pi/printer_data/config/printer.cfg":
                "[printer]\nkinematics: delta\n"})
        env = detect.detect(root, home="/home/pi")
        with self.assertRaises(detect.DetectError) as cm:
            ask.collect(env, ask.Asker({}, interactive=False, out=Quiet()))
        self.assertIn("delta", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
