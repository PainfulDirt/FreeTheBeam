"""installer/ftb/detect.py: what kind of machine this is, where Klipper and
its config are, the module, and the config facts the questions start from."""
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import fakeroot  # noqa: E402
from ftb import detect, klipcfg  # noqa: E402


def cfg_of(text):
    d = tempfile.mkdtemp()
    p = os.path.join(d, "printer.cfg")
    with open(p, "w") as f:
        f.write(text)
    return klipcfg.read_config(p)


class Machines(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()

    def test_k1_simple_af(self):
        fakeroot.k1(self.root)
        env = detect.detect(self.root)
        self.assertEqual(env.target, "k1")
        self.assertEqual(env.flavour, "kalico")
        self.assertEqual(env.plugin_dir, "/usr/data/klipper/klippy/plugins")
        self.assertEqual(env.config_dir, "/usr/data/printer_data/config")
        self.assertEqual(env.printer_cfg,
                         "/usr/data/printer_data/config/printer.cfg")
        self.assertTrue(env.virtual_pins)
        self.assertTrue(env.k1_laser)
        self.assertEqual(env.user, "root")
        self.assertEqual(env.path("/usr/data"),
                         os.path.join(self.root, "usr/data"))
        self.assertTrue(env.config.has("load_cell_probe"))
        self.assertEqual(env.problems, [])

    def test_pi_mainline(self):
        fakeroot.pi(self.root)
        env = detect.detect(self.root, home="/home/pi")
        self.assertEqual(env.target, "host")
        self.assertEqual(env.flavour, "klipper")
        self.assertEqual(env.plugin_dir, "/home/pi/klipper/klippy/extras")
        self.assertEqual(env.printer_data, "/home/pi/printer_data")
        self.assertEqual(env.asvc, "/home/pi/printer_data/moonraker.asvc")
        self.assertEqual(env.usb, ["5A1F012345"])
        self.assertEqual(env.klipper_unit, "klipper")
        self.assertTrue(env.systemd)
        self.assertFalse(env.virtual_pins)
        self.assertFalse(env.k1_laser)

    def test_pi_kalico_plugins(self):
        fakeroot.pi(self.root, {
            "home/pi/klipper/klippy/plugins/__init__.py": ""})
        env = detect.detect(self.root, home="/home/pi")
        self.assertEqual(env.flavour, "kalico")
        self.assertEqual(env.plugin_dir, "/home/pi/klipper/klippy/plugins")

    def test_k1_stock_refused_target(self):
        fakeroot.build(self.root, {
            "usr/data/printer_data/config/printer.cfg": "[printer]\n",
            "usr/apps/etc/version": "1.3.5.19\n",
        })
        env = detect.detect(self.root)
        self.assertEqual(env.target, "k1_stock")

    def test_unknown_machine(self):
        env = detect.detect(self.root, home="/home/nobody")
        self.assertEqual(env.target, "unknown")
        self.assertTrue(env.problems)

    def test_two_instances_problem(self):
        fakeroot.pi(self.root, {
            "home/pi/printer_2_data/config/printer.cfg": "[printer]\n"})
        env = detect.detect(self.root, home="/home/pi")
        self.assertEqual(env.target, "host")
        self.assertIsNone(env.printer_data)
        self.assertIn("--instance", " ".join(env.problems))
        env = detect.detect(self.root, home="/home/pi", instance="2")
        self.assertEqual(env.printer_data, "/home/pi/printer_2_data")
        self.assertEqual(env.problems, [])

    def test_instance_default_is_plain_printer_data(self):
        fakeroot.pi(self.root, {
            "home/pi/printer_2_data/config/printer.cfg": "[printer]\n",
            "etc/systemd/system/klipper-2.service": "[Service]\n"})
        env = detect.detect(self.root, home="/home/pi", instance="default")
        self.assertEqual(env.printer_data, "/home/pi/printer_data")
        self.assertEqual(env.klipper_unit, "klipper")
        self.assertEqual(env.problems, [])
        # the message names the way to it
        env = detect.detect(self.root, home="/home/pi")
        self.assertIn("--instance default", " ".join(env.problems))

    def test_instance_unit_name(self):
        fakeroot.pi(self.root, {
            "home/pi/printer_2_data/config/printer.cfg": "[printer]\n",
            "etc/systemd/system/klipper-2.service": "[Service]\n"})
        env = detect.detect(self.root, home="/home/pi", instance="2")
        self.assertEqual(env.klipper_unit, "klipper-2")

    def test_no_printer_cfg_problem(self):
        fakeroot.pi(self.root)
        os.remove(os.path.join(self.root,
                               "home/pi/printer_data/config/printer.cfg"))
        env = detect.detect(self.root, home="/home/pi")
        self.assertIsNone(env.config)
        self.assertIn("printer.cfg", " ".join(env.problems))


class ConfigFacts(unittest.TestCase):
    def test_touch_default_order(self):
        cases = [
            ("[load_cell_probe]\n[probe]\npin: x\n", "load_cell"),
            ("[bltouch]\nsensor_pin: x\n", "probe"),
            ("[beacon]\nserial: x\n", "probe"),
            ("[probe_eddy_current btt]\nsensor_type: ldc1612\n", "probe"),
            ("[cartographer]\nserial: x\n", "probe"),
            ("[printer]\nkinematics: corexy\n", "none"),
        ]
        for text, want in cases:
            with self.subTest(text):
                self.assertEqual(detect.touch_default(cfg_of(text)), want)

    def test_travel(self):
        cfg = cfg_of("[stepper_x]\nposition_min: -2\nposition_max: 306.5\n"
                     "[stepper_y]\nposition_max: 306\n")
        self.assertEqual(detect.travel(cfg), (-2.0, 306.5, 0.0, 306.0))

    def test_travel_missing_raises(self):
        cfg = cfg_of("[printer]\nkinematics: corexy\n")
        with self.assertRaises(detect.DetectError) as cm:
            detect.travel(cfg)
        self.assertIn("[stepper_x]", str(cm.exception))

    def test_zero_ref_and_home_xy(self):
        cfg = cfg_of("[bed_mesh]\nzero_reference_position: 153, 173.3\n"
                     "mesh_min: 5,5\nmesh_max: 270, 265\n"
                     "[safe_z_home]\nhome_xy_position: 117.5,117.5\n")
        self.assertEqual(detect.zero_ref(cfg), (153.0, 173.3))
        self.assertEqual(detect.home_xy(cfg), (117.5, 117.5))
        self.assertEqual(detect.mesh_limits(cfg),
                         ((5.0, 5.0), (270.0, 265.0)))
        empty = cfg_of("[printer]\n")
        self.assertIsNone(detect.zero_ref(empty))
        self.assertIsNone(detect.home_xy(empty))
        self.assertIsNone(detect.mesh_limits(empty))

    def test_kinematics(self):
        self.assertEqual(detect.kinematics(cfg_of(
            "[printer]\nkinematics: CoreXY\n")), "corexy")
        self.assertIsNone(detect.kinematics(cfg_of("[stepper_x]\n")))


if __name__ == "__main__":
    unittest.main()
