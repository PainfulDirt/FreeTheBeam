"""installer/ftb/klipcfg.py: reading a Klipper config the way Klipper does
(includes, globs, merging, SAVE_CONFIG) and the one-line include edit."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                ".."))
from ftb import klipcfg  # noqa: E402

LINE = "[include freethebeam/freethebeam.cfg]"
MARKER = "#*# <---------------------- SAVE_CONFIG ---------------------->"
SAVED = ("\n" + MARKER + "\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents"
         " are auto-generated.\n#*#\n#*# [probe]\n#*# z_offset = 1.2\n")


def tree(files):
    d = tempfile.mkdtemp()
    for name, text in files.items():
        p = os.path.join(d, name)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w", newline="") as f:
            f.write(text)
    return d


class Reading(unittest.TestCase):
    def test_includes_and_globs(self):
        d = tree({
            "printer.cfg": "[include a.cfg]\n[include sub/*.cfg]\n"
                           "[printer]\nkinematics: corexy\n",
            "a.cfg": "[stepper_x]\nposition_max: 300\n",
            "sub/c.cfg": "[lidar]\nx_offset: 5  # note\n",
            "sub/b.cfg": "[lidar]\nx_offset: 4\ny_offset: 1 ; other\n",
        })
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual([os.path.relpath(f, d) for f in cfg.files],
                         ["printer.cfg", "a.cfg", "sub/b.cfg", "sub/c.cfg"])
        self.assertEqual(cfg.get("lidar", "x_offset"), "5")
        self.assertEqual(cfg.get("lidar", "y_offset"), "1")
        self.assertEqual(cfg.get("stepper_x", "position_max"), "300")
        self.assertEqual(cfg.origin["lidar"], os.path.join(d, "sub/b.cfg"))
        self.assertFalse(cfg.has("include a.cfg"))

    def test_defined_in_every_file(self):
        d = tree({"printer.cfg": "[gcode_macro M]\ngcode:\n  G28\n"
                                 "[include o.cfg]\n",
                  "o.cfg": "[gcode_macro m]\ngcode:\n  G1\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.defined_in("GCODE_MACRO M"),
                         [os.path.join(d, "printer.cfg"),
                          os.path.join(d, "o.cfg")])
        self.assertEqual(cfg.defined_in("gcode_macro other"), [])

    def test_merge_later_wins(self):
        d = tree({"printer.cfg": "[bed_mesh]\nmesh_min: 5,5\nmesh_max: 9,9\n"
                                 "[include o.cfg]\n",
                  "o.cfg": "[bed_mesh]\nMesh_Max: 200, 200\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.sections["bed_mesh"],
                         {"mesh_min": "5,5", "mesh_max": "200, 200"})

    def test_gcode_multiline(self):
        d = tree({"printer.cfg": "[gcode_macro start_print]\ngcode:\n"
                                 "    G28\n    M104 S{params.T}\n"
                                 "[gcode_macro _SAF_ON_CANCEL]\ngcode:\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.get("gcode_macro start_print", "gcode"),
                         "\nG28\nM104 S{params.T}")
        self.assertTrue(cfg.has("gcode_macro START_PRINT"))
        self.assertTrue(cfg.has("GCODE_MACRO _saf_on_cancel"))
        self.assertEqual(cfg.macros(), {"START_PRINT", "_SAF_ON_CANCEL"})

    def test_save_config_block_saved_not_sections(self):
        d = tree({"printer.cfg": "[probe]\npin: PA1\n" + SAVED})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.saved["probe"]["z_offset"], "1.2")
        self.assertEqual(cfg.sections["probe"], {"pin": "PA1"})

    def test_missing_include_listed(self):
        d = tree({"printer.cfg": "[include gone.cfg]\n[include none/*.cfg]\n"
                                 "[printer]\nkinematics: cartesian\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.missing, [os.path.join(d, "gone.cfg")])
        self.assertEqual(cfg.get("printer", "kinematics"), "cartesian")

    def test_only_some_files(self):
        # the user's config without the installer's folder: as if those
        # files were never read, the merge order of the others kept
        d = tree({"printer.cfg": "[bed_mesh]\nmesh_min: 5,5\n"
                                 "[include ftb/a.cfg]\n[include o.cfg]\n"
                                 "[include ftb/gone.cfg]\n",
                  "ftb/a.cfg": "[bed_mesh]\nzero_reference_position: 1,2\n"
                               "mesh_min: 7,7\n[lidar]\nx_offset: 3\n",
                  "o.cfg": "[bed_mesh]\nmesh_max: 200, 200\n"
                           "[exclude_object]\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        ftb = os.path.join(d, "ftb") + os.sep
        u = cfg.only(lambda f: not f.startswith(ftb))
        self.assertEqual(u.sections["bed_mesh"],
                         {"mesh_min": "5,5", "mesh_max": "200, 200"})
        self.assertFalse(u.has("lidar"))
        self.assertTrue(u.has("exclude_object"))
        self.assertEqual(u.defined_in("bed_mesh"),
                         [os.path.join(d, "printer.cfg"),
                          os.path.join(d, "o.cfg")])
        self.assertEqual(u.missing, [])
        self.assertEqual([os.path.relpath(f, d) for f in u.files],
                         ["printer.cfg", "o.cfg"])
        # the full config is unchanged
        self.assertEqual(cfg.get("bed_mesh", "mesh_min"), "7,7")
        self.assertTrue(cfg.has("lidar"))

    def test_unreadable_file_is_an_error_not_a_traceback(self):
        d = tree({"printer.cfg": "kinematics: corexy\n[printer]\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertTrue(cfg.errors)
        self.assertIn("printer.cfg", cfg.errors[0])


class IncludeEdit(unittest.TestCase):
    SHAPES = {
        "marker": "[printer]\nkinematics: corexy\n" + SAVED,
        "crlf": "[printer]\r\nkinematics: corexy\r\n",
        "no_newline": "[printer]\nkinematics: corexy",
        "empty": "",
    }

    def test_add_include_before_marker(self):
        out = klipcfg.add_include(self.SHAPES["marker"], LINE)
        head, tail = out.split(MARKER)
        self.assertIn(LINE + "\n", head)
        self.assertEqual(tail, SAVED.split(MARKER)[1])
        self.assertTrue(out.startswith("[printer]\nkinematics: corexy\n"))

    def test_add_include_crlf(self):
        out = klipcfg.add_include(self.SHAPES["crlf"], LINE)
        self.assertIn(LINE + "\r\n", out)
        self.assertNotIn("\n", out.replace("\r\n", ""))

    def test_add_include_no_newline(self):
        out = klipcfg.add_include(self.SHAPES["no_newline"], LINE)
        self.assertIn("kinematics: corexy\n", out)
        self.assertTrue(out.endswith(LINE + "\n"))

    def test_add_include_idempotent(self):
        once = klipcfg.add_include(self.SHAPES["marker"], LINE)
        self.assertEqual(klipcfg.add_include(once, LINE), once)
        # already there by hand (other spacing) counts too
        hand = "[include  freethebeam/freethebeam.cfg]\n[printer]\n"
        self.assertEqual(klipcfg.add_include(hand, LINE), hand)

    def test_remove_line_roundtrip(self):
        for name, text in self.SHAPES.items():
            with self.subTest(name):
                self.assertEqual(
                    klipcfg.remove_line(klipcfg.add_include(text, LINE), LINE),
                    text)

    def test_remove_line_after_user_edit(self):
        out = klipcfg.add_include("[printer]\n", LINE)
        edited = out.replace(LINE, LINE + "\n[extra]")
        self.assertNotIn(LINE, klipcfg.remove_line(edited, LINE))
        self.assertIn("[extra]", klipcfg.remove_line(edited, LINE))

    def test_add_include_result_reads_back(self):
        d = tree({"printer.cfg": klipcfg.add_include(self.SHAPES["marker"],
                                                     LINE),
                  "freethebeam/freethebeam.cfg": "[lidar]\nx_dir: 1\n"})
        cfg = klipcfg.read_config(os.path.join(d, "printer.cfg"))
        self.assertEqual(cfg.get("lidar", "x_dir"), "1")
        self.assertEqual(cfg.saved["probe"]["z_offset"], "1.2")


class Split(unittest.TestCase):
    TEXT = ("# head\n\n# about a\n[a]\nx: 1\n\n# about b\n# more\n[b]\n"
            "gcode:\n  G28\n\n[c]\n")

    def test_split_roundtrip(self):
        parts = klipcfg.split_sections(self.TEXT)
        self.assertEqual("".join(c for n, c in parts), self.TEXT)
        self.assertEqual([n for n, c in parts], [None, "a", "b", "c"])
        self.assertTrue(parts[2][1].startswith("# about b\n# more\n[b]"))
        self.assertTrue(parts[1][1].startswith("# about a\n[a]"))


if __name__ == "__main__":
    unittest.main()
