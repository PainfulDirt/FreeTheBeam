"""Kalico API differences between Pellcorp's aug2026 and nov2026 builds
(nov2026 = Kalico v2026.11 with motion_queuing):

- motion_report.trapqs -> dtrapqs
- the load cell probe: no get_printer_probe() and no LOAD_CELL_PROBE
  command; probes live in probe_list, touch with PROBE PROBE=<name>
- axis_twist_compensation: a mesh per probe instead of z_compensations

The fakes have the shape of each version (checked against both source
trees on the development printer); everything must work on both."""
import unittest

import fake_klipper as F

O = F.Obj


def nov2026_probe_list(load_cell, default):
    probes = {"load_cell_probe": load_cell, "probe": default}
    return O(get_probe=lambda n: probes.get(n),
             get_default_probe=lambda: default)


def nov2026_lidar(**kw):
    """Lidar on a nov2026-shaped printer: [load_cell_probe] without
    get_printer_probe, its probe in probe_list; PROBE PROBE=load_cell_probe
    sets that probe's last_z_result."""
    pp = O(last_z_result=None, probe_name="load_cell_probe")

    def on_gcode(line, objs):
        if line.startswith("PROBE PROBE=load_cell_probe"):
            pp.last_z_result = 0.012
    L, log, objs = F.make_lidar(on_gcode=on_gcode, **kw)
    objs["load_cell_probe"] = O()
    objs["probe_list"] = nov2026_probe_list(pp, O())
    return L, log, objs, pp


class TestTrapq(unittest.TestCase):
    def test_both_versions(self):
        L, _, objs = F.make_lidar()
        objs["motion_report"] = O(trapqs={"toolhead": "aug"})
        self.assertEqual(L._toolhead_trapq(), "aug")
        objs["motion_report"] = O(dtrapqs={"toolhead": "nov"})
        self.assertEqual(L._toolhead_trapq(), "nov")


class TestLoadCellTouch(unittest.TestCase):
    def test_aug2026_load_cell_probe_command(self):
        L, log, _ = F.make_lidar(load_cell=True)
        self.assertEqual(L._touch(3), 0.0)
        self.assertEqual(log, ["LOAD_CELL_PROBE SAMPLES=3"
                               " SAMPLES_RESULT=median"])

    def test_nov2026_probe_command_with_the_load_cell(self):
        L, log, _, pp = nov2026_lidar()
        self.assertEqual(L._touch_mode(), "load_cell")
        L._touch_ready(F.Gcmd())
        self.assertEqual(L._touch(3), 0.012)
        self.assertEqual(log, ["PROBE PROBE=load_cell_probe SAMPLES=3"
                               " SAMPLES_RESULT=median"])

    def test_nov2026_unregistered_load_cell_refused_before_moving(self):
        L, log, objs, _ = nov2026_lidar()
        objs["probe_list"] = nov2026_probe_list(None, O())
        with self.assertRaises(F.Err) as e:
            L._touch_ready(F.Gcmd())
        self.assertIn("load cell probe", str(e.exception))
        self.assertEqual(log, [])

    def test_nov2026_grid_calibration_touches(self):
        """LIDAR_GRID_CALIBRATE's touch loop on nov2026: no
        LOAD_CELL_PROBE anywhere, every tap through PROBE PROBE=."""
        L, log, _, _ = nov2026_lidar(load_cell=False)
        L._check_reach = lambda *a, **k: None
        out = L.touch_grid(F.Gcmd(), [(50.0, 50.0), (250.0, 250.0)])
        text = "\n".join(log)
        self.assertNotIn("LOAD_CELL_PROBE", text)
        self.assertTrue(out)
        self.assertTrue(all(p[2] == 0.012 for p in out))


class TestProbeTwist(unittest.TestCase):
    def test_none(self):
        L, _, _ = F.make_lidar()
        self.assertFalse(L._probe_twist_on())

    def test_aug2026_table(self):
        for comps, want in (([], False), ([0.1, -0.1], True)):
            L, _, objs = F.make_lidar()
            objs["axis_twist_compensation"] = O(z_compensations=comps)
            self.assertEqual(L._probe_twist_on(), want)

    def test_nov2026_mesh_per_probe(self):
        default = O()
        for comp, want in ((None, False), (O(mesh=None), False),
                           (O(mesh=object()), True)):
            L, _, objs = F.make_lidar()
            objs["axis_twist_compensation"] = O(
                get_compensation=lambda p, c=comp: c if p is default
                else None)
            objs["probe_list"] = nov2026_probe_list(O(), default)
            self.assertEqual(L._probe_twist_on(), want)


if __name__ == "__main__":
    unittest.main()
