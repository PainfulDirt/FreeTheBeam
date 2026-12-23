"""LIDAR_PA_ANALYZE (the LiDAR PA test without the camera helper) saves its
result per filament like the other PA calibrations (filament_pa, 0.6.0):
the filament named in the test layout, else the last printed one, else
"unknown"; APPLY=0 saves nothing. On the harness of test_pa_flow.py."""
import json
import os
import unittest

import test_pa_flow as T
from fake_klipper import Gcmd


def analyze(L, test, **p):
    with open(os.path.join(L.data_dir, "pa_test.json"), "w") as f:
        json.dump(test, f)
    L.pa_test = None

    def svc(req, timeout=30.0):
        L.ev.append(("svc", req["cmd"]))
        return {"result": {"ok": True, "pa": 0.0412,
                           "report": ["  pa fit"]}}
    L._svc = svc
    L.cmd_LIDAR_PA_ANALYZE(Gcmd(BASE="b", SCAN="s", **p))


class PaAnalyzeSave(unittest.TestCase):
    def test_saved_for_the_tests_filament(self):
        L = T.make(variables={"filament_pa": {"PETG": 0.05}})
        analyze(L, {"filament_name": "PLA Matte", "filament_type": "PLA"})
        s = "\n".join(T.saves(L))
        self.assertIn("SAVE_VARIABLE VARIABLE=filament_pa VALUE="
                      "\"{'PETG':0.05,'PLA_Matte|0.4':0.0412}\"", s)
        self.assertNotIn("lidar_pa", s)
        self.assertTrue(any(e[0] == "gcode" and
                            "SET_PRESSURE_ADVANCE ADVANCE=0.0412" in e[1]
                            for e in L.ev))

    def test_old_layout_without_a_filament(self):
        L = T.make()
        analyze(L, {})
        self.assertIn("'unknown|0.4':0.0412", "\n".join(T.saves(L)))

    def test_apply_0_saves_nothing(self):
        L = T.make()
        analyze(L, {"filament_name": "PLA"}, APPLY=0)
        self.assertEqual(T.saves(L), [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
