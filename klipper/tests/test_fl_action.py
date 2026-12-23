"""Acting on the first-layer verdicts (lidar.py _fl_finish, _fl_act,
_fl_pause, _fl_action_on, _fl_feedback / _fl_learn_error), on the simulated
printer of regress_sim.py (the real analysis, verdicts included).

Objects PLATE_A (printed) and BIG_B (40 x 40, `skip` = left bare). "failed"
= no plastic at all in the outline. With First_Layer_Action on:
  - failed objects get EXCLUDE_OBJECT NAME=<name> and a console line (name,
    cells, "no plastic found", how to switch it off);
  - every remaining object failed: PAUSE, nothing excluded;
  - nothing stuck (res["nothing_stuck"], also when res["ok"] is False): PAUSE;
  - off, or FINAL (END_PRINT): report only; a result of an older service (no
    verdict keys): no action, "verdict not available";
  - First_Layer_Learn ignores failed / already excluded objects.
The switch is the output pin First_Layer_Action, else (mainline Klipper
without virtual pins) the saved variable sw_first_layer_action; neither =
off. An optional start_report plugin gets one "first_layer" event; a failing
one changes nothing. Skipped without numpy.
"""
import os
import shutil
import sys
import tempfile
import unittest

try:
    import numpy  # noqa: F401
except ImportError:  # pragma: no cover (CI installs it)
    raise unittest.SkipTest("the simulator needs numpy")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import regress_sim as S  # noqa: E402

A = {"name": "PLATE_A", "polygon": [[120, 120], [180, 120], [180, 170],
                                    [120, 170], [120, 120]]}
B = {"name": "BIG_B", "polygon": [[200, 60], [240, 60], [240, 100],
                                  [200, 100], [200, 60]]}

TMP = None


def setUpModule():
    global TMP
    TMP = tempfile.mkdtemp(prefix="ftb-fl-action-")


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


class Say(S.Gcmd):
    def __init__(self, said, **p):
        S.Gcmd.__init__(self, **p)
        self.said = said

    def respond_info(self, m):
        self.said.append(m)


class Report:
    def __init__(self):
        self.events, self.steps = [], []

    def add_event(self, kind, data):
        self.events.append((kind, data))

    def step(self, *a, **k):
        self.steps.append((a, k))


def run_check(skip=("BIG_B",), excluded=None, action=1, learn=0,
              final=False, objects=(A, B), report=None, mutate=None,
              saved=None):
    """before-scan, print, after-scan -> (env, res, said). mutate(res) is
    applied to the service's answer (an older service has no verdicts);
    saved: extra saved variables."""
    env, world, st = S.fl_setup(TMP, learn=learn, objects=list(objects),
                                skip=skip, excluded=excluded, action=action,
                                report=report)
    if saved:
        env.saved.update(saved)
    L = env.L
    L.cmd_FIRST_LAYER_SCAN(Say([], phase="before", height=0.2,
                               filament_type="PLA", filament_name="PLA Test"))
    assert L.get_status(0)["first_layer_armed"], "before-scan did not arm"
    world.printed = True
    if mutate is not None:
        svc = L._svc

        def call(req, timeout=30.0):
            rep = svc(req, timeout)
            if req.get("cmd") == "fl_analyze":
                mutate(rep["result"])
            return rep
        L._svc = call
    if final:
        gm = L.printer.lookup_object("gcode_move").get_status(0)
        gm["gcode_position"][2] = 0.4
        st["info"] = {"total_layer": 1, "current_layer": 1}
    said = []
    n0 = len(env.log)
    res = L.cmd_FIRST_LAYER_SCAN(Say(said, phase="after",
                                     final=1 if final else 0))
    env.after = env.log[n0:]
    return env, res, said


def cmds(env, name):
    return [x for x in env.after if x.split()[0].upper() == name]


class FlAction(unittest.TestCase):
    def test_failed_object_excluded(self):
        env, res, said = run_check()
        b = [o for o in res["objects"] if o["name"] == "BIG_B"][0]
        self.assertEqual(b["verdict"], "failed")
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"),
                         ["EXCLUDE_OBJECT NAME=BIG_B"])
        self.assertEqual(cmds(env, "PAUSE"), [])
        line = [m for m in said if "BIG_B" in m and "failed" in m
                and "excluded" in m]
        self.assertTrue(line, said)
        # the user can see and undo the decision
        self.assertIn("no plastic found", line[0])
        self.assertIn("First_Layer_Action", line[0])
        self.assertIn("cells", line[0])

    def test_all_remaining_failed_pauses(self):
        # PLATE_A printed but excluded by the user, BIG_B bare: the only
        # object left failed
        env, res, said = run_check(excluded=["PLATE_A"])
        self.assertEqual(cmds(env, "PAUSE"), ["PAUSE"])
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"), [])
        self.assertTrue([m for m in said if "paused" in m and "BIG_B" in m],
                        said)

    def test_nothing_stuck_pauses(self):
        env, res, said = run_check(skip=("PLATE_A", "BIG_B"), learn=1)
        self.assertFalse(res.get("ok"), "the 'too few cells' return")
        self.assertTrue(res.get("nothing_stuck"))
        self.assertEqual(cmds(env, "PAUSE"), ["PAUSE"])
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"), [])
        self.assertTrue([m for m in said
                         if "First-layer check: nothing stuck to the plate"
                         in m], said)
        self.assertNotIn("fl_zoffset", env.saved)

    def test_switch_off_report_only(self):
        env, res, said = run_check(action=0)
        self.assertEqual(cmds(env, "PAUSE"), [])
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"), [])
        self.assertTrue([m for m in said if "verdict" in m and "BIG_B" in m
                         and "failed" in m], said)

    def test_switch_missing_report_only(self):
        env, res, said = run_check(action=None)
        self.assertEqual(cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"),
                         [])

    def test_final_no_action(self):
        env, res, said = run_check(final=True)
        self.assertTrue(res and res.get("objects"))
        self.assertEqual(cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"),
                         [])
        self.assertTrue([m for m in said if "verdict" in m], said)

    def test_old_service_no_action(self):
        def old(res):
            for o in res["objects"]:
                for k in ("verdict", "cells_in", "cells_all", "any_in",
                          "rows_in", "printed_in"):
                    o.pop(k, None)
            res.pop("clean", None)
            res.pop("nothing_stuck", None)
        env, res, said = run_check(mutate=old)
        self.assertEqual(cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"),
                         [])
        self.assertTrue([m for m in said if "verdict not available" in m],
                        said)

    def test_learning_ignores_failed(self):
        env, res, said = run_check(learn=1)
        medA = [o for o in res["objects"] if o["name"] == "PLATE_A"][0][
            "median"]
        applied = round(env.L._fl_z_offset(), 5)
        step = max(-0.03, min(0.03, -0.5 * (medA - 0.2)))
        want = round(max(-0.15, min(0.15, applied + step)), 4)
        self.assertEqual(env.saved["fl_zoffset"]["PLA_Test|0.4"], want)

    def test_learning_ignores_excluded(self):
        # BIG_B is printed (and reads like PLATE_A) but was excluded by the
        # user: no action on it, and left out of the learning error
        env, res, said = run_check(skip=(), excluded=["BIG_B"], learn=1)
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"), [])
        meds = dict((o["name"], o["median"]) for o in res["objects"])
        applied = round(env.L._fl_z_offset(), 5)
        step = max(-0.03, min(0.03, -0.5 * (meds["PLATE_A"] - 0.2)))
        want = round(max(-0.15, min(0.15, applied + step)), 4)
        self.assertEqual(env.saved["fl_zoffset"]["PLA_Test|0.4"], want)
        self.assertTrue([m for m in said if "without BIG_B" in m], said)

    def test_no_learning_when_nothing_left(self):
        env, res, said = run_check(skip=("BIG_B",), excluded=["PLATE_A"],
                                   learn=1)
        self.assertNotIn("fl_zoffset", env.saved)

    def test_already_excluded_not_excluded_again(self):
        env, res, said = run_check(excluded=["BIG_B"])
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"), [])
        self.assertEqual(cmds(env, "PAUSE"), [])

    def test_all_ok_nothing_happens(self):
        env, res, said = run_check(skip=())
        self.assertEqual(cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"),
                         [])

    def test_record_event(self):
        rep = Report()
        env, res, said = run_check(report=rep)
        ev = [d for k, d in rep.events if k == "first_layer"]
        self.assertEqual(len(ev), 1, rep.events)
        self.assertEqual(ev[0]["verdicts"]["BIG_B"], "failed")
        self.assertEqual(ev[0]["verdicts"]["PLATE_A"], "ok")
        self.assertEqual(ev[0]["excluded"], ["BIG_B"])
        self.assertFalse(ev[0]["paused"])

    def test_record_event_paused(self):
        rep = Report()
        env, res, said = run_check(skip=("PLATE_A", "BIG_B"), report=rep)
        ev = [d for k, d in rep.events if k == "first_layer"]
        self.assertEqual(len(ev), 1)
        self.assertTrue(ev[0]["paused"])
        self.assertEqual(ev[0]["excluded"], [])

    def test_a_failing_report_changes_nothing(self):
        class Bad:
            def add_event(self, *a):
                raise RuntimeError("boom")

            def step(self, *a, **k):
                pass
        with self.assertLogs(level="ERROR"):
            env, res, said = run_check(report=Bad())
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"),
                         ["EXCLUDE_OBJECT NAME=BIG_B"])


class SwitchFromSavedVariable(unittest.TestCase):
    """Mainline Klipper without virtual pins: the saved variable
    sw_first_layer_action is the switch."""

    def test_saved_variable_on_excludes(self):
        env, res, said = run_check(action=None,
                                   saved={"sw_first_layer_action": 1})
        self.assertEqual(cmds(env, "EXCLUDE_OBJECT"),
                         ["EXCLUDE_OBJECT NAME=BIG_B"])

    def test_saved_variable_on_pauses_when_nothing_stuck(self):
        env, res, said = run_check(skip=("PLATE_A", "BIG_B"), action=None,
                                   saved={"sw_first_layer_action": 1})
        self.assertEqual(cmds(env, "PAUSE"), ["PAUSE"])

    def test_saved_variable_zero_or_absent_is_off(self):
        for saved in ({"sw_first_layer_action": 0}, None):
            env, res, said = run_check(action=None, saved=saved)
            self.assertEqual(
                cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"), [], saved)
            self.assertTrue([m for m in said
                             if "First_Layer_Action is off" in m], said)

    def test_pin_wins_over_saved_variable(self):
        env, res, said = run_check(action=0,
                                   saved={"sw_first_layer_action": 1})
        self.assertEqual(cmds(env, "PAUSE") + cmds(env, "EXCLUDE_OBJECT"),
                         [])

    def test_switch_on_directly(self):
        env, world, st = S.fl_setup(TMP)
        L = env.L
        self.assertFalse(L._fl_action_on())
        env.saved["sw_first_layer_action"] = 1
        self.assertTrue(L._fl_action_on())
        env.saved["sw_first_layer_action"] = "junk"
        self.assertFalse(L._fl_action_on())


if __name__ == "__main__":
    unittest.main(verbosity=2)
