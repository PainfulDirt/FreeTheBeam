"""filament_store.py: per-filament saved values (flow, PA, first-layer Z
offset, line ramp, LiDAR bias) by name and nozzle ("<name>|0.4"; keys from
0.6.0 without a nozzle are the 0.4 nozzle's), with aliases and a " vN"
fallback, applied at START_PRINT by FILAMENT_APPLY; FILAMENT_ALIAS,
FILAMENT_STATUS. More (nozzle keys, clamps, export) in
test_filament_store_nozzle.py.

Fakes for the printer, gcode (records scripts and console lines),
save_variables, output_pin First_Layer_Learn, print_stats and an optional
start_report plugin. Without the First_Layer_Learn pin (mainline Klipper
without virtual pins) the saved variable sw_first_layer_learn is the switch.
"""
import unittest

import fake_klipper  # noqa: F401  (klipper/ on sys.path)
import filament_store as fs  # noqa: E402

MATTE = "PLA Matte @My Printer"
MATTE_KEY = "PLA_Matte_@My_Printer"


class CmdError(Exception):
    pass


class Gcmd:
    def __init__(self, gcode, **params):
        self.params = {k.upper(): v for k, v in params.items()}
        self.gcode = gcode

    def get_command_parameters(self):
        return dict(self.params)

    def get(self, name, default=None):
        if name in self.params:
            return str(self.params[name])
        if default is None:
            raise CmdError("Error on '%s': missing %s" % ("CMD", name))
        return default

    def get_int(self, name, default=0):
        return int(self.params[name]) if name in self.params else default

    def error(self, msg):
        return CmdError(msg)

    def respond_info(self, msg, log=True):
        self.gcode.out.append(msg)

    def respond_raw(self, msg):
        self.gcode.out.append(msg)


class Gcode:
    def __init__(self):
        self.cmds = {}
        self.scripts = []
        self.out = []

    def register_command(self, name, fn, desc=None):
        self.cmds[name] = fn

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def respond_info(self, msg, log=True):
        self.out.append(msg)


class SaveVariables:
    def __init__(self, variables):
        self.allVariables = variables


class Pin:
    def __init__(self, value):
        self.value = value

    def get_status(self, eventtime):
        return {"value": self.value}


class PrintStats:
    def __init__(self, state="printing", filename="part.gcode"):
        self.state, self.filename = state, filename

    def get_status(self, eventtime):
        return {"state": self.state, "filename": self.filename}


class Report:
    def __init__(self):
        self.steps = []

    def step(self, *a, **kw):
        self.steps.append((a, kw))


class Reactor:
    def monotonic(self):
        return 100.0


class Printer:
    command_error = CmdError

    def __init__(self, variables, learn=1, filename="part.gcode", report=None):
        """learn=None: no output pin First_Layer_Learn (mainline Klipper
        without virtual pins)."""
        self.gcode = Gcode()
        self.objs = {"gcode": self.gcode,
                     "save_variables": SaveVariables(variables),
                     "print_stats": PrintStats("printing", filename)}
        if learn is not None:
            self.objs["output_pin First_Layer_Learn"] = Pin(learn)
        if report is not None:
            self.objs["start_report"] = report
        self.reactor = Reactor()

    def get_reactor(self):
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objs.get(name, default)

    def register_event_handler(self, ev, cb):
        pass


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return default


def make(variables=None, **kw):
    pr = Printer(variables if variables is not None else {}, **kw)
    store = fs.load_config(Config(pr))
    pr.objs["filament_store"] = store
    return pr, store


def run(pr, cmd, **params):
    g = Gcmd(pr.gcode, **params)
    pr.gcode.cmds[cmd](g)
    return g


def apply(pr, **params):
    pr.gcode.scripts[:] = []
    pr.gcode.out[:] = []
    run(pr, "FILAMENT_APPLY", **params)
    return list(pr.gcode.scripts), "\n".join(pr.gcode.out)


def m221(scripts):
    return [s for s in scripts if s.startswith("M221")]


class KeyTests(unittest.TestCase):
    def test_key(self):
        self.assertEqual(fs.filament_key("PLA Matte @My Printer v2", "PLA"),
                         "PLA_Matte_@My_Printer_v2")
        self.assertEqual(fs.filament_key("", "PETG"), "PETG")
        self.assertEqual(fs.filament_key("", ""), "unknown")
        self.assertEqual(fs.filament_key('PLA "X"', ""), "PLA_X")
        self.assertEqual(fs.filament_key("PLA 'Y'", ""), "PLA_Y")
        self.assertEqual(fs.filament_key("PLA"), "PLA")

    def test_store_key(self):
        _, store = make()
        self.assertEqual(store.key('PLA "X"', "PETG"), "PLA_X|0.4")
        self.assertEqual(store.key("", "PETG"), "PETG|0.4")


class ResolveTests(unittest.TestCase):
    T = {"A|0.4": 1, "B|0.4": 2}

    def test_resolve_order(self):
        r = fs.resolve
        self.assertEqual(r(self.T, "A|0.4", {}), (1, "A|0.4", "exact"))
        self.assertEqual(r(self.T, "X|0.4", {"X": "B"}),
                         (2, "B|0.4", "alias"))
        self.assertEqual(r(self.T, "A_v2|0.4", {}), (1, "A|0.4", "version"))
        # an exact entry beats the alias
        self.assertEqual(r({"A|0.4": 1, "X|0.4": 3}, "X|0.4", {"X": "A"}),
                         (3, "X|0.4", "exact"))
        # the alias beats the version rule
        self.assertEqual(r(self.T, "A_v3|0.4", {"A_v3": "B"}),
                         (2, "B|0.4", "alias"))
        self.assertEqual(r(self.T, "Q|0.4", {}), (None, None, None))
        self.assertEqual(r(self.T, "Q_v2|0.4", {"Q": "A"}),
                         (None, None, None))
        # another nozzle has its own values
        self.assertEqual(r(self.T, "A|0.6", {}), (None, None, None))

    def test_old_keys_are_the_04_nozzle(self):
        # 0.6.0 saved keys without a nozzle: read for 0.4 only, after the
        # new keys, with the same three rules
        old = {"A": 1, "B": 2}
        r = fs.resolve
        self.assertEqual(r(old, "A|0.4", {}), (1, "A", "legacy"))
        self.assertEqual(r(old, "X|0.4", {"X": "B"}), (2, "B", "legacy"))
        self.assertEqual(r(old, "A_v2|0.4", {}), (1, "A", "legacy"))
        self.assertEqual(r(old, "A|0.6", {}), (None, None, None))
        self.assertEqual(r({"A": 1, "A|0.4": 5}, "A|0.4", {}),
                         (5, "A|0.4", "exact"))

    def test_alias_one_level_only(self):
        # X -> Y, Y -> A: X does not reach A
        self.assertEqual(fs.resolve({"A|0.4": 1}, "X|0.4",
                                    {"X": "Y", "Y": "A"}),
                         (None, None, None))

    def test_alias_to_missing_falls_through_to_version(self):
        self.assertEqual(fs.resolve({"A|0.4": 1}, "A_v2|0.4", {"A_v2": "Z"}),
                         (1, "A|0.4", "version"))

    def test_version_needs_digits(self):
        self.assertEqual(fs.resolve({"A|0.4": 1}, "A_vx|0.4", {}),
                         (None, None, None))
        self.assertEqual(fs.resolve({"A|0.4": 1}, "A_v12|0.4", {}),
                         (1, "A|0.4", "version"))

    def test_none_value_is_a_miss(self):
        self.assertEqual(fs.resolve({"A": None}, "A", {}), (None, None, None))

    def test_bad_tables(self):
        self.assertEqual(fs.resolve(None, "A", None), (None, None, None))


class FlowFactorTests(unittest.TestCase):
    def test_entries(self):
        e = {"f": 0.94, "dfdh": 4.3, "z": 0.015}
        self.assertAlmostEqual(fs.flow_factor(e, 0.005), 0.983)
        self.assertEqual(fs.flow_factor(0.97, 0.3), 0.97)
        self.assertEqual(fs.flow_factor({"f": 0.7, "dfdh": 4.3, "z": 0.0}, 0.0), 0.8)
        self.assertEqual(fs.flow_factor({"f": 1.5}, 0.0), 1.2)
        self.assertAlmostEqual(fs.flow_factor({"f": 0.95}, 0.0), 0.95)


class ApplyTests(unittest.TestCase):
    def test_apply_matte_v2(self):
        pr, _ = make({"lidar_flow": {MATTE_KEY + "|0.4": 0.9615}})
        scripts, out = apply(pr, NAME=MATTE + " v2")
        self.assertEqual(m221(scripts), ["M221 S104.0"])
        self.assertIn("from %s|0.4 (alias of %s_v2|0.4)"
                      % (MATTE_KEY, MATTE_KEY), out)
        # a 0.6.0 key (no nozzle) is the 0.4 nozzle's
        pr, _ = make({"lidar_flow": {MATTE_KEY: 0.9615}})
        scripts, out = apply(pr, NAME=MATTE + " v2")
        self.assertEqual(m221(scripts), ["M221 S104.0"])
        self.assertIn("from %s (old key, 0.4 nozzle)" % (MATTE_KEY,), out)
        scripts, out = apply(pr, NAME=MATTE + " v2", NOZZLE="0.6")
        self.assertEqual(m221(scripts), ["M221 S100.0"])

    def test_flow_dict_with_learned_offset(self):
        v = {"lidar_flow": {"PLA_Matte": {"f": 0.94, "dfdh": 4.3, "z": 0.015,
                                          "t": "2026-11-08"}},
             "fl_zoffset": {"PLA_Matte": 0.005}}
        pr, _ = make(v)
        scripts, _ = apply(pr, NAME="PLA Matte")
        self.assertEqual(m221(scripts), ["M221 S101.7"])

    def test_flow_old_float_entry(self):
        pr, _ = make({"lidar_flow": {"PLA": 0.97}})
        self.assertEqual(m221(apply(pr, NAME="PLA")[0]), ["M221 S103.1"])

    def test_flow_nothing_saved(self):
        pr, _ = make({})
        scripts, out = apply(pr, NAME="PLA")
        self.assertEqual(m221(scripts), ["M221 S100.0"])
        self.assertIn("nothing saved", out)

    def test_flow_dict_f95(self):
        v = {"lidar_flow": {"PLA": {"f": 0.95, "dfdh": 4.3, "z": 0.0, "t": "x"}}}
        pr, _ = make(v)
        self.assertEqual(m221(apply(pr, NAME="PLA")[0]), ["M221 S105.3"])

    def test_flow_test_print_file(self):
        pr, _ = make({"lidar_flow": {"PLA": 0.9}, "filament_pa": {"PLA": 0.04}},
                     filename="lidar_pa_flow_test.gcode")
        scripts, _ = apply(pr, NAME="PLA")
        self.assertEqual(m221(scripts), ["M221 S100.0"])
        # the calibration print sets its own PA
        self.assertFalse([s for s in scripts if "PRESSURE" in s])
        self.assertIsNone(pr.objs["filament_store"].get_status(0)["pa"])

    def test_flow_test_name_outside_a_print_is_normal(self):
        pr, _ = make({"lidar_flow": {"PLA": 0.9}}, filename="lidar_pa_flow_test.gcode")
        pr.objs["print_stats"].state = "standby"
        self.assertEqual(m221(apply(pr, NAME="PLA")[0]), ["M221 S111.1"])

    def test_flow_clamped(self):
        v = {"lidar_flow": {"PLA": {"f": 0.70, "dfdh": 4.3, "z": 0.0, "t": "x"}}}
        pr, _ = make(v)
        self.assertEqual(m221(apply(pr, NAME="PLA")[0]), ["M221 S125.0"])

    def test_type_is_the_fallback_name(self):
        pr, _ = make({"lidar_flow": {"PETG": 1.0}})
        scripts, _ = apply(pr, TYPE="PETG")
        self.assertEqual(m221(scripts), ["M221 S100.0"])
        self.assertEqual(pr.objs["filament_store"].get_status(0)["key"],
                         "PETG|0.4")

    def test_offset(self):
        pr, _ = make({"fl_zoffset": {"PLA": 0.03}}, learn=1)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.030", scripts)
        # learn off: nothing learned (nor the last print's) carries over
        pr, _ = make({"fl_zoffset": {"PLA": 0.03}}, learn=0)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts)
        self.assertNotIn("SET_GCODE_OFFSET Z=0.030", scripts)

    def test_offset_nothing_learned(self):
        pr, _ = make({}, learn=1)
        scripts, out = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts)
        self.assertIn("nothing saved for PLA", out)

    def test_offset_by_version(self):
        pr, _ = make({"fl_zoffset": {"PLA|0.4": -0.02}})
        scripts, out = apply(pr, NAME="PLA v3")
        self.assertIn("SET_GCODE_OFFSET Z=-0.020", scripts)
        self.assertIn("alias of PLA_v3|0.4", out)

    def test_pa(self):
        pr, store = make({"filament_pa": {"PLA|0.4": 0.0404}})
        scripts, _ = apply(pr, NAME="PLA")
        st = store.get_status(0)
        self.assertEqual(st["pa"], 0.0404)
        self.assertEqual(st["key"], "PLA|0.4")
        self.assertEqual(st["pa_source"], "PLA|0.4")
        self.assertIn("SET_PRESSURE_ADVANCE ADVANCE=0.0404 FORCE=1", scripts)
        # none saved: no PA line, status empty
        pr, store = make({})
        scripts, _ = apply(pr, NAME="PLA")
        st = store.get_status(0)
        self.assertIsNone(st["pa"])
        self.assertIsNone(st["pa_source"])
        self.assertEqual(st["key"], "PLA|0.4")
        self.assertFalse([s for s in scripts if "PRESSURE" in s])

    def test_pa_by_alias_source(self):
        pr, store = make({"filament_pa": {"PLA": 0.0404},
                          "filament_alias": {"PLA_X": "PLA"}})
        apply(pr, NAME="PLA X")
        self.assertEqual(store.get_status(0)["pa"], 0.0404)
        self.assertEqual(store.get_status(0)["pa_source"], "PLA")

    def test_clear_resets_pa(self):
        pr, store = make({"filament_pa": {"PLA": 0.0404}})
        apply(pr, NAME="PLA")
        self.assertEqual(store.get_status(0)["pa"], 0.0404)
        scripts, _ = apply(pr, CLEAR=1)
        self.assertEqual(scripts, [])
        self.assertEqual(store.get_status(0),
                         {"key": None, "nozzle": 0.4, "pa": None,
                          "pa_source": None})

    def test_last_filament_name(self):
        pr, _ = make({"last_filament_name": "PETG"})
        scripts, _ = apply(pr, NAME="PLA Matte")
        self.assertIn("SAVE_VARIABLE VARIABLE=last_filament_name"
                      " VALUE=\"'PLA_Matte|0.4'\"", scripts)
        # unchanged: not saved again; no NAME (type only): not saved
        pr, _ = make({"last_filament_name": "PLA_Matte|0.4"})
        self.assertFalse([s for s in apply(pr, NAME="PLA Matte")[0]
                          if "last_filament_name" in s])
        pr, _ = make({"last_filament_name": "PETG"})
        self.assertFalse([s for s in apply(pr, TYPE="PLA")[0]
                          if "last_filament_name" in s])

    def test_report_step(self):
        rep = Report()
        pr, _ = make({"lidar_flow": {MATTE_KEY: 0.9615}}, report=rep)
        apply(pr, NAME=MATTE + " v2")
        self.assertEqual(len(rep.steps), 1)
        a, kw = rep.steps[0]
        self.assertEqual(a, ("filament",))
        self.assertAlmostEqual(kw["flow"], 1.04, places=3)
        self.assertIsNone(kw["pa"])
        self.assertIsNone(kw["pa_src"])
        self.assertEqual(kw["z_offset"], 0.0)

    def test_report_step_with_pa_and_offset(self):
        rep = Report()
        pr, _ = make({"filament_pa": {"PLA": 0.04}, "fl_zoffset": {"PLA": 0.03}},
                     report=rep)
        apply(pr, NAME="PLA")
        kw = rep.steps[0][1]
        self.assertEqual(kw["pa"], 0.04)
        self.assertEqual(kw["pa_src"], "PLA")
        self.assertEqual(kw["z_offset"], 0.03)

    def test_report_failure_never_stops(self):
        class Bad(Report):
            def step(self, *a, **kw):
                raise RuntimeError("boom")
        pr, _ = make({}, report=Bad())
        with self.assertLogs(level="ERROR"):
            scripts, _ = apply(pr, NAME="PLA")
        self.assertEqual(m221(scripts), ["M221 S100.0"])

    def test_clear_sends_no_report(self):
        rep = Report()
        pr, _ = make({}, report=rep)
        apply(pr, CLEAR=1)
        self.assertEqual(rep.steps, [])

    def test_bad_saved_entry_does_not_raise(self):
        pr, _ = make({"lidar_flow": {"PLA": "junk"}, "fl_zoffset": {"PLA": "x"}})
        scripts, out = apply(pr, NAME="PLA")
        self.assertEqual(m221(scripts), ["M221 S100.0"])
        self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts)

    def test_script_error_is_reported_not_raised(self):
        pr, _ = make({"filament_pa": {"PLA": 0.04}})

        def boom(script):
            if script.startswith("SET_PRESSURE"):
                raise CmdError("nope")
        pr.gcode.run_script_from_command = boom
        with self.assertLogs(level="ERROR"):
            run(pr, "FILAMENT_APPLY", NAME="PLA")
        self.assertTrue(any("nope" in m for m in pr.gcode.out))


class AliasCmdTests(unittest.TestCase):
    def test_alias_cmds(self):
        pr, _ = make({})
        run(pr, "FILAMENT_ALIAS", NAME="PLA Matte v2", TO="PLA Matte")
        self.assertEqual(
            pr.gcode.scripts[-1],
            "SAVE_VARIABLE VARIABLE=filament_alias VALUE=\"{'PLA_Matte_v2':'PLA_Matte'}\"")
        # more than one alias, removal empties it
        pr, _ = make({"filament_alias": {"PLA_Matte_v2": "PLA_Matte"}})
        run(pr, "FILAMENT_ALIAS", NAME="PLA Matte v2", REMOVE=1)
        self.assertEqual(pr.gcode.scripts[-1],
                         "SAVE_VARIABLE VARIABLE=filament_alias VALUE=\"{}\"")
        pr, _ = make({"filament_alias": {"A": "B"}})
        run(pr, "FILAMENT_ALIAS", NAME="C", TO="D")
        self.assertEqual(pr.gcode.scripts[-1],
                         "SAVE_VARIABLE VARIABLE=filament_alias VALUE=\"{'A':'B','C':'D'}\"")

    def test_alias_errors(self):
        pr, _ = make({})
        with self.assertRaises(CmdError):
            run(pr, "FILAMENT_ALIAS", NAME="PLA Matte", TO="PLA_Matte")
        with self.assertRaises(CmdError):
            run(pr, "FILAMENT_ALIAS", NAME="PLA Matte")
        with self.assertRaises(CmdError):
            run(pr, "FILAMENT_ALIAS", TO="PLA")
        self.assertEqual(pr.gcode.scripts, [])

    def test_remove_missing_is_a_message(self):
        pr, _ = make({})
        run(pr, "FILAMENT_ALIAS", NAME="X", REMOVE=1)
        self.assertEqual(pr.gcode.scripts, [])
        self.assertTrue(pr.gcode.out)


class LookupTests(unittest.TestCase):
    def test_bias_by_plate(self):
        pr, store = make({"fl_bias": {"dark_plate": {"PLA|0.4": -0.037}}})
        self.assertEqual(store.lookup("fl_bias", "PLA_v2|0.4",
                                      plate="dark_plate"),
                         (-0.037, "PLA|0.4", "version"))
        self.assertEqual(store.lookup("fl_bias", "PLA|0.4",
                                      plate="rough_plate"),
                         (None, None, None))
        self.assertEqual(store.lookup("fl_bias", "PLA|0.4"),
                         (None, None, None))

    def test_datasets(self):
        pr, store = make({"lidar_flow": {"A|0.4": 0.9},
                          "fl_zoffset": {"A|0.4": 0.01},
                          "fl_line_ramp": {"A|0.4": [-0.9, -1.0]},
                          "filament_pa": {"A|0.4": 0.03},
                          "filament_alias": {"B": "A"}})
        self.assertEqual(store.lookup("lidar_flow", "B|0.4"),
                         (0.9, "A|0.4", "alias"))
        self.assertEqual(store.lookup("fl_zoffset", "A|0.4"),
                         (0.01, "A|0.4", "exact"))
        self.assertEqual(store.lookup("fl_line_ramp", "A_v2|0.4"),
                         ([-0.9, -1.0], "A|0.4", "version"))
        self.assertEqual(store.lookup("filament_pa", "A|0.4"),
                         (0.03, "A|0.4", "exact"))
        with self.assertRaises(ValueError):
            store.lookup("nope", "A|0.4")

    def test_reads_variables_on_each_call(self):
        pr, store = make({})
        self.assertEqual(store.lookup("filament_pa", "A|0.4"),
                         (None, None, None))
        pr.objs["save_variables"].allVariables["filament_pa"] = {"A|0.4": 0.05}
        self.assertEqual(store.lookup("filament_pa", "A|0.4"),
                         (0.05, "A|0.4", "exact"))

    def test_no_save_variables(self):
        pr, store = make({})
        del pr.objs["save_variables"]
        self.assertEqual(store.lookup("lidar_flow", "A"), (None, None, None))


class StatusCmdTests(unittest.TestCase):
    V = {"lidar_flow": {MATTE_KEY: 0.9615, "PLA": {"f": 0.95, "dfdh": 4.3,
                                                    "z": 0.0}},
         "fl_zoffset": {"PLA": 0.03},
         "fl_line_ramp": {"PLA": [-0.9, -1.1]},
         "fl_bias": {"dark_plate": {"PLA": -0.037}},
         "filament_pa": {"PLA": 0.0404},
         "filament_alias": {MATTE_KEY + "_v2": MATTE_KEY},
         "lidar_plate": "dark_plate"}

    def test_status_lists_all(self):
        pr, _ = make(self.V)
        run(pr, "FILAMENT_STATUS")
        out = "\n".join(pr.gcode.out)
        self.assertIn(MATTE_KEY, out)
        self.assertIn("PLA", out)
        self.assertIn("0.0404", out)
        self.assertIn("-0.037", out)
        self.assertIn("dark_plate", out)
        self.assertIn(MATTE_KEY + "_v2", out)   # the alias line
        self.assertEqual(pr.gcode.scripts, [])

    def test_status_one_filament(self):
        pr, _ = make(self.V)
        run(pr, "FILAMENT_STATUS", NAME=MATTE + " v2")
        out = "\n".join(pr.gcode.out)
        self.assertIn("M221 S104.0", out)
        self.assertIn(MATTE_KEY, out)
        # V holds 0.6.0 keys (no nozzle): found as the 0.4 nozzle's
        self.assertIn("old key, 0.4 nozzle", out)
        self.assertEqual(pr.gcode.scripts, [])

    def test_status_empty(self):
        pr, _ = make({})
        run(pr, "FILAMENT_STATUS")
        self.assertTrue(pr.gcode.out)


class LearnSwitchFallback(unittest.TestCase):
    """No output pin First_Layer_Learn: the saved variable decides."""

    def test_saved_switch_on_applies_the_learned_offset(self):
        pr, _ = make({"fl_zoffset": {"PLA": 0.03}, "sw_first_layer_learn": 1},
                     learn=None)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.030", scripts)

    def test_saved_switch_off_or_absent_resets_the_offset(self):
        for extra in ({"sw_first_layer_learn": 0}, {}):
            v = {"fl_zoffset": {"PLA": 0.03}}
            v.update(extra)
            pr, _ = make(v, learn=None)
            scripts, _ = apply(pr, NAME="PLA")
            self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts, extra)
            self.assertNotIn("SET_GCODE_OFFSET Z=0.030", scripts, extra)

    def test_bad_saved_switch_is_off(self):
        pr, _ = make({"fl_zoffset": {"PLA": 0.03},
                      "sw_first_layer_learn": "junk"}, learn=None)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts)

    def test_pin_wins_over_saved_switch(self):
        pr, _ = make({"fl_zoffset": {"PLA": 0.03}, "sw_first_layer_learn": 1},
                     learn=0)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.000", scripts)
        pr, _ = make({"fl_zoffset": {"PLA": 0.03}, "sw_first_layer_learn": 0},
                     learn=1)
        scripts, _ = apply(pr, NAME="PLA")
        self.assertIn("SET_GCODE_OFFSET Z=0.030", scripts)


if __name__ == "__main__":
    unittest.main()
