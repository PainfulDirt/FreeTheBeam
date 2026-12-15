# Filament card: per-filament saved values by name (FreeTheBeam)
#
# Calibrations and the first-layer check save values per filament (variables
# in variables.cfg, key = the slicer's FILAMENT_NAME with spaces as "_" and
# quotes removed, else the type, else "unknown"):
#
#   lidar_flow    {key: flow factor, or {"f", "dfdh", "z", "t"}}
#   fl_zoffset    {key: learned first-layer Z offset (mm)}
#   fl_line_ramp  {key: [last fitted laser-line ramps (um/mm)]}
#   fl_bias       {plate: {key: LiDAR bias (mm)}}
#   filament_pa   {key: pressure advance}
#   filament_alias {key: key of another filament}
#
# A value is looked up by the exact key, then by filament_alias[key] (one
# level), then by the key with a trailing "_v<digits>" removed ("PLA Matte v2"
# finds what was saved for "PLA Matte"). The first hit wins and the source is
# reported. Writes always go to the exact key of the current filament (the
# callers do that; this plugin only reads, except for the alias table and
# last_filament_name).
#
#   [filament_store]
#
#   FILAMENT_APPLY NAME=<slicer's name> [TYPE=<type>] [CLEAR=1]
#       START_PRINT's filament step: M221 (100 / flow factor; always set,
#       Klipper keeps M221 across prints; S100 in the calibration print
#       lidar_pa_flow_test.gcode), SET_GCODE_OFFSET Z (the learned offset when
#       First_Layer_Learn is on, else 0), SET_PRESSURE_ADVANCE ... FORCE=1 when
#       a PA is saved, last_filament_name. One console line per value, and a
#       "filament" step in an optional start_report plugin (not part of
#       FreeTheBeam). FORCE=1 is for a SET_PRESSURE_ADVANCE wrapper that
#       keeps the saved PA against the file's (plain Klipper ignores it).
#       CLEAR=1 forgets this print's key and PA (no G-code). Without such a
#       wrapper a PA the slicer sends after START_PRINT wins: switch PA off
#       in the slicer for filaments with a saved one.
#   FILAMENT_STATUS [NAME=<name>]
#       every key with its saved values and the aliases, or what START_PRINT
#       would use for one filament and from where.
#   FILAMENT_ALIAS NAME=<name> TO=<name> | NAME=<name> REMOVE=1
#
# Python API: filament_key(), resolve(), flow_factor(); FilamentStore.key(),
# .lookup(dataset, key, plate=None) -> (value, source key, how) with how
# "exact" | "alias" | "version" (or (None, None, None)).
# Status: printer["filament_store"]: key, pa, pa_source of the running print.
#
# Copy or symlink into klippy/plugins next to lidar.py (lidar.py works
# without it: then exact keys only). The switch First_Layer_Learn is the
# output pin of that name, else the saved variable sw_first_layer_learn.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import re

TEST_FILE = "lidar_pa_flow_test.gcode"
FLOW_MIN, FLOW_MAX = 0.8, 1.2
_VERSION = re.compile(r"_v\d+$")
DATASETS = ("lidar_flow", "fl_zoffset", "fl_line_ramp", "fl_bias",
            "filament_pa")


def filament_key(name, ftype=""):
    """The key of a filament: its name with spaces as "_" and quotes removed,
    else its type, else "unknown"."""
    k = str(name or "").replace(" ", "_").replace('"', "").replace("'", "")
    if k:
        return k
    k = str(ftype or "").replace(" ", "_").replace('"', "").replace("'", "")
    return k or "unknown"


def resolve(table, key, aliases):
    """(value, source key, how) for key in table: exact, then through one
    alias, then without a trailing _v<digits>; (None, None, None) if none."""
    if not isinstance(table, dict):
        return None, None, None
    if not isinstance(aliases, dict):
        aliases = {}
    if table.get(key) is not None:
        return table[key], key, "exact"
    target = aliases.get(key)
    if target is not None and table.get(target) is not None:
        return table[target], target, "alias"
    m = _VERSION.search(key)
    if m:
        base = key[:m.start()]
        if base and table.get(base) is not None:
            return table[base], base, "version"
    return None, None, None


def flow_factor(entry, z_now):
    """The flow factor of a lidar_flow entry. A dict is the measured factor f
    corrected for the first-layer gap changed since (dfdh per mm, z = the
    offset when it was measured, z_now the one now): f + dfdh * (z - z_now),
    kept within 0.8..1.2. A plain number is returned as is."""
    if isinstance(entry, dict):
        f = float(entry["f"])
        dfdh = float(entry.get("dfdh") or 0.0)
        z = float(entry.get("z") or 0.0)
        return min(max(f + dfdh * (z - float(z_now)), FLOW_MIN), FLOW_MAX)
    return float(entry)


def _num(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


class FilamentStore:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.cur_key = None
        self.cur_pa = None
        self.cur_pa_source = None
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command(
            "FILAMENT_APPLY", self.cmd_FILAMENT_APPLY,
            desc="Apply the saved flow, Z offset and PA of the filament: "
                 "NAME= TYPE= [CLEAR=1]")
        gcode.register_command(
            "FILAMENT_STATUS", self.cmd_FILAMENT_STATUS,
            desc="Saved values per filament, or what START_PRINT would use "
                 "for NAME=")
        gcode.register_command(
            "FILAMENT_ALIAS", self.cmd_FILAMENT_ALIAS,
            desc="Use the saved values of another filament: NAME= TO= "
                 "| NAME= REMOVE=1")

    # data ------------------------------------------------------------------
    def _vars(self):
        sv = self.printer.lookup_object("save_variables", None)
        v = getattr(sv, "allVariables", None)
        return v if isinstance(v, dict) else {}

    def key(self, name, ftype=""):
        return filament_key(name, ftype)

    def lookup(self, dataset, key, plate=None):
        """(value, source key, how) of a data set for key; fl_bias needs the
        plate. (None, None, None) when nothing is saved."""
        if dataset not in DATASETS:
            raise ValueError("unknown data set %r" % (dataset,))
        v = self._vars()
        table = v.get(dataset)
        if dataset == "fl_bias":
            if not plate or not isinstance(table, dict):
                return None, None, None
            table = table.get(plate)
        return resolve(table, key, v.get("filament_alias"))

    # helpers ---------------------------------------------------------------
    def _print_state(self):
        try:
            ps = self.printer.lookup_object("print_stats", None)
            st = ps.get_status(self.reactor.monotonic()) if ps else {}
            return st.get("state"), st.get("filename")
        except Exception:
            logging.exception("filament_store: no print state")
            return None, None

    def _learn_on(self):
        try:
            pin = self.printer.lookup_object("output_pin First_Layer_Learn",
                                             None)
            if pin is None:
                # mainline Klipper without virtual pins: the saved switch
                return _num(self._vars().get("sw_first_layer_learn"),
                            0.0) > 0
            return _num(pin.get_status(self.reactor.monotonic())["value"],
                        0.0) > 0
        except Exception:
            logging.exception("filament_store: no First_Layer_Learn")
            return False

    @staticmethod
    def _from(key, src, how):
        if how in ("alias", "version"):
            return " from %s (alias of %s)" % (src, key)
        return ""

    def _plan(self, key, in_test):
        """What START_PRINT applies for key: dict with the G-code lines
        (script), the console lines (say) and the values."""
        script, say = [], []
        # first-layer Z offset (also the z the flow entry is corrected to)
        zv, zsrc, zhow = self.lookup("fl_zoffset", key)
        z_saved = _num(zv)
        if zv is not None and z_saved is None:
            say.append("First layer: saved Z offset for %s is unusable (%r)"
                       % (key, zv))
        # flow
        fv, fsrc, fhow = self.lookup("lidar_flow", key)
        flow = None
        if in_test:
            script.append("M221 S100.0")
            say.append("Flow: calibration print, M221 S100.0")
            flow = 1.0
        else:
            f = None
            if fv is not None:
                try:
                    f = flow_factor(fv, z_saved or 0.0)
                except (TypeError, ValueError, KeyError):
                    f = None
                if f is not None and not f > 0:
                    f = None
            if f is None:
                script.append("M221 S100.0")
                if fv is None:
                    say.append("Flow: nothing saved for %s: M221 S100.0"
                               % (key,))
                else:
                    say.append("Flow: the saved value for %s is unusable "
                               "(%r): M221 S100.0" % (key, fv))
                flow = 1.0
            else:
                s = 100.0 / f
                script.append("M221 S%.1f" % s)
                flow = round(s / 100.0, 3)
                if isinstance(fv, dict):
                    detail = " (measured %.3f, first-layer correction %+.3f)" \
                        % (float(fv["f"]), f - float(fv["f"]))
                else:
                    detail = ""
                say.append("Flow %.3f for %s%s%s: M221 S%.1f" % (
                    f, key, self._from(key, fsrc, fhow), detail, s))
        # Z offset
        if self._learn_on():
            z = z_saved if z_saved is not None else 0.0
            if zv is None:
                say.append("First layer: nothing saved for %s (Z offset "
                           "0.000)" % (key,))
            else:
                say.append("First layer: Z offset %+.3f for %s%s" % (
                    z, key, self._from(key, zsrc, zhow)))
        else:
            z = 0.0
            say.append("First layer: Z offset 0.000 (First_Layer_Learn is "
                       "off)")
        script.append("SET_GCODE_OFFSET Z=%.3f" % z)
        # pressure advance
        pa, pa_src = None, None
        if not in_test:
            pv, psrc, phow = self.lookup("filament_pa", key)
            pa = _num(pv)
            if pa is not None:
                pa_src = psrc
                script.append("SET_PRESSURE_ADVANCE ADVANCE=%.4f FORCE=1"
                              % pa)
                say.append("Pressure advance %.4f for %s%s" % (
                    pa, key, self._from(key, psrc, phow)))
            elif pv is not None:
                say.append("Pressure advance: the saved value for %s is "
                           "unusable (%r)" % (key, pv))
            else:
                say.append("Pressure advance: nothing saved for %s (the "
                           "file's value is used)" % (key,))
        return {"script": script, "say": say, "flow": flow, "z": z,
                "pa": pa, "pa_src": pa_src}

    def _run(self, gcmd, script):
        try:
            self.printer.lookup_object("gcode").run_script_from_command(script)
        except Exception as e:
            logging.exception("filament_store: %s failed", script)
            gcmd.respond_info("Filament: %s failed: %s" % (script, e))

    # commands --------------------------------------------------------------
    def cmd_FILAMENT_APPLY(self, gcmd):
        if gcmd.get_int("CLEAR", 0):
            self.cur_key = self.cur_pa = self.cur_pa_source = None
            return
        name = gcmd.get("NAME", "")
        ftype = gcmd.get("TYPE", "")
        key = filament_key(name, ftype)
        state, filename = self._print_state()
        in_test = state in ("printing", "paused") and filename == TEST_FILE
        try:
            plan = self._plan(key, in_test)
        except Exception as e:
            logging.exception("filament_store: plan failed")
            gcmd.respond_info("Filament: could not read the saved values for "
                              "%s (%s): M221 S100.0, no offset" % (key, e))
            plan = {"script": ["M221 S100.0", "SET_GCODE_OFFSET Z=0.000"],
                    "say": [], "flow": 1.0, "z": 0.0, "pa": None,
                    "pa_src": None}
        self.cur_key = key
        self.cur_pa = plan["pa"]
        self.cur_pa_source = plan["pa_src"]
        for line in plan["say"]:
            gcmd.respond_info(line)
        for s in plan["script"]:
            self._run(gcmd, s)
        # the LiDAR calibrations' default filament
        if name and self._vars().get("last_filament_name") != key:
            self._run(gcmd, "SAVE_VARIABLE VARIABLE=last_filament_name "
                            "VALUE=\"%s\"" % (repr(key),))
        rep = self.printer.lookup_object("start_report", None)
        if rep is not None:
            try:
                rep.step("filament", flow=plan["flow"], pa=plan["pa"],
                         pa_src=plan["pa_src"], z_offset=plan["z"])
            except Exception:
                logging.exception("filament_store: start report failed")

    def cmd_FILAMENT_STATUS(self, gcmd):
        name = gcmd.get("NAME", "")
        v = self._vars()
        plate = v.get("lidar_plate")
        if name:
            self._status_one(gcmd, filament_key(name), plate)
            return
        keys = set()
        for ds in ("lidar_flow", "fl_zoffset", "fl_line_ramp", "filament_pa"):
            if isinstance(v.get(ds), dict):
                keys.update(v[ds])
        bias = v.get("fl_bias") if isinstance(v.get("fl_bias"), dict) else {}
        for tbl in bias.values():
            if isinstance(tbl, dict):
                keys.update(tbl)
        aliases = v.get("filament_alias")
        aliases = aliases if isinstance(aliases, dict) else {}
        if not keys and not aliases:
            gcmd.respond_info("Filament card: nothing saved yet")
            return
        for k in sorted(keys):
            gcmd.respond_info("%s: %s" % (k, "; ".join(self._saved_bits(v, k))))
        for a in sorted(aliases):
            gcmd.respond_info("alias %s -> %s" % (a, aliases[a]))
        if plate:
            gcmd.respond_info("plate: %s" % (plate,))
        if self.cur_key:
            gcmd.respond_info("this print: %s, PA %s" % (
                self.cur_key, "%.4f from %s" % (self.cur_pa, self.cur_pa_source)
                if self.cur_pa is not None else "none"))

    @staticmethod
    def _tbl(v, name):
        t = v.get(name)
        return t if isinstance(t, dict) else {}

    def _saved_bits(self, v, k):
        bits = []
        e = self._tbl(v, "lidar_flow").get(k)
        if e is not None:
            f = e.get("f") if isinstance(e, dict) else e
            bits.append("flow %.3f" % _num(f, float("nan")))
        z = self._tbl(v, "fl_zoffset").get(k)
        if z is not None:
            bits.append("Z offset %+.3f" % _num(z, float("nan")))
        r = self._tbl(v, "fl_line_ramp").get(k)
        if r:
            bits.append("line ramp %s" % (r,))
        pa = self._tbl(v, "filament_pa").get(k)
        if pa is not None:
            bits.append("PA %.4f" % _num(pa, float("nan")))
        bias = self._tbl(v, "fl_bias")
        for plate in sorted(bias):
            b = bias[plate].get(k) if isinstance(bias[plate], dict) else None
            if b is not None:
                bits.append("bias %s %+.3f" % (plate, _num(b, float("nan"))))
        return bits or ["(no values)"]

    def _status_one(self, gcmd, key, plate):
        gcmd.respond_info("Filament %s: START_PRINT would use" % (key,))
        plan = self._plan(key, False)
        for line in plan["say"]:
            gcmd.respond_info("  " + line)
        rv, rsrc, rhow = self.lookup("fl_line_ramp", key)
        if rv:
            gcmd.respond_info("  Line ramp %s%s" % (
                rv, self._from(key, rsrc, rhow)))
        if plate:
            bv, bsrc, bhow = self.lookup("fl_bias", key, plate=plate)
            if bv is not None:
                gcmd.respond_info("  LiDAR bias %+.3f on %s%s" % (
                    _num(bv, float("nan")), plate,
                    self._from(key, bsrc, bhow)))
            else:
                gcmd.respond_info("  LiDAR bias: nothing saved for %s on %s"
                                  % (key, plate))

    def cmd_FILAMENT_ALIAS(self, gcmd):
        name = gcmd.get("NAME", "")
        if not name:
            raise gcmd.error("FILAMENT_ALIAS needs NAME=")
        key = filament_key(name)
        aliases = self._vars().get("filament_alias")
        aliases = dict(aliases) if isinstance(aliases, dict) else {}
        if gcmd.get_int("REMOVE", 0):
            if key not in aliases:
                gcmd.respond_info("Filament: %s has no alias" % (key,))
                return
            del aliases[key]
            msg = "Filament: alias of %s removed" % (key,)
        else:
            to = gcmd.get("TO", "")
            if not to:
                raise gcmd.error("FILAMENT_ALIAS needs TO= or REMOVE=1")
            target = filament_key(to)
            if target == key:
                raise gcmd.error("FILAMENT_ALIAS: %s cannot be an alias of "
                                 "itself" % (key,))
            aliases[key] = target
            msg = "Filament: %s uses the saved values of %s" % (key, target)
        self.printer.lookup_object("gcode").run_script_from_command(
            'SAVE_VARIABLE VARIABLE=filament_alias VALUE="%s"'
            % (repr(aliases).replace(" ", ""),))
        gcmd.respond_info(msg)

    # status ----------------------------------------------------------------
    def get_status(self, eventtime):
        return {"key": self.cur_key, "pa": self.cur_pa,
                "pa_source": self.cur_pa_source}


def load_config(config):
    return FilamentStore(config)
