# Filament card: per-filament saved values by name and nozzle (FreeTheBeam)
#
# Calibrations and the first-layer check save values per filament and nozzle
# (variables in variables.cfg). The key is the slicer's FILAMENT_NAME with
# spaces as "_" and quotes removed (else the type, else "unknown"), then "|"
# and the nozzle diameter as %.1f: "PLA_Matte|0.4". Keys saved before the
# nozzle was part of the key (FreeTheBeam 0.6.0) have no "|<nozzle>" and
# count as the 0.4 nozzle ("old keys").
#
#   lidar_flow    {key: flow factor, or {"f", "dfdh", "z", "t"}}
#   fl_zoffset    {key: learned first-layer Z offset (mm)}
#   fl_line_ramp  {key: [last fitted laser-line ramps (um/mm)]}
#   fl_bias       {plate: {key: LiDAR bias (mm)}}
#   filament_pa   {key: pressure advance}
#   filament_alias {name: name of another filament} (no nozzle: an alias
#                 holds for every nozzle)
#
# A value for "<name>|<nozzle>" is looked up by the exact key, then through
# filament_alias[name] (one level), then by the name with a trailing
# "_v<digits>" removed ("PLA Matte v2" finds what was saved for "PLA Matte"),
# each with the same nozzle; on the 0.4 nozzle the same three on the old keys
# follow. The first hit wins and the source is reported. Writes always go to
# the full key of the current filament (the callers do that; this plugin only
# writes the alias table, last_filament_name and the export).
# The nozzle is the one FILAMENT_APPLY was given for this print (NOZZLE=),
# else the saved variable nozzle_diameter, else 0.4.
#
# Saved values are kept within limits when applied: flow factor 0.8..1.2, Z
# offset +-0.15 mm; a value that was clamped says "(clamped from <v>)".
#
#   [filament_store]
#   #export_path:   # FILAMENT_STORE_EXPORT's file; default
#                   # filament_store_export.json next to printer.cfg
#
#   FILAMENT_APPLY NAME=<slicer's name> [TYPE=<type>] [NOZZLE=<mm>] [CLEAR=1]
#       START_PRINT's filament step: M221 (100 / flow factor; always set,
#       Klipper keeps M221 across prints; S100 in the calibration print
#       lidar_pa_flow_test.gcode), SET_GCODE_OFFSET Z (the learned offset when
#       First_Layer_Learn is on, else 0), SET_PRESSURE_ADVANCE ... FORCE=1 when
#       a PA is saved, last_filament_name (the full key). One console line per
#       value, and a "filament" step in an optional start_report plugin (not
#       part of FreeTheBeam; with failed=[...] when a G-code line failed; that
#       is also answered with "!!"). An empty NOZZLE uses the saved nozzle (or
#       0.4); one that is not a number in 0.1..2.0 is answered with "!!" and
#       replaced the same way. FORCE=1 is for a SET_PRESSURE_ADVANCE wrapper
#       that keeps the saved PA against the file's (plain Klipper ignores it).
#       CLEAR=1 forgets this print's key, nozzle and PA (no G-code). Without
#       such a wrapper a PA the slicer sends after START_PRINT wins: switch PA
#       off in the slicer for filaments with a saved one.
#   FILAMENT_STATUS [NAME=<name>] [NOZZLE=<mm>]
#       every key with its saved values ("name (nozzle)", old keys as
#       "name (0.4, old key)") and the aliases, only one nozzle's with NOZZLE=,
#       or what START_PRINT would use for one filament and from where.
#   FILAMENT_ALIAS NAME=<name> TO=<name> | NAME=<name> REMOVE=1
#   FILAMENT_STORE_EXPORT
#       writes pa, flow and z_offset per "<name>|<nozzle>" as JSON
#       (export_payload) to export_path, e.g. for a script that writes slicer
#       filament presets.
#
# Python API: filament_key(), split_key(), nozzle_text(), resolve(),
# flow_factor(), export_payload(); FilamentStore.key(name, ftype="") (the full
# key with "|<nozzle>"), .lookup(dataset, key, plate=None) -> (value, source
# key, how) with how "exact" | "alias" | "version" | "legacy" (or (None, None,
# None)).
# Status: printer["filament_store"]: key (full key), nozzle, pa, pa_source of
# the running print.
#
# Copy or symlink into klippy/plugins next to lidar.py (lidar.py works
# without it: then exact keys, and old keys on the 0.4 nozzle, only). The
# switch First_Layer_Learn is the output pin of that name, else the saved
# variable sw_first_layer_learn.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import math
import os
import re
import time

TEST_FILE = "lidar_pa_flow_test.gcode"
FLOW_MIN, FLOW_MAX = 0.8, 1.2
FL_Z_MAX = 0.15          # mm, the learned first-layer Z offset is kept within
NOZZLE_SEP = "|"
NOZZLE_DEFAULT = 0.4     # old keys without "|<nozzle>" are this nozzle's
NOZZLE_MIN, NOZZLE_MAX = 0.1, 2.0
EXPORT_NAME = "filament_store_export.json"
_VERSION = re.compile(r"_v\d+$")
DATASETS = ("lidar_flow", "fl_zoffset", "fl_line_ramp", "fl_bias",
            "filament_pa")
EXPORT_SETS = ("filament_pa", "lidar_flow", "fl_zoffset")


def filament_key(name, ftype=""):
    """The name part of a filament's key: its name with spaces as "_" and
    quotes removed, else its type, else "unknown" (no nozzle)."""
    k = str(name or "").replace(" ", "_").replace('"', "").replace("'", "")
    if k:
        return k
    k = str(ftype or "").replace(" ", "_").replace('"', "").replace("'", "")
    return k or "unknown"


def nozzle_text(d):
    """The nozzle part of a key: 0.4 -> "0.4"."""
    return "%.1f" % float(d)


def split_key(key):
    """(name, nozzle) of a key: split at the last "|" when the text after it
    is a finite number; (key, None) for an old key without a nozzle."""
    key = str(key)
    base, sep, tail = key.rpartition(NOZZLE_SEP)
    if sep and base:
        try:
            n = float(tail)
        except ValueError:
            n = None
        if n is not None and math.isfinite(n):
            return base, n
    return key, None


def _is_default_nozzle(n):
    return nozzle_text(n) == nozzle_text(NOZZLE_DEFAULT)


def resolve(table, key, aliases):
    """(value, source key, how) for key ("<name>|<nozzle>"; a key without a
    nozzle is the 0.4 nozzle's) in table: the exact key, then through one
    alias of the name, then the name without a trailing _v<digits>, each with
    the same nozzle; on the 0.4 nozzle the same three on the old keys (how
    "legacy"). (None, None, None) if none."""
    if not isinstance(table, dict):
        return None, None, None
    if not isinstance(aliases, dict):
        aliases = {}
    base, n = split_key(key)
    if n is None:
        n = NOZZLE_DEFAULT
    suffix = NOZZLE_SEP + nozzle_text(n)
    names = [(base, "exact")]
    target = aliases.get(base)
    if target is not None:
        names.append((split_key(target)[0], "alias"))
    m = _VERSION.search(base)
    if m and base[:m.start()]:
        names.append((base[:m.start()], "version"))
    if table.get(key) is not None and split_key(key)[1] is not None:
        return table[key], key, "exact"
    for name, how in names:
        k = name + suffix
        if table.get(k) is not None:
            return table[k], k, how
    if _is_default_nozzle(n):
        for name, how in names:
            if split_key(name)[1] is None and table.get(name) is not None:
                return table[name], name, "legacy"
    return None, None, None


def _flow_raw(entry, z_now):
    """The flow factor of a lidar_flow entry before clamping. A dict is the
    measured factor f corrected for the first-layer gap changed since (dfdh
    per mm, z = the offset when it was measured, z_now the one now):
    f + dfdh * (z - z_now). A plain number is taken as is."""
    if isinstance(entry, dict):
        f = float(entry["f"])
        dfdh = float(entry.get("dfdh") or 0.0)
        z = float(entry.get("z") or 0.0)
        return f + dfdh * (z - float(z_now))
    return float(entry)


def _clamp(v, lo, hi):
    return min(max(v, lo), hi)


def flow_factor(entry, z_now):
    """The flow factor of a lidar_flow entry (see _flow_raw), kept within
    0.8..1.2."""
    return _clamp(_flow_raw(entry, z_now), FLOW_MIN, FLOW_MAX)


def _num(v, default=None):
    """v as a finite float, else default."""
    try:
        f = float(v)
    except (TypeError, ValueError, OverflowError):
        return default
    return f if math.isfinite(f) else default


def _export_flow(v, z_now):
    try:
        raw = _flow_raw(v, z_now)
    except (TypeError, ValueError, KeyError, OverflowError):
        return None
    if not math.isfinite(raw) or raw <= 0:
        return None
    return _clamp(raw, FLOW_MIN, FLOW_MAX)


def export_payload(variables, now=None):
    """The export of the saved values (pure): {"version": 1, "exported":
    "<ISO date>", "filaments": {"<name>|<nozzle>": {"pa", "flow",
    "z_offset"}}}, each a float or None. Keys are those of filament_pa,
    lidar_flow and fl_zoffset; an old key is "<key>|0.4", and
    when the same filament also has the new key, that one's value wins.
    flow and z_offset are clamped as FILAMENT_APPLY applies them (the flow
    corrected to the filament's own Z offset)."""
    if not isinstance(variables, dict):
        variables = {}
    # tables[dataset][full key] = value; new keys first, old keys only fill in
    tables = {}
    for ds in EXPORT_SETS:
        t = variables.get(ds)
        out = {}
        if isinstance(t, dict):
            for legacy in (False, True):
                for k, v in t.items():
                    base, n = split_key(k)
                    if (n is None) != legacy or v is None:
                        continue
                    full = base + NOZZLE_SEP + nozzle_text(
                        NOZZLE_DEFAULT if n is None else n)
                    out.setdefault(full, v)
        tables[ds] = out
    filaments = {}
    keys = set()
    for t in tables.values():
        keys.update(t)
    for k in sorted(keys):
        z = _num(tables["fl_zoffset"].get(k))
        if z is not None:
            z = _clamp(z, -FL_Z_MAX, FL_Z_MAX)
        flow = None
        if k in tables["lidar_flow"]:
            flow = _export_flow(tables["lidar_flow"][k], z or 0.0)
        filaments[k] = {
            "pa": _num(tables["filament_pa"].get(k)),
            "flow": flow,
            "z_offset": z,
        }
    stamp = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(
        time.time() if now is None else now))
    return {"version": 1, "exported": stamp, "filaments": filaments}


def _default_export_path(printer):
    """filament_store_export.json next to Klipper's printer.cfg."""
    try:
        cfg = printer.get_start_args().get("config_file")
    except Exception:
        cfg = None
    d = os.path.dirname(os.path.abspath(os.path.expanduser(cfg))) if cfg \
        else os.path.expanduser("~/printer_data/config")
    return os.path.join(d, EXPORT_NAME)


class FilamentStore:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.cur_key = None
        self.cur_nozzle = None
        self.cur_pa = None
        self.cur_pa_source = None
        self.export_path = config.get("export_path", None) or \
            _default_export_path(self.printer)
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command(
            "FILAMENT_APPLY", self.cmd_FILAMENT_APPLY,
            desc="Apply the saved flow, Z offset and PA of the filament: "
                 "NAME= TYPE= NOZZLE= [CLEAR=1]")
        gcode.register_command(
            "FILAMENT_STATUS", self.cmd_FILAMENT_STATUS,
            desc="Saved values per filament and nozzle, or what START_PRINT "
                 "would use for NAME= [NOZZLE=]")
        gcode.register_command(
            "FILAMENT_ALIAS", self.cmd_FILAMENT_ALIAS,
            desc="Use the saved values of another filament: NAME= TO= "
                 "| NAME= REMOVE=1")
        gcode.register_command(
            "FILAMENT_STORE_EXPORT", self.cmd_FILAMENT_STORE_EXPORT,
            desc="Write the saved PA, flow and Z offset per filament and "
                 "nozzle to filament_store_export.json")

    # data ------------------------------------------------------------------
    def _vars(self):
        sv = self.printer.lookup_object("save_variables", None)
        v = getattr(sv, "allVariables", None)
        return v if isinstance(v, dict) else {}

    def _saved_nozzle(self):
        """The saved nozzle_diameter, or None when missing or unusable."""
        n = _num(self._vars().get("nozzle_diameter"))
        if n is None or not NOZZLE_MIN <= n <= NOZZLE_MAX:
            return None
        return n

    def _nozzle(self):
        """This print's nozzle (FILAMENT_APPLY), else the saved one, else
        0.4."""
        if self.cur_nozzle is not None:
            return self.cur_nozzle
        n = self._saved_nozzle()
        return NOZZLE_DEFAULT if n is None else n

    def key(self, name, ftype=""):
        """The full key "<name>|<nozzle>"; a key that already carries a
        nozzle is returned unchanged."""
        k = filament_key(name, ftype)
        if split_key(k)[1] is not None:
            return k
        return k + NOZZLE_SEP + nozzle_text(self._nozzle())

    def _parse_nozzle(self, gcmd, text):
        """NOZZLE= of a command: empty -> the saved nozzle (or 0.4); not a
        number in 0.1..2.0 -> the same, answered with "!!"."""
        fallback = self._saved_nozzle()
        if fallback is None:
            fallback = NOZZLE_DEFAULT
        text = str(text or "").strip()
        if not text:
            return fallback
        n = _num(text)
        if n is None or not NOZZLE_MIN <= n <= NOZZLE_MAX:
            gcmd.respond_raw("!! Filament: NOZZLE=%s not understood, using %s"
                             % (text, nozzle_text(fallback)))
            return fallback
        return n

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
        if how == "legacy":
            return " from %s (old key, 0.4 nozzle)" % (src,)
        return ""

    def _plan(self, key, in_test):
        """What START_PRINT applies for key: dict with the G-code lines
        (script), the console lines (say) and the values."""
        script, say = [], []
        # first-layer Z offset (also the z the flow entry is corrected to)
        zv, zsrc, zhow = self.lookup("fl_zoffset", key)
        z_raw = _num(zv)
        if zv is not None and z_raw is None:
            say.append("First layer: saved Z offset for %s is unusable (%r)"
                       % (key, zv))
        z_saved = z_clamped = None
        if z_raw is not None:
            z_saved = _clamp(z_raw, -FL_Z_MAX, FL_Z_MAX)
            if z_saved != z_raw:
                z_clamped = " (clamped from %+.3f)" % z_raw
        # flow
        fv, fsrc, fhow = self.lookup("lidar_flow", key)
        flow = None
        if in_test:
            script.append("M221 S100.0")
            say.append("Flow: calibration print, M221 S100.0")
            flow = 1.0
        else:
            f = f_clamped = None
            if fv is not None:
                try:
                    raw = _flow_raw(fv, z_saved or 0.0)
                except (TypeError, ValueError, KeyError, OverflowError):
                    raw = None
                if raw is not None and math.isfinite(raw) and raw > 0:
                    f = _clamp(raw, FLOW_MIN, FLOW_MAX)
                    if f != raw:
                        f_clamped = " (clamped from %.3f)" % raw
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
                say.append("Flow %.3f%s for %s%s%s: M221 S%.1f" % (
                    f, f_clamped or "", key, self._from(key, fsrc, fhow),
                    detail, s))
        # Z offset
        if self._learn_on():
            z = z_saved if z_saved is not None else 0.0
            if zv is None:
                say.append("First layer: nothing saved for %s (Z offset "
                           "0.000)" % (key,))
            else:
                say.append("First layer: Z offset %+.3f%s for %s%s" % (
                    z, z_clamped or "", key, self._from(key, zsrc, zhow)))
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
        """Run one G-code line; False (answered with "!!") when it failed."""
        try:
            self.printer.lookup_object("gcode").run_script_from_command(script)
            return True
        except Exception as e:
            logging.exception("filament_store: %s failed", script)
            gcmd.respond_raw("!! Filament: %s failed: %s" % (script, e))
            return False

    # commands --------------------------------------------------------------
    def cmd_FILAMENT_APPLY(self, gcmd):
        if gcmd.get_int("CLEAR", 0):
            self.cur_key = self.cur_pa = self.cur_pa_source = None
            self.cur_nozzle = None
            return
        name = gcmd.get("NAME", "")
        ftype = gcmd.get("TYPE", "")
        self.cur_nozzle = self._parse_nozzle(gcmd, gcmd.get("NOZZLE", ""))
        key = self.key(name, ftype)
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
        failed = [s for s in plan["script"] if not self._run(gcmd, s)]
        # the LiDAR calibrations' default filament
        if name and self._vars().get("last_filament_name") != key:
            s = ("SAVE_VARIABLE VARIABLE=last_filament_name VALUE=\"%s\""
                 % (repr(key),))
            if not self._run(gcmd, s):
                failed.append(s)
        rep = self.printer.lookup_object("start_report", None)
        if rep is not None:
            extra = {"failed": failed} if failed else {}
            try:
                rep.step("filament", flow=plan["flow"], pa=plan["pa"],
                         pa_src=plan["pa_src"], z_offset=plan["z"], **extra)
            except Exception:
                logging.exception("filament_store: start report failed")

    def cmd_FILAMENT_STATUS(self, gcmd):
        name = gcmd.get("NAME", "")
        only = gcmd.get("NOZZLE", "")
        v = self._vars()
        plate = v.get("lidar_plate")
        if name:
            nozzle = self._parse_nozzle(gcmd, only) if only else \
                self._nozzle()
            key = filament_key(name)
            if split_key(key)[1] is None:
                key += NOZZLE_SEP + nozzle_text(nozzle)
            self._status_one(gcmd, key, plate)
            return
        if only:
            only = nozzle_text(self._parse_nozzle(gcmd, only))
        keys = set()
        for ds in ("lidar_flow", "fl_zoffset", "fl_line_ramp",
                   "filament_pa"):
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
        shown = 0
        for k in sorted(keys, key=self._key_order):
            if only and self._key_nozzle(k) != only:
                continue
            shown += 1
            gcmd.respond_info("%s: %s" % (self._key_label(k),
                                          "; ".join(self._saved_bits(v, k))))
        if only and not shown:
            gcmd.respond_info("Filament card: nothing saved for the %s nozzle"
                              % (only,))
        for a in sorted(aliases):
            gcmd.respond_info("alias %s -> %s" % (a, aliases[a]))
        if plate:
            gcmd.respond_info("plate: %s" % (plate,))
        if self.cur_key:
            gcmd.respond_info("this print: %s, PA %s" % (
                self._key_label(self.cur_key),
                "%.4f from %s" % (self.cur_pa, self.cur_pa_source)
                if self.cur_pa is not None else "none"))

    @staticmethod
    def _key_nozzle(k):
        n = split_key(k)[1]
        return nozzle_text(NOZZLE_DEFAULT if n is None else n)

    @staticmethod
    def _key_order(k):
        base, n = split_key(k)
        return (base, NOZZLE_DEFAULT if n is None else n, n is None)

    @staticmethod
    def _key_label(k):
        """"name (nozzle)", an old key "name (0.4, old key)"."""
        base, n = split_key(k)
        if n is None:
            return "%s (%s, old key)" % (base, nozzle_text(NOZZLE_DEFAULT))
        return "%s (%s)" % (base, nozzle_text(n))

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
        gcmd.respond_info("Filament %s: START_PRINT would use"
                          % (self._key_label(key),))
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
        # aliases are names without a nozzle: they hold for every nozzle
        key = split_key(filament_key(name))[0]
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
            target = split_key(filament_key(to))[0]
            if target == key:
                raise gcmd.error("FILAMENT_ALIAS: %s cannot be an alias of "
                                 "itself" % (key,))
            aliases[key] = target
            msg = "Filament: %s uses the saved values of %s" % (key, target)
        self.printer.lookup_object("gcode").run_script_from_command(
            'SAVE_VARIABLE VARIABLE=filament_alias VALUE="%s"'
            % (repr(aliases).replace(" ", ""),))
        gcmd.respond_info(msg)

    def cmd_FILAMENT_STORE_EXPORT(self, gcmd):
        path = self.export_path
        tmp = path + ".tmp"
        try:
            payload = export_payload(self._vars())
            text = json.dumps(payload, sort_keys=True, indent=1)
            with open(tmp, "w") as f:
                f.write(text + "\n")
            os.replace(tmp, path)
        except Exception as e:
            logging.exception("filament_store: export failed")
            try:
                if os.path.exists(tmp):
                    os.remove(tmp)
            except OSError:
                pass
            raise gcmd.error("FILAMENT_STORE_EXPORT: could not write %s: %s"
                             % (path, e))
        gcmd.respond_info("Filament card: %d filament/nozzle entries written "
                          "to %s" % (len(payload["filaments"]), path))

    # status ----------------------------------------------------------------
    def get_status(self, eventtime):
        return {"key": self.cur_key, "nozzle": self._nozzle(),
                "pa": self.cur_pa, "pa_source": self.cur_pa_source}


def load_config(config):
    return FilamentStore(config)
