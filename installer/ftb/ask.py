"""The installer's questions. Every one has a default from what detect.py
found; --yes takes the defaults, --answers FILE (JSON) gives answers by key
(the keys are the ones collect() returns; install.json keeps them for
`upgrade`). A given answer always wins: a preset, the user's own [lidar] and
the config only give defaults, also for the values that are not asked
(quiet: the stock K1 Max mount, the calibration lines)."""
import ipaddress
import os
import re

from . import detect, presets


class AskError(Exception):
    pass


TRUE = ("y", "yes", "true", "1", "on")
FALSE = ("n", "no", "false", "0", "off")


def _fmt(v, kind):
    if v is None:
        return "none"
    if kind == "bool":
        return "Y/n" if v else "y/N"
    if kind in ("pair", "floats"):
        return ",".join("%g" % (x,) for x in v)
    if isinstance(v, float):
        return "%g" % (v,)
    return str(v)


def parse(raw, kind, choices=None, allow_none=False):
    """raw (a typed value from JSON, or text) as kind; ValueError if not."""
    if allow_none and (raw is None or str(raw).strip().lower() == "none"):
        return None
    if kind == "str":
        v = str(raw).strip()
        if not v:
            raise ValueError("empty")
        return v
    if kind in ("float", "int"):
        try:
            return float(raw) if kind == "float" else int(raw)
        except (TypeError, ValueError):
            raise ValueError("not a number: %r" % (raw,))
    if kind == "bool":
        if isinstance(raw, bool):
            return raw
        s = str(raw).strip().lower()
        if s in TRUE:
            return True
        if s in FALSE:
            return False
        raise ValueError("yes or no, not %r" % (raw,))
    if kind == "choice":
        s = str(raw).strip()
        if s not in choices:
            raise ValueError("one of %s, not %r" % (", ".join(choices), s))
        return s
    if kind in ("pair", "floats"):
        if isinstance(raw, (list, tuple)):
            parts = list(raw)
        else:
            parts = str(raw).replace(",", " ").split()
        try:
            v = tuple(float(x) for x in parts)
        except (TypeError, ValueError):
            v = ()
        if kind == "pair" and len(v) != 2:
            raise ValueError("two numbers, X,Y: not %r" % (raw,))
        if not v:
            raise ValueError("numbers, e.g. 100,200: not %r" % (raw,))
        return v
    raise ValueError("unknown kind %s" % (kind,))


class Asker:
    """answers: given answers (they win); defaults: answers that replace
    the defaults collect() passes (install.json's, on a second install), so
    Enter keeps them; one the question can't take any more is ignored, and
    so is defaults that isn't a dict."""

    def __init__(self, answers=None, interactive=True, inp=input, out=print,
                 defaults=None):
        self.given = dict(answers or {})
        self.interactive = interactive
        self.inp, self.out = inp, out
        self.defaults = dict(defaults) if isinstance(defaults, dict) else {}
        self.answers = {}

    def say(self, text=""):
        self.out(text)

    def ask(self, key, text, default, kind="str", choices=None, help=None,
            check=None, allow_none=False, quiet=False, found=False):
        """The answer for key: the given one, else (not interactive, or
        quiet: a value the installer knows and doesn't ask for) the
        default, else what the user types. found: the default was found on
        this machine; a saved default doesn't replace it."""
        def accept(v):
            err = check(v) if check is not None else None
            if err:
                raise ValueError(err)
            return v
        if found and default is not None:
            pass
        elif key in self.defaults and (self.defaults[key] is not None or
                                       allow_none):
            try:
                default = accept(parse(self.defaults[key], kind, choices,
                                       allow_none))
            except ValueError:
                pass    # (a saved answer this question can't take)
        if key in self.given:
            try:
                v = accept(parse(self.given[key], kind, choices, allow_none))
            except ValueError as e:
                raise AskError("%s: %s" % (key, e))
        elif not self.interactive or quiet:
            if default is None and not allow_none:
                raise AskError("%s: no default; give it in the answers file"
                               " (%s)" % (key, text))
            try:
                v = accept(default)
            except ValueError as e:
                raise AskError("%s: %s" % (key, e))
        else:
            if help:
                self.out("")
                for ln in help.splitlines():
                    self.out("  " + ln)
            if choices:
                self.out("  (%s)" % (", ".join(choices),))
            while True:
                raw = self.inp("? %s [%s]: " % (text, _fmt(default, kind)))
                raw = raw.strip()
                try:
                    if not raw:
                        if default is None and not allow_none:
                            raise ValueError("an answer is needed")
                        v = accept(default)
                    else:
                        v = accept(parse(raw, kind, choices, allow_none))
                    break
                except ValueError as e:
                    self.out("  %s" % (e,))
        self.answers[key] = v
        return v


def is_ip(v):
    """v is an IPv4 address, written out (192.168.1.40). Not a host name:
    the helper service and the K1's bridge let in a peer by its address,
    which a name never equals; not IPv6: both listen on IPv4 only. They
    compare it as text, so it must be written as the peer's is (no leading
    zeros: Python before 3.8.12 takes them)."""
    if not isinstance(v, str):
        return False
    try:
        return str(ipaddress.IPv4Address(v)) == v
    except ValueError:
        return False


IP_TEXT = ("the IP address, e.g. 192.168.1.40 (a host name never connects:"
           " the other end lets in only that address)")


def _check_ip(v):
    return None if is_ip(v) else IP_TEXT


def _helpers(target):
    return ("local", "remote", "none") if target == "k1" else \
        ("same_host", "none")


def _rel(env, path):
    try:
        return os.path.relpath(path, env.path(env.config_dir))
    except ValueError:
        return path


SERIAL = "driver_serial"
SERIAL_TEXT = ("The LiDAR module's USB serial (plug it in, or: udevadm info"
               " -a /dev/ttyACM0 | grep serial)")


def _check_serial(v):
    return None if re.match(r"^[A-Za-z0-9_.\-]+$", v) else \
        "letters and digits only"


def _driver_serial(env, asker):
    """host: the module's USB serial. The one module plugged in wins over a
    saved serial, a given one over both. A given or saved serial that none
    of the modules plugged in has (a stale udev rule): asked for among
    them, or AskError when not interactive."""
    found = list(env.usb)
    sn = found[0] if len(found) == 1 else None
    saved = asker.defaults.get(SERIAL)
    if SERIAL in asker.given:
        want, what = asker.given[SERIAL], "given"
    elif sn is None:
        want, what = saved, "saved"
        asker.say("Found %d CH343 USB devices (1a86:55d3) with a serial"
                  " number%s." % (len(found), ": " + ", ".join(found)
                                  if found else ""))
    else:
        want, what = None, None
        if saved is not None and str(saved) != sn:
            asker.say("module serial: saved %s, found %s: using %s"
                      % (saved, sn, sn))
    if want is None or not found or str(want) in found:
        return asker.ask(SERIAL, SERIAL_TEXT, sn, check=_check_serial,
                         found=True)
    listed = ", ".join(found)
    if not asker.interactive:
        raise AskError(
            "%s: the %s serial %s is none of the CH343 modules plugged in"
            " (%s): plug in the LiDAR module and run sh install.sh to choose"
            " it, or give its serial as %s in --answers FILE"
            % (SERIAL, what, want, listed, SERIAL))
    asker.say("module serial: the %s serial %s is none of the modules"
              " plugged in: choose one" % (what, want))
    asker.given.pop(SERIAL, None)
    return asker.ask(SERIAL, SERIAL_TEXT, sn, "choice", choices=found,
                     found=True)


def collect(env, asker):
    """All answers for env's target (see the module doc). Raises
    detect.DetectError for a config the installer can't work with, AskError
    for a missing or bad answer when not interactive."""
    a = asker.answers
    a["warnings"] = warnings = []
    # the user's files only: on a second run the merged config has the
    # installer's own sections too (its [bed_mesh] zero reference, [lidar])
    cfg = detect.user_config(env)
    # a [lidar] of a manual install: its values are the defaults
    mine = detect.user_files(env, "lidar")
    ul = detect.lidar_answers(cfg) if mine else {}
    if ul.get("helper") not in (None,) + _helpers(env.target):
        ul.pop("helper")
        ul.pop("helper_ip", None)
    kin = detect.kinematics(cfg)
    if kin not in (None, "cartesian", "corexy", "corexz", "hybrid_corexy",
                   "limited_cartesian", "limited_corexy"):
        raise detect.DetectError(
            "kinematics %s: FreeTheBeam plans its scans for printers whose X"
            " and Y move independently (Cartesian, CoreXY)" % (kin,))
    travel = detect.travel(cfg)
    asker.ask("target", "Install for", env.target, "choice",
              choices=[env.target])
    names = presets.for_target(env.target)
    p = asker.ask(
        "printer", "Printer", names[0], "choice", choices=names,
        help="\n".join("%-11s %s" % (n, presets.PRESETS[n]["title"])
                       for n in names))
    pre = presets.PRESETS[p]

    # ---- where the module sits on the toolhead. Defaults: the user's own
    # [lidar], the preset's mount, the K1 Max's. A preset's mount isn't
    # asked (quiet) unless the user has a [lidar] of their own.
    mount = pre.get("mount")
    q = bool(mount) and not mine
    d = dict(mount or {"x_offset": -36.0, "y_offset": -21.2,
                       "x_dir": -1, "scan_z": 3.0})
    d.update(ul)
    # x_dir and scan_z given (install.json has them): the defaults of the
    # orientation and height questions, so scan_z stays as it was
    d["x_dir"] = asker.ask("x_dir", "x_dir", d["x_dir"], "int", quiet=True,
                           check=lambda v: None if v in (-1, 1)
                           else "-1 or 1")
    d["scan_z"] = asker.ask("scan_z", "Nozzle height for scans (mm)",
                            d["scan_z"], "float", quiet=True)
    # the ruler only when a mount question is put to the user (not with
    # --yes, upgrade, or all of them given)
    if not q and asker.interactive and any(
            k not in asker.given for k in ("x_offset", "y_offset",
                                           "orientation", "mount_height")):
        asker.say("")
        asker.say("Where the LiDAR sits. Measure from the nozzle to the middle"
                  " of the laser line (the module's window), in mm. A ruler"
                  " is enough: LIDAR_OFFSET_CALIBRATION measures it exactly"
                  " later.")
    if mine:
        asker.say("The defaults are your [lidar]'s (%s)." % (
            ", ".join(_rel(env, f) for f in mine),))
    asker.ask("x_offset", "X offset (+ = right of the nozzle, - = left)",
              d["x_offset"], "float", quiet=q)
    asker.ask("y_offset", "Y offset (+ = behind the nozzle, - = in front)",
              d["y_offset"], "float", quiet=q)
    o = asker.ask(
        "orientation", "Orientation",
        "same" if d["x_dir"] < 0 else "turned", "choice",
        choices=["same", "turned"], quiet=q,
        help="The laser line must run along X (left-right).\n"
             "same    the module the same way round as on a K1 Max"
             " (x_dir -1)\n"
             "turned  turned by 180 degrees against that (x_dir 1)\n"
             "A wrong choice shows up as a mirrored result in"
             " LIDAR_OFFSET_CALIBRATION.")
    a["x_dir"] = -1 if o == "same" else 1

    def ok_height(h):
        try:
            presets.scan_z_for(h)
        except ValueError as e:
            return str(e)
        return None
    dh = presets.WORK_DISTANCE - d["scan_z"]
    h = asker.ask(
        "mount_height", "Height of the module's window above the nozzle"
        " tip (mm)", dh, "float", check=ok_height, quiet=q,
        help="The module reads 25-28 mm below itself; the nozzle height"
             " for scans follows from this (23.5 mm: 3 mm, as on a K1"
             " Max).")
    # the default height: its scan_z as it was (scan_z_for rounds to 0.1 mm)
    a["scan_z"] = d["scan_z"] if h == dh else presets.scan_z_for(h)
    a["offset_z"] = a["scan_z"]
    a["camera"] = a["x_dir"] < 0

    # ---- touch method
    modes = ["load_cell", "probe", "gcode", "none"]
    t = asker.ask(
        "touch", "Nozzle touch for the calibrations",
        ul.get("touch", pre.get("touch", detect.touch_default(cfg))),
        "choice", choices=modes,
        help="load_cell  Kalico's [load_cell_probe] (best: the nozzle"
             " itself)\n"
             "probe      your [probe]/[bltouch]/eddy probe, moved over the"
             " spot\n"
             "gcode      your own nozzle-touch command and the status value"
             " with the contact Z\n"
             "none       no touches: scans, meshes 1-4 and the first-layer"
             " check still work")
    if t == "gcode":
        asker.ask("touch_gcode", "Touch command",
                  ul.get("touch_gcode", pre.get("touch_gcode",
                                                "NOZZLE_TOUCH")))
        asker.ask("touch_result", "Status value with the contact Z"
                  " (object:key)",
                  ul.get("touch_result", pre.get(
                      "touch_result", "nozzle_touch:last_touch_z")),
                  check=lambda v: None if ":" in v else "object:key")
    else:
        a["touch_gcode"] = a["touch_result"] = None

    # ---- mesh limits and the area the LiDAR reaches
    lim = detect.mesh_limits(cfg)
    if "mesh_min" in pre:
        dmin, dmax = pre["mesh_min"], pre["mesh_max"]
    elif lim:
        dmin, dmax = lim
    else:
        dmin = (max(travel[0], 0.0) + 5.0, max(travel[2], 0.0) + 5.0)
        dmax = (travel[1] - 5.0, travel[3] - 5.0)
    dmin, dmax = ul.get("mesh_min", dmin), ul.get("mesh_max", dmax)
    mmin = asker.ask("mesh_min", "Mesh area from X,Y (keep off clips)", dmin,
                     "pair")
    mmax = asker.ask("mesh_max", "Mesh area to X,Y", dmax, "pair")
    # the calibration lines (LIDAR_TWIST_CALIBRATE): not asked, but a given
    # answer wins
    asker.ask("twist_y", "Laser Y of the X twist line (none: lidar.py's)",
              ul.get("twist_y", pre.get("twist_y")), "float",
              allow_none=True, quiet=True)
    asker.ask("ytwist_x", "Laser X of the Y twist lines (none: lidar.py's)",
              ul.get("ytwist_x", pre.get("ytwist_x")), "floats",
              allow_none=True, quiet=True)
    area = presets.laser_area(travel, (a["x_offset"], a["y_offset"]),
                              mmin, mmax)
    cov = presets.coverage(area, (mmin[0], mmax[0], mmin[1], mmax[1]))
    asker.say("The LiDAR reaches X%.1f-%.1f Y%.1f-%.1f, %d %% of the mesh"
              " area." % (area + (round(cov * 100),)))
    for w in presets.mount_warnings(a["scan_z"], cov):
        warnings.append(w)
        asker.say("Note: " + w)

    # ---- zero reference
    a["zero_ref"] = None
    if cfg is None or not cfg.has("bed_mesh"):
        warnings.append("no [bed_mesh] section: LiDAR meshes need one (with"
                        " zero_reference_position at your Z home spot)")
    elif detect.zero_ref(cfg) is None:
        hx = detect.home_xy(cfg) or (round((travel[0] + travel[1]) / 2, 1),
                                     round((travel[2] + travel[3]) / 2, 1))
        asker.ask(
            "zero_ref", "[bed_mesh] zero_reference_position (your Z home"
            " spot; none: leave it)", hx, "pair", allow_none=True,
            help="The LiDAR has no absolute height: its meshes are made 0"
                 " where Z is homed. [bed_mesh] has no"
                 " zero_reference_position;\nthe installer can add it.")

    # ---- the analysis service
    if env.target == "k1":
        h = asker.ask(
            "helper", "Where the analysis runs", ul.get("helper", "local"),
            "choice", choices=list(_helpers("k1")),
            help="local   on the K1 itself (slower, no camera or flow"
                 " calibrations: no numpy here)\n"
                 "remote  on a helper computer (a Pi 4 is plenty): everything"
                 "; run `sh install.sh helper K1_IP` there\n"
                 "none    only basic scans (no meshes, no first-layer check)")
    else:
        h = asker.ask(
            "helper", "Where the analysis runs",
            ul.get("helper", "same_host"), "choice",
            choices=list(_helpers("host")),
            help="same_host  the helper service on this computer (meshes,"
                 " first-layer check, camera calibrations with numpy)\n"
                 "none       only basic scans")
        if h == "same_host" and not env.numpy:
            warnings.append("no numpy/PIL here: the camera and flow"
                            " calibrations need them (apt install"
                            " python3-numpy python3-pil)")
    a["helper_ip"] = None
    if h == "remote":
        asker.ask("helper_ip", "Helper computer's IP address",
                  ul.get("helper_ip"), check=_check_ip)

    # ---- the module (host: the udev rule names it by its USB serial)
    a["driver_serial"] = None
    if env.target == "host":
        _driver_serial(env, asker)

    # ---- print hooks, Moonraker, restart
    if env.target == "k1":
        asker.ask("hooks", "Hook the LiDAR into Simple AF's print macros"
                  " (only hooks you haven't defined)", True, "bool")
    else:
        a["hooks"] = False
    has_mr = env.exists(env.moonraker_conf)
    asker.ask("update_manager", "Add FreeTheBeam to Moonraker's update"
              " manager", has_mr, "bool")
    asker.ask("webcam", "Add the LiDAR's IR camera as a webcam (shown while"
              " the LiDAR_Camera switch is on)",
              has_mr and p == "k1max", "bool")
    asker.ask("restart", "Restart Klipper when done (only if it is idle)",
              True, "bool")
    return a
