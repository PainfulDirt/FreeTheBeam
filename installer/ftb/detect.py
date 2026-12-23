"""What machine the installer runs on: a K1 with Simple AF (Kalico on the
printer itself), a K1 on Creality's stock firmware (refused), or a Linux
host with Klipper (a Pi or a PC, systemd), and where Klipper, its config,
Moonraker and the LiDAR module are.

Every path in Env is a path on the target machine; Env.path() puts it under
the root the installer works on (--root, "/" normally)."""
import dataclasses
import glob
import importlib.util
import os
import pwd
import sys
from typing import List, Optional

from . import klipcfg

K1_DATA = "/usr/data"
# --instance default: <home>/printer_data even with printer_*_data next to it
DEFAULT_INSTANCE = "default"
CH343 = ("1a86", "55d3")
PROBES = ("probe", "bltouch", "beacon", "cartographer", "scanner",
          "probe_eddy_current", "probe_eddy_ng", "btt_eddy", "smart_effector",
          "eddy")


class DetectError(Exception):
    pass


@dataclasses.dataclass
class Env:
    root: str = "/"
    target: str = "unknown"
    user: str = "root"
    home: str = "/root"
    klipper_dir: Optional[str] = None
    plugin_dir: Optional[str] = None
    flavour: str = "klipper"
    printer_data: Optional[str] = None
    config_dir: Optional[str] = None
    printer_cfg: Optional[str] = None
    moonraker_conf: Optional[str] = None
    asvc: Optional[str] = None
    config: Optional[klipcfg.Config] = None
    virtual_pins: bool = False
    usb: List[str] = dataclasses.field(default_factory=list)
    k1_laser: bool = False
    numpy: bool = False
    systemd: bool = False
    klipper_unit: Optional[str] = None
    instances: List[str] = dataclasses.field(default_factory=list)
    problems: List[str] = dataclasses.field(default_factory=list)
    python: tuple = tuple(sys.version_info[:2])

    def path(self, p):
        """p (a path on the target) under the root."""
        if p is None:
            return None
        return os.path.join(self.root, p.lstrip("/"))

    def exists(self, p):
        return p is not None and os.path.lexists(self.path(p))

    @property
    def ftb_dir(self):
        """The installer's own folder in the config folder."""
        return None if self.config_dir is None else \
            os.path.join(self.config_dir, "freethebeam")


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def _usb(root):
    out = []
    for d in sorted(glob.glob(os.path.join(root, "sys/bus/usb/devices/*"))):
        if (_read(os.path.join(d, "idVendor")),
                _read(os.path.join(d, "idProduct"))) != CH343:
            continue
        sn = _read(os.path.join(d, "serial"))
        if sn:
            out.append(sn)
    return out


def _owner(path, default):
    try:
        return pwd.getpwuid(os.stat(path).st_uid).pw_name
    except (OSError, KeyError):
        return default


def _home(environ):
    user = environ.get("SUDO_USER")
    if user and user != "root":
        try:
            return pwd.getpwnam(user).pw_dir
        except KeyError:
            pass
    return environ.get("HOME") or os.path.expanduser("~")


def _have_numpy():
    return all(importlib.util.find_spec(m) is not None
               for m in ("numpy", "PIL"))


def detect(root="/", home=None, instance=None, environ=None):
    environ = os.environ if environ is None else environ
    env = Env(root=root)
    env.numpy = _have_numpy()
    env.usb = _usb(root)
    env.k1_laser = env.exists("/dev/serial/by-id/creality-laser")
    env.systemd = os.path.isdir(env.path("/etc/systemd/system"))
    if env.exists(K1_DATA + "/pellcorp") and \
            env.exists(K1_DATA + "/klipper"):
        env.target, env.user, env.home = "k1", "root", "/root"
        env.klipper_dir = K1_DATA + "/klipper"
        env.printer_data = K1_DATA + "/printer_data"
        env.systemd = False
    elif env.exists(K1_DATA) and (env.exists("/usr/apps") or
                                  env.exists(K1_DATA + "/creality")):
        env.target = "k1_stock"
        env.problems.append(
            "this K1 runs Creality's stock firmware: FreeTheBeam needs Simple"
            " AF (https://pellcorp.github.io/creality-wiki/), which brings"
            " Kalico with its plugin loader")
        return env
    else:
        env.home = home or _home(environ)
        kd = env.home.rstrip("/") + "/klipper"
        if not env.exists(kd + "/klippy"):
            env.problems.append(
                "no Klipper found (looked for %s/klippy; give --home DIR if"
                " Klipper belongs to another user)" % (kd,))
            return env
        env.target, env.klipper_dir = "host", kd
        cands = sorted(c[len(env.root.rstrip("/")):] for c in glob.glob(
            env.path(env.home.rstrip("/") + "/printer*_data")))
        env.instances = cands
        if instance:
            # "default": the plain printer_data, next to printer_*_data
            want = env.home.rstrip("/") + (
                "/printer_data" if instance == DEFAULT_INSTANCE
                else "/printer_%s_data" % (instance,))
            env.printer_data = want if want in cands else None
            if env.printer_data is None:
                env.problems.append("no %s" % (want,))
        elif len(cands) == 1:
            env.printer_data = cands[0]
        elif not cands:
            env.problems.append("no printer_data folder in %s" % (env.home,))
        else:
            env.problems.append(
                "several printer_data folders (%s): give --instance NAME"
                " (printer_NAME_data; --instance %s: printer_data)" % (
                    ", ".join(cands), DEFAULT_INSTANCE))
        if env.printer_data:
            env.user = _owner(env.path(env.printer_data),
                              environ.get("SUDO_USER") or "root")
        unit = "klipper" if instance in (None, "", DEFAULT_INSTANCE) else \
            "klipper-%s" % (instance,)
        for d in ("/etc/systemd/system", "/lib/systemd/system"):
            if env.exists("%s/%s.service" % (d, unit)):
                env.klipper_unit = unit
                break
        if env.klipper_unit is None and env.exists(
                "/etc/systemd/system/klipper.service"):
            env.klipper_unit = "klipper"
    kp = env.klipper_dir + "/klippy/plugins"
    if os.path.isdir(env.path(kp)):
        env.flavour, env.plugin_dir = "kalico", kp
    else:
        env.plugin_dir = env.klipper_dir + "/klippy/extras"
    env.virtual_pins = any(env.exists(env.klipper_dir + "/klippy/%s/"
                                      "virtual_pins.py" % (d,))
                           for d in ("extras", "plugins"))
    if env.printer_data:
        env.config_dir = env.printer_data + "/config"
        env.printer_cfg = env.config_dir + "/printer.cfg"
        env.moonraker_conf = env.config_dir + "/moonraker.conf"
        env.asvc = env.printer_data + "/moonraker.asvc"
        if env.exists(env.printer_cfg):
            env.config = klipcfg.read_config(env.path(env.printer_cfg))
            env.problems += ["config: " + e for e in env.config.errors]
        else:
            env.problems.append("no %s" % (env.printer_cfg,))
    return env


# ----------------------------------------------------------- config facts

def _own(env, path):
    """path (a real path, as Config has it) is one of the installer's own
    files (in freethebeam/)."""
    d = env.path(env.ftb_dir)
    return d is not None and os.path.abspath(path).startswith(
        os.path.abspath(d) + os.sep)


def user_files(env, section):
    """The files outside freethebeam/ that have [section]: only those are
    the user's (a second run reads the installer's own files too)."""
    if env.config is None:
        return []
    return [f for f in env.config.defined_in(section) if not _own(env, f)]


def user_config(env):
    """env.config without the installer's own files: the user's config as if
    FreeTheBeam weren't installed (None without a config). Every decision
    about the user's config reads this one."""
    if env.config is None:
        return None
    return env.config.only(lambda f: not _own(env, f))


def _floats(text, n):
    """text as n numbers (n None: any number of them, at least one)."""
    try:
        v = tuple(float(x) for x in text.replace(",", " ").split())
    except (AttributeError, ValueError):
        return None
    if not v or (n is not None and len(v) != n):
        return None
    return v


def travel(cfg):
    """(xmin, xmax, ymin, ymax) of the toolhead's travel."""
    out = []
    for a in ("x", "y"):
        s = "stepper_" + a
        hi = cfg.get(s, "position_max") if cfg is not None else None
        if hi is None:
            raise DetectError(
                "no [%s] position_max in the config%s: the installer needs"
                " the travel to plan where the LiDAR reaches" % (
                    s, " (includes not found: %s)" % (", ".join(cfg.missing),)
                    if cfg is not None and cfg.missing else ""))
        try:
            out += [float(cfg.get(s, "position_min", "0")), float(hi)]
        except ValueError:
            raise DetectError("[%s] position_min/position_max: not a number"
                              % (s,))
    return tuple(out)


def kinematics(cfg):
    k = cfg.get("printer", "kinematics") if cfg is not None else None
    return k.strip().lower() if k else None


def touch_default(cfg):
    if cfg is None:
        return "none"
    if cfg.has("load_cell_probe"):
        return "load_cell"
    for n in cfg.sections:
        if n.split()[0].lower() in PROBES:
            return "probe"
    return "none"


def zero_ref(cfg):
    return _floats(cfg.get("bed_mesh", "zero_reference_position"), 2) \
        if cfg is not None else None


def home_xy(cfg):
    return _floats(cfg.get("safe_z_home", "home_xy_position"), 2) \
        if cfg is not None else None


def mesh_limits(cfg):
    if cfg is None:
        return None
    lo = _floats(cfg.get("bed_mesh", "mesh_min"), 2)
    hi = _floats(cfg.get("bed_mesh", "mesh_max"), 2)
    return (lo, hi) if lo and hi else None


TOUCH_MODES = ("load_cell", "probe", "gcode", "none")
LOOPBACK = ("127.0.0.1", "localhost")


def lidar_answers(cfg):
    """The answers a [lidar] section in cfg gives (a manual install), by the
    keys of ask.collect(): only the options it has, and only the values the
    installer can write again. helper: 127.0.0.1:7131 with service_local is
    local, <ip>:7131 remote (helper_ip), 127.0.0.1:7132 same_host."""
    sec = cfg.section("lidar") if cfg is not None else None
    if sec is None:
        return {}
    out = {}
    for k in ("x_offset", "y_offset", "scan_z", "twist_y"):
        v = _floats(sec.get(k), 1)
        if v:
            out[k] = v[0]
    v = _floats(sec.get("x_dir"), 1)
    if v and v[0] != 0:
        out["x_dir"] = -1 if v[0] < 0 else 1
    for k in ("mesh_min", "mesh_max"):
        v = _floats(sec.get(k), 2)
        if v:
            out[k] = v
    v = _floats(sec.get("ytwist_x"), None)
    if v:
        out["ytwist_x"] = v
    t = (sec.get("touch") or "").strip().lower()
    if t in TOUCH_MODES:
        out["touch"] = t
    for k in ("touch_gcode", "touch_result"):
        if (sec.get(k) or "").strip():
            out[k] = sec[k].strip()
    host, _, port = (sec.get("service") or "").strip().rpartition(":")
    local = (sec.get("service_local") or "").strip().lower() in (
        "1", "true", "yes", "on")
    if port == "7131" and host in LOOPBACK and local:
        out["helper"] = "local"
    elif port == "7131" and host and host not in LOOPBACK and not local:
        out["helper"], out["helper_ip"] = "remote", host
    elif port == "7132" and host in LOOPBACK:
        out["helper"] = "same_host"
    return out
