"""Fixture for the LiDAR plugin tests (klipper/lidar.py) on the stub klippy
(ported from the development K1 Max's tests, 2026-12-21).

    lidar, printer = make_lidar(options=None, saved=None)

loads klipper/lidar.py, registers the fakes below and calls load_config with
the [lidar] options below (options= overrides or adds some). The plugin
never reaches the network or the driver socket here: the fixture replaces
_svc, _call, _laser, _send, _recv, _svc_connect and _module_temp with
recorders or refusals; tests set their own recorders on top.

Python 3.7 compatible, stdlib only. Extends klippy_stub.py only by
subclassing.
"""
import os
import shutil
import sys
import tempfile
import weakref

import klippy_stub as ks

ROOT = ks.ROOT
for _d in ("klipper", "helper"):
    _p = os.path.join(ROOT, _d)
    if _p not in sys.path:
        sys.path.insert(0, _p)

# a [lidar] section with a helper service (never connected to here); the
# offsets and timing are the K1 Max's (k1max/lidar-k1max.cfg)
LIDAR_OPTIONS = {
    "x_offset": "-36",
    "y_offset": "-21.2",
    "x_dir": "-1",
    "service": "helper:7131",
    "dwell_settle": "0.03",
    "dwell_margin": "0.01",
}

command_error = ks.command_error
_SENTINEL = object()


class Recorder:
    """A callable that records its calls ((args, kwargs) in ``calls``).
    ``fn`` (optional) computes the result from the same arguments; else
    ``result`` is returned, or ``raises`` raised."""

    def __init__(self, result=None, fn=None, raises=None):
        self.calls = []
        self.result = result
        self.fn = fn
        self.raises = raises

    def __call__(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        if self.raises is not None:
            raise self.raises
        if self.fn is not None:
            return self.fn(*args, **kwargs)
        return self.result


class FakeHeater:
    """An extruder or bed heater: get_temp(t) -> (temperature, target)."""

    def __init__(self, temp=25.0, target=0.0):
        self.temp = temp
        self.target = target

    def get_temp(self, eventtime):
        return self.temp, self.target

    def get_status(self, eventtime):
        return {"temperature": self.temp, "target": self.target}


class FakeExtruder:
    def __init__(self, heater=None):
        self.heater = heater if heater is not None else FakeHeater()

    def get_heater(self):
        return self.heater

    def get_status(self, eventtime):
        return self.heater.get_status(eventtime)


class LidarToolhead(ks.FakeToolhead):
    """FakeToolhead plus the travel limits, the velocity limits and an
    extruder (K1 Max: X 0-306.5)."""

    def __init__(self, position=None):
        ks.FakeToolhead.__init__(self, position)
        self.axis_minimum = [0.0, 0.0, -5.0, 0.0]
        self.axis_maximum = [306.5, 310.0, 300.0, 0.0]
        self.max_velocity = 400.0
        self.max_accel = 10000.0
        self.square_corner_velocity = 5.0
        self.extruder = FakeExtruder()

    def get_extruder(self):
        return self.extruder

    def get_status(self, eventtime):
        st = ks.FakeToolhead.get_status(self, eventtime)
        st.update({"axis_minimum": list(self.axis_minimum),
                   "axis_maximum": list(self.axis_maximum),
                   "max_velocity": self.max_velocity,
                   "max_accel": self.max_accel,
                   "square_corner_velocity": self.square_corner_velocity})
        return st


class FakePrintStats:
    def __init__(self, state="standby", filename=""):
        self.state = state
        self.filename = filename
        self.total_duration = 0.0
        self.info = {}

    def get_status(self, eventtime):
        return {"state": self.state, "filename": self.filename,
                "total_duration": self.total_duration,
                "info": dict(self.info)}


class _BMC:
    def __init__(self):
        self.zero_ref_pos = (153.0, 173.3)
        self.orig_config = {}


class FakeBedMesh:
    """bed_mesh: set_mesh calls in ``set_calls``, get_mesh() the last one
    set, save_profile calls in ``saved_profiles``."""

    def __init__(self, mesh=None):
        self.mesh = mesh
        self.set_calls = []
        self.saved_profiles = []
        self.bmc = _BMC()

    def set_mesh(self, mesh):
        self.set_calls.append(mesh)
        self.mesh = mesh

    def get_mesh(self):
        return self.mesh

    def save_profile(self, name):
        self.saved_profiles.append(name)


class FakeKeepOut:
    """An optional keep-out plugin (not part of FreeTheBeam):
    check_segment(p0, p1) records the call in ``calls`` and raises
    command_error(``fail``) when ``fail`` is set. _blocked(a, b), the older
    API, answers through check_segment."""

    def __init__(self):
        self.calls = []
        self.fail = None

    def check_segment(self, p0_xy, p1_xy):
        self.calls.append((tuple(p0_xy[:2]), tuple(p1_xy[:2])))
        if self.fail is not None:
            raise command_error(self.fail)

    def _blocked(self, a, b):
        try:
            self.check_segment(a, b)
        except command_error:
            return True
        return False


class FakeGCodeMove:
    def __init__(self):
        self.gcode_position = [150.0, 150.0, 0.4, 0.0]
        self.homing_origin = [0.0, 0.0, 0.0, 0.0]

    def get_status(self, eventtime):
        return {"gcode_position": list(self.gcode_position),
                "homing_origin": list(self.homing_origin)}


class FakeGCmd:
    """klippy's GCodeCommand: params by upper-case name (strings), get,
    get_int, get_float with the klippy limits, respond_info to the gcode
    object's responses, error = command_error."""

    error = command_error

    def __init__(self, gcode, command="TEST", **params):
        self.gcode = gcode
        self.command = command
        self.params = dict((k.upper(), str(v)) for k, v in params.items())

    def get_commandline(self):
        return " ".join([self.command] + ["%s=%s" % kv for kv in
                                          sorted(self.params.items())])

    def get_command_parameters(self):
        return dict(self.params)

    def get(self, name, default=_SENTINEL, parser=str, minval=None,
            maxval=None, above=None, below=None):
        value = self.params.get(name.upper())
        if value is None:
            if default is _SENTINEL:
                raise self.error("Error on '%s': missing %s"
                                 % (self.command, name))
            return default
        try:
            value = parser(value)
        except (TypeError, ValueError):
            raise self.error("Error on '%s': unable to parse %s"
                             % (self.command, value))
        if minval is not None and value < minval:
            raise self.error("%s must have minimum of %s" % (name, minval))
        if maxval is not None and value > maxval:
            raise self.error("%s must have maximum of %s" % (name, maxval))
        if above is not None and value <= above:
            raise self.error("%s must be above %s" % (name, above))
        if below is not None and value >= below:
            raise self.error("%s must be below %s" % (name, below))
        return value

    def get_int(self, name, default=_SENTINEL, minval=None, maxval=None):
        return self.get(name, default, parser=int, minval=minval,
                        maxval=maxval)

    def get_float(self, name, default=_SENTINEL, minval=None, maxval=None,
                  above=None, below=None):
        return self.get(name, default, parser=float, minval=minval,
                        maxval=maxval, above=above, below=below)

    def respond_info(self, msg, log=True):
        self.gcode.respond_info(msg, log)

    def respond_raw(self, msg):
        self.gcode.respond_raw(msg)


def _no_network(*args, **kwargs):
    raise OSError("no network in tests")


def make_lidar(options=None, saved=None):
    """(lidar, printer): klipper/lidar.py loaded with LIDAR_OPTIONS (plus
    ``options``) and the fakes registered: toolhead
    (LidarToolhead), save_variables (``saved``), print_stats, bed_mesh,
    keep_out, gcode_move. Also lidar.module (the plugin module) and
    printer.tmpdir (klippy's log dir, so the runs log of the
    temperature-logged commands goes there; removed with the printer;
    data_dir and gcode_dir are there too)."""
    mod = ks.load_plugin("klipper/lidar.py")
    printer = ks.FakePrinter()
    printer.tmpdir = tempfile.mkdtemp(prefix="lidar_test_")
    weakref.finalize(printer, shutil.rmtree, printer.tmpdir, True)
    printer.start_args["log_file"] = os.path.join(printer.tmpdir,
                                                  "klippy.log")
    printer.add_object("toolhead", LidarToolhead())
    printer.add_object("save_variables", ks.FakeSaveVariables(saved or {}))
    printer.add_object("print_stats", FakePrintStats())
    printer.add_object("bed_mesh", FakeBedMesh())
    printer.add_object("keep_out", FakeKeepOut())
    printer.add_object("gcode_move", FakeGCodeMove())
    opts = dict(LIDAR_OPTIONS)
    opts["data_dir"] = os.path.join(printer.tmpdir, "lidar")
    opts["gcode_dir"] = os.path.join(printer.tmpdir, "gcodes")
    opts.update(options or {})
    config = ks.FakeConfig(opts, printer, name="lidar")
    lidar = mod.load_config(config)
    printer.add_object("lidar", lidar)
    lidar.module = mod
    # nothing leaves the test: no service, no driver socket
    lidar._svc = Recorder(result={"ok": True})
    lidar._call = Recorder(result={})
    lidar._laser = Recorder()
    lidar._send = _no_network
    lidar._recv = _no_network
    lidar._svc_connect = _no_network
    lidar._module_temp = lambda: None
    return lidar, printer


def gcmd(printer, command="TEST", **params):
    """A FakeGCmd on the printer's gcode object."""
    return FakeGCmd(printer.lookup_object("gcode"), command, **params)


def run_command(printer, command, **params):
    """Run a registered G-code command the way klippy would."""
    gcode = printer.lookup_object("gcode")
    return gcode.commands[command](FakeGCmd(gcode, command, **params))
