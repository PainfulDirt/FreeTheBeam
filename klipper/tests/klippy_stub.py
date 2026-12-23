"""Stub klippy for testing the plugins in klipper/ without a printer
(ported from the development K1 Max's tests, 2026-12-21).

Python 3.7 compatible, stdlib only. Public API:

    error, ConfigError          config error (printer.config_error, config.error)
    command_error, CommandError G-code error (printer.command_error, gcode.error)
    load_plugin(path) -> module
    FakeConfig(options, printer=None, name="test", sections=None)
    FakePrinter(reactor=None, gcode=None)
    FakeGCode()
    FakeReactor(start=1000.0)
    FakeToolhead(position=None)
    FakeSaveVariables(variables=None)

Plugins are loaded by file path as modules of a fake ``extras`` package (as
when they are linked into klippy/extras or klippy/plugins), so
``from . import X`` finds a sibling file next to the plugin. Nothing of the real klippy is
provided: a plugin that imports a klippy module at import time does not load.
"""
import ast
import importlib.util
import os
import sys
import types

# never write __pycache__ next to the plugins
sys.dont_write_bytecode = True

# the repo root (this file is klipper/tests/klippy_stub.py)
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))

_SENTINEL = object()


class error(Exception):
    """klippy's config error (configfile.error)."""


class command_error(Exception):
    """klippy's G-code error (gcode.CommandError)."""


ConfigError = error
CommandError = command_error


# --- loading ---------------------------------------------------------------
def _extras_package(plugin_dir):
    pkg = sys.modules.get("extras")
    if pkg is None:
        pkg = types.ModuleType("extras")
        pkg.__path__ = []
        pkg.__package__ = "extras"
        sys.modules["extras"] = pkg
    if plugin_dir not in pkg.__path__:
        pkg.__path__.append(plugin_dir)
    return pkg


def load_plugin(path):
    """Import the plugin at ``path`` (absolute, or relative to the repo root)
    as ``extras.<file name>`` ("-" becomes "_"), freshly on every call. The
    module is put in sys.modules and on the extras package. Raises the
    plugin's own import error, or FileNotFoundError."""
    if not os.path.isabs(path):
        path = os.path.join(ROOT, path)
    path = os.path.abspath(path)
    if not os.path.isfile(path):
        raise FileNotFoundError(path)
    pkg = _extras_package(os.path.dirname(path))
    stem = os.path.splitext(os.path.basename(path))[0].replace("-", "_")
    name = "extras." + stem
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    old = sys.modules.get(name)
    sys.modules[name] = mod
    try:
        spec.loader.exec_module(mod)
    except BaseException:
        if old is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = old
        raise
    setattr(pkg, stem, mod)
    return mod


# --- config ----------------------------------------------------------------
class FakeConfig:
    """One config section, like klippy's ConfigWrapper. ``options`` maps
    option names (case-insensitive) to values; non-strings are turned into
    strings as if they were written in the .cfg. ``accessed`` is the set of
    option names (lower case) read by any get* call, present or not.
    ``sections`` maps other section names to their options (getsection)."""

    error = error

    def __init__(self, options, printer=None, name="test", sections=None):
        self.options = dict((str(k).lower(), v if isinstance(v, str) else
                             str(v)) for k, v in (options or {}).items())
        self.printer = printer if printer is not None else FakePrinter()
        self.name = name
        self.sections = sections if sections is not None else {}
        self.accessed = set()

    # klippy ConfigWrapper ---------------------------------------------------
    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.name

    def _raw(self, option, default):
        option = option.lower()
        self.accessed.add(option)
        if option in self.options:
            return self.options[option]
        if default is _SENTINEL:
            raise error("Option '%s' in section '%s' must be specified"
                        % (option, self.name))
        return default

    def _check(self, option, v, minval, maxval, above, below):
        if minval is not None and v < minval:
            raise error("Option '%s' in section '%s' must have minimum of %s"
                        % (option, self.name, minval))
        if maxval is not None and v > maxval:
            raise error("Option '%s' in section '%s' must have maximum of %s"
                        % (option, self.name, maxval))
        if above is not None and v <= above:
            raise error("Option '%s' in section '%s' must be above %s"
                        % (option, self.name, above))
        if below is not None and v >= below:
            raise error("Option '%s' in section '%s' must be below %s"
                        % (option, self.name, below))
        return v

    def _parse(self, option, default, parser, minval=None, maxval=None,
               above=None, below=None):
        raw = self._raw(option, default)
        if option.lower() not in self.options:
            return raw
        try:
            v = parser(raw)
        except (TypeError, ValueError):
            raise error("Unable to parse option '%s' in section '%s'"
                        % (option, self.name))
        return self._check(option, v, minval, maxval, above, below)

    def get(self, option, default=_SENTINEL, note_valid=True):
        return self._parse(option, default, str)

    def getint(self, option, default=_SENTINEL, minval=None, maxval=None,
               note_valid=True):
        return self._parse(option, default, int, minval, maxval)

    def getfloat(self, option, default=_SENTINEL, minval=None, maxval=None,
                 above=None, below=None, note_valid=True):
        return self._parse(option, default, float, minval, maxval, above,
                           below)

    def getboolean(self, option, default=_SENTINEL, note_valid=True):
        def parse(s):
            s = s.strip().lower()
            if s in ("1", "yes", "true", "on"):
                return True
            if s in ("0", "no", "false", "off"):
                return False
            raise ValueError(s)
        return self._parse(option, default, parse)

    def getchoice(self, option, choices, default=_SENTINEL, note_valid=True):
        if not isinstance(choices, dict):
            choices = dict((c, c) for c in choices)
        if default is not _SENTINEL and option.lower() not in self.options:
            self.accessed.add(option.lower())
            return choices[default] if default in choices else default
        c = self.get(option)
        if c not in choices:
            raise error("Choice '%s' for option '%s' in section '%s' is not a"
                        " valid choice" % (c, option, self.name))
        return choices[c]

    def getlists(self, option, default=_SENTINEL, seps=(",",), count=None,
                 parser=str, note_valid=True):
        def lparse(value, pos):
            if pos >= len(seps):
                return parser(value.strip())
            parts = [p.strip() for p in value.split(seps[pos])]
            if pos == len(seps) - 1:
                parts = [p for p in parts if p]
            res = [lparse(p, pos + 1) for p in parts]
            if count is not None and pos == 0 and len(res) != count:
                raise ValueError("expected %d items" % (count,))
            return res

        def full(value):
            return lparse(value, 0)
        return self._parse(option, default, full)

    def getlist(self, option, default=_SENTINEL, sep=",", count=None,
                note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=str)

    def getintlist(self, option, default=_SENTINEL, sep=",", count=None,
                   note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=int)

    def getfloatlist(self, option, default=_SENTINEL, sep=",", count=None,
                     note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=float)

    def getsection(self, section):
        return FakeConfig(self.sections.get(section, {}), self.printer,
                          name=section, sections=self.sections)

    def has_section(self, section):
        return section in self.sections

    def get_prefix_sections(self, prefix):
        return [self.getsection(s) for s in self.sections
                if s.startswith(prefix)]

    def get_prefix_options(self, prefix):
        return [o for o in self.options if o.startswith(prefix)]

    # test helpers -----------------------------------------------------------
    def get_unread_options(self):
        """Options set in this section that no get* call read."""
        return set(self.options) - self.accessed


# --- printer ---------------------------------------------------------------
class FakeObject:
    """What load_object creates for a module the stub does not know."""

    def __init__(self, name):
        self.name = name

    def get_status(self, eventtime):
        return {}


class FakePrinter:
    """klippy's Printer: an object registry with events. A FakeGCode is
    registered as "gcode" unless one is passed. add_object may replace an
    existing object (the real one refuses), so tests can swap fakes."""

    config_error = error
    command_error = command_error

    def __init__(self, reactor=None, gcode=None):
        self.reactor = reactor if reactor is not None else FakeReactor()
        self.objects = {}
        self.event_handlers = {}
        self.start_args = {}
        self.shutdown_msg = None
        self.add_object("gcode", gcode if gcode is not None else FakeGCode())

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return self.start_args

    def add_object(self, name, obj):
        self.objects[name] = obj

    def lookup_object(self, name, default=_SENTINEL):
        if name in self.objects:
            return self.objects[name]
        if default is _SENTINEL:
            raise error("Unknown config object '%s'" % (name,))
        return default

    def lookup_objects(self, module=None):
        if module is None:
            return list(self.objects.items())
        prefix = module + " "
        return [(n, o) for n, o in self.objects.items()
                if n == module or n.startswith(prefix)]

    def load_object(self, config, section, default=_SENTINEL):
        if section not in self.objects:
            self.objects[section] = FakeObject(section)
        return self.objects[section]

    def register_event_handler(self, event, callback):
        self.event_handlers.setdefault(event, []).append(callback)

    def send_event(self, event, *params):
        return [cb(*params) for cb in self.event_handlers.get(event, [])]

    def is_shutdown(self):
        return self.shutdown_msg is not None

    def invoke_shutdown(self, msg):
        self.shutdown_msg = msg


# --- gcode -----------------------------------------------------------------
class FakeGCode:
    """klippy's GCodeDispatch. ``commands`` maps a command to its handler,
    ``descs`` to its help text, ``mux_commands[cmd][value]`` to a mux
    handler. Scripts run by run_script_from_command or run_script are
    recorded, not run, in ``scripts``; respond_info/respond_raw append to
    ``responses``."""

    error = command_error

    def __init__(self):
        self.commands = {}
        self.descs = {}
        self.mux_commands = {}
        self.mux_keys = {}
        self.scripts = []
        self.responses = []

    def register_command(self, cmd, func, when_not_ready=False, desc=None):
        if func is None:
            self.descs.pop(cmd, None)
            return self.commands.pop(cmd, None)
        if cmd in self.commands:
            raise error("gcode command %s already registered" % (cmd,))
        self.commands[cmd] = func
        self.descs[cmd] = desc

    def register_mux_command(self, cmd, key, value, func, desc=None):
        if self.mux_keys.get(cmd, key) != key:
            raise error("mux command %s %s %s may have only one key (%s)"
                        % (cmd, key, value, self.mux_keys[cmd]))
        values = self.mux_commands.setdefault(cmd, {})
        if value in values:
            raise error("mux command %s %s %s already registered"
                        % (cmd, key, value))
        self.mux_keys[cmd] = key
        values[value] = func
        self.descs.setdefault(cmd, desc)

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def run_script(self, script):
        self.scripts.append(script)

    def respond_info(self, msg, log=True):
        self.responses.append(msg)

    def respond_raw(self, msg):
        self.responses.append(msg)

    def get_status(self, eventtime=None):
        return {"commands": dict((c, {"help": d})
                                 for c, d in self.descs.items())}


# --- reactor ---------------------------------------------------------------
class FakeTimer:
    def __init__(self, callback, waketime):
        self.callback = callback
        self.waketime = waketime


class FakeReactor:
    """Simulated time: monotonic() returns ``now``; pause(waketime) moves
    ``now`` forward to waketime (never back) and records it in ``pauses``.
    Timers run only when a test calls run_timers()."""

    NOW = 0.
    NEVER = 9999999999999999.

    def __init__(self, start=1000.0):
        self.now = float(start)
        self.pauses = []
        self.timers = []
        self.callbacks = []

    def monotonic(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds
        return self.now

    def pause(self, waketime):
        self.pauses.append(waketime)
        if waketime > self.now:
            self.now = waketime
        return self.now

    def register_timer(self, callback, waketime=NEVER):
        timer = FakeTimer(callback, waketime)
        self.timers.append(timer)
        return timer

    def update_timer(self, timer, waketime):
        timer.waketime = waketime

    def unregister_timer(self, timer):
        if timer in self.timers:
            self.timers.remove(timer)

    def run_timers(self):
        """Run every timer that is due once; its return value is its next
        waketime. Returns the number of timers run."""
        ran = 0
        for timer in list(self.timers):
            if timer in self.timers and timer.waketime <= self.now:
                timer.waketime = timer.callback(self.now)
                ran += 1
        return ran

    def register_callback(self, callback, waketime=NOW):
        self.callbacks.append((callback, waketime))

    def register_async_callback(self, callback, waketime=NOW):
        self.callbacks.append((callback, waketime))


# --- toolhead --------------------------------------------------------------
class FakeToolhead:
    """manual_move(coord, speed) records ``(list(coord), speed)`` in
    ``moves`` (None entries kept as passed) and updates the position;
    move(newpos, speed) does the same. wait_moves() counts in
    ``wait_count``; dwell(delay) appends to ``dwells``."""

    def __init__(self, position=None):
        self.position = list(position) if position is not None \
            else [0.0, 0.0, 0.0, 0.0]
        self.moves = []
        self.wait_count = 0
        self.dwells = []
        self.homed_axes = "xyz"
        self.last_move_time = 0.0

    def get_position(self):
        return list(self.position)

    def set_position(self, newpos, homing_axes=()):
        self.position = list(newpos)

    def manual_move(self, coord, speed):
        self.moves.append((list(coord), speed))
        for i, v in enumerate(coord):
            if v is not None:
                self.position[i] = v

    def move(self, newpos, speed):
        self.manual_move(newpos, speed)

    def wait_moves(self):
        self.wait_count += 1

    def dwell(self, delay):
        self.dwells.append(delay)
        self.last_move_time += delay

    def get_last_move_time(self):
        return self.last_move_time

    def get_status(self, eventtime):
        return {"homed_axes": self.homed_axes,
                "position": list(self.position)}


# --- save_variables --------------------------------------------------------
class FakeSaveVariables:
    """[save_variables] backed by a dict (no file): ``allVariables``.
    cmd_SAVE_VARIABLE(gcmd) reads gcmd.get("VARIABLE") and gcmd.get("VALUE")
    and parses VALUE as a Python literal like klippy does."""

    def __init__(self, variables=None):
        self.allVariables = dict(variables or {})

    def cmd_SAVE_VARIABLE(self, gcmd):
        varname = gcmd.get("VARIABLE")
        value = gcmd.get("VALUE")
        try:
            value = ast.literal_eval(value)
        except (ValueError, SyntaxError):
            raise command_error("Unable to parse '%s' as a literal"
                                % (value,))
        newvars = dict(self.allVariables)
        newvars[varname] = value
        self.allVariables = newvars

    def get_status(self, eventtime):
        return {"variables": self.allVariables}
