"""Fakes for the plugin tests on klippy_stub.py (ported from the
development K1 Max's tests, 2026-12-21; the part the filament_store tests
use). Helpers only, no TestCase. Python 3.7 compatible, stdlib only.

    load(name) -> module            klipper/<name>.py through load_plugin
    FakeGCmd(params, gcode)         klippy's GCodeCommand
    ScriptedGCode()                 a FakeGCode that runs scripts line by line
    FakePrintStats, FakeStartReport (an optional start_report plugin)
"""
import sys

from klippy_stub import FakeGCode, command_error, load_plugin

_SENTINEL = object()


def load(name):
    """klipper/<name>.py, loaded fresh; registered in sys.modules."""
    mod = load_plugin("klipper/%s.py" % (name,))
    if sys.modules.get(mod.__name__) is not mod:
        sys.modules[mod.__name__] = mod
    return mod


# --- gcode -----------------------------------------------------------------
class FakeGCmd:
    """klippy's GCodeCommand. ``params`` maps upper-case names to strings
    (other values are converted with str()). Responses go to
    ``gcode.responses``."""

    error = command_error

    def __init__(self, params=None, gcode=None):
        self.params = dict((str(k).upper(), v if isinstance(v, str) else
                            str(v)) for k, v in (params or {}).items())
        self.gcode = gcode if gcode is not None else FakeGCode()

    def get_command_parameters(self):
        return dict(self.params)

    def get_commandline(self):
        return " ".join("%s=%s" % kv for kv in sorted(self.params.items()))

    def respond_info(self, msg, log=True):
        self.gcode.responses.append(msg)

    def respond_raw(self, msg):
        self.gcode.responses.append(msg)

    def get(self, name, default=_SENTINEL, parser=str, minval=None,
            maxval=None, above=None, below=None):
        value = self.params.get(name)
        if value is None:
            if default is _SENTINEL:
                raise self.error("Error on '%s': missing %s" % (name, name))
            return default
        try:
            value = parser(value)
        except (TypeError, ValueError):
            raise self.error("Error on '%s': unable to parse %s"
                             % (name, self.params[name]))
        if minval is not None and value < minval:
            raise self.error("Error on '%s': %s must have minimum of %s"
                             % (name, name, minval))
        if maxval is not None and value > maxval:
            raise self.error("Error on '%s': %s must have maximum of %s"
                             % (name, name, maxval))
        if above is not None and value <= above:
            raise self.error("Error on '%s': %s must be above %s"
                             % (name, name, above))
        if below is not None and value >= below:
            raise self.error("Error on '%s': %s must be below %s"
                             % (name, name, below))
        return value

    def get_int(self, name, default=_SENTINEL, minval=None, maxval=None):
        return self.get(name, default, parser=int, minval=minval,
                        maxval=maxval)

    def get_float(self, name, default=_SENTINEL, minval=None, maxval=None,
                  above=None, below=None):
        return self.get(name, default, parser=float, minval=minval,
                        maxval=maxval, above=above, below=below)


def _params(line):
    """'G1 X10 Y-2.5 F900' -> {'X': '10', 'Y': '-2.5', 'F': '900'};
    'CMD A=1 B=2' -> {'A': '1', 'B': '2'}."""
    out = {}
    for word in line.split()[1:]:
        if "=" in word:
            k, v = word.split("=", 1)
            out[k.upper()] = v
        elif word:
            out[word[0].upper()] = word[1:]
    return out


class ScriptedGCode(FakeGCode):
    """A FakeGCode that runs scripts line by line:

    - every non-empty line of run_script_from_command goes to ``lines``;
    - G0/G1 update ``xyz`` (G90 absolute by default, G91 relative);
    - ``on(word, fn)`` calls ``fn(line)`` for lines whose first word is
      ``word`` (case-insensitive); a key with a space ("G1 E") matches lines
      starting with it. A handler may raise; the rest of the script is then
      not run, as in klippy;
    - run_script (the async path) only records its lines in ``async_lines``.
    """

    def __init__(self):
        FakeGCode.__init__(self)
        self.lines = []
        self.async_lines = []
        self.handlers = []
        self.xyz = [0.0, 0.0, 0.0]
        self.absolute = True

    def on(self, word, fn):
        self.handlers.append((word.strip().upper(), fn))

    def _matches(self, key, line):
        up = line.upper()
        if " " in key:
            return up.startswith(key)
        return up.split()[0] == key

    def run_script_from_command(self, script):
        FakeGCode.run_script_from_command(self, script)
        for line in script.split("\n"):
            line = line.strip()
            if not line:
                continue
            self.lines.append(line)
            word = line.split()[0].upper()
            if word == "G90":
                self.absolute = True
            elif word == "G91":
                self.absolute = False
            elif word in ("G0", "G1"):
                p = _params(line)
                for i, axis in enumerate("XYZ"):
                    if axis in p:
                        v = float(p[axis])
                        self.xyz[i] = v if self.absolute else self.xyz[i] + v
            for key, fn in list(self.handlers):
                if self._matches(key, line):
                    fn(line)

    def run_script(self, script):
        FakeGCode.run_script(self, script)
        self.async_lines.extend(l.strip() for l in script.split("\n")
                                if l.strip())

    def lines_starting(self, prefix):
        return [l for l in self.lines if l.upper().startswith(prefix.upper())]


# --- status objects ----------------------------------------------------------
class FakePrintStats:
    def __init__(self, state="standby", filename=""):
        self.state = state
        self.filename = filename

    def get_status(self, eventtime=None):
        return {"state": self.state, "filename": self.filename}


class FakeStartReport:
    def __init__(self):
        self.steps = []
        self.bed_stable_since = None

    def step(self, name, **kw):
        self.steps.append((name, kw))
