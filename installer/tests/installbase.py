"""What the install tests share: a fake Moonraker on 127.0.0.1 (http.server
in a thread) that notices the fake Klipper restart, recorder scripts in
place of the system's tools, and a TestCase that runs the CLI
(installer/ftb_install.py main()) on a fake root with them."""
import json
import os
import shlex
import shutil
import socket
import sys
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest import mock
from urllib.parse import parse_qs, urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import fakeroot  # noqa: E402
import ftb_install  # noqa: E402
from ftb import moonraker  # noqa: E402

SETUP_OK = ("LiDAR setup (FreeTheBeam 0.7.0):\n  [ok] driver: answers\n"
            "  [ok] offsets: measured\nall set")
SETUP_MISSING = ("LiDAR setup (FreeTheBeam 0.7.0):\n  [ok] driver: answers\n"
                 "  [--] offsets: not measured (LIDAR_OFFSET_CALIBRATION)\n"
                 "missing: offsets")

# a tool: appends its name and arguments to <dir>/calls.log, exits with
# the number in <dir>/<name>-<first argument>.exit, else <dir>/<name>.exit
# (0 without either)
RECORDER = """import os, sys
d, name = sys.argv[1], sys.argv[2]
with open(os.path.join(d, "calls.log"), "a") as f:
    f.write(" ".join([name] + sys.argv[3:]) + "\\n")
base = os.path.basename(name)
code = 0
for n in ([base + "-" + sys.argv[3]] if len(sys.argv) > 3 else []) + [base]:
    try:
        with open(os.path.join(d, n + ".exit")) as f:
            code = int(f.read())
        break
    except OSError:
        pass
sys.exit(code)
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def error(self, code, message):
        self.reply({"error": {"code": code, "message": message}}, code)

    def do_GET(self):
        s = self.server.fake
        u = urlsplit(self.path)
        if u.path == "/server/info":
            return self.reply({"result": {"klippy_state": s.klippy_state()}})
        if u.path == "/printer/objects/query":
            return self.reply({"result": {"status": {
                "print_stats": {"state": s.print_state}}}})
        if u.path == "/server/gcode_store":
            return self.reply({"result": {"gcode_store": s.store[-200:]}})
        if u.path == "/server/webcams/list":
            return self.reply({"result": {"webcams": list(s.cams.values())}})
        self.error(404, "Not Found")

    def do_POST(self):
        s = self.server.fake
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        if self.path == "/printer/gcode/script":
            script = body["script"]
            s.scripts.append(script)
            s.clock += 1
            s.store.append({"message": script, "time": s.clock,
                            "type": "command"})
            if script in s.errors:
                return self.error(400, s.errors[script])
            for line in s.answers.get(script, ["%s: ok" % (script,)]):
                # (an error line as Klipper's: "!! ", not "// ")
                if not line.startswith("!! "):
                    line = "// " + line.replace("\n", "\n// ")
                s.store.append({"message": line, "time": s.clock,
                                "type": "response"})
            return self.reply({"result": "ok"})
        if self.path == "/server/restart":
            s.server_restarts += 1
            return self.reply({"result": "ok"})
        if self.path == "/server/webcams/item":
            s.cams[body["name"]] = body
            return self.reply({"result": {"webcam": body}})
        self.error(404, "Not Found")

    def do_DELETE(self):
        s = self.server.fake
        u = urlsplit(self.path)
        name = parse_qs(u.query).get("name", [None])[0]
        if u.path == "/server/webcams/item" and name in s.cams:
            return self.reply({"result": {"webcam": s.cams.pop(name)}})
        self.error(404, "Webcam %s not found" % (name,))


class FakeMoonraker:
    """A Moonraker whose Klipper is "startup" once after each new line of
    the restart log that names the restart (the fake restart command)."""

    def __init__(self):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.fake = self
        self.url = "http://127.0.0.1:%d" % (self.server.server_address[1],)
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       args=(0.05,), daemon=True)
        self.thread.start()
        self.print_state = "standby"
        self.scripts = []
        self.store = []
        self.cams = {}
        self.answers = {"LIDAR_SETUP_CHECK": [SETUP_OK]}
        self.errors = {}
        self.clock = 1000.0
        self.restart_log = None      # (path, the line of a restart)
        self.restarts = 0
        self.server_restarts = 0     # POST /server/restart (Moonraker itself)
        self.lock = threading.Lock()

    def klippy_state(self):
        if self.restart_log is None:
            return "ready"
        path, want = self.restart_log
        with self.lock:
            try:
                with open(path) as f:
                    n = sum(1 for ln in f if ln.strip() == want)
            except OSError:
                n = 0
            if n > self.restarts:
                self.restarts = n
                return "startup"
        return "ready"

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()


def nobody():
    """(a URL nothing answers at, the socket to close)"""
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    return "http://127.0.0.1:%d" % (sock.getsockname()[1],), sock


class Base(unittest.TestCase):
    KIND = "k1"
    EXTRA = None
    # the tools every run gets: each one a recorder
    TOOLS = ("sh", "systemctl", "udevadm", "chown",
             "/etc/init.d/S55klipper_service")

    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root, True)
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, True)
        if self.KIND == "k1":
            fakeroot.k1(self.root, self.EXTRA)
            self.cfg = "/usr/data/printer_data/config"
            self.plugins = "/usr/data/klipper/klippy/plugins"
            self.exclude = "/usr/data/klipper/.git/info/exclude"
        elif self.KIND == "pi":
            fakeroot.pi(self.root, self.EXTRA)
            self.cfg = "/home/pi/printer_data/config"
            self.plugins = "/home/pi/klipper/klippy/extras"
            self.exclude = "/home/pi/klipper/.git/info/exclude"
        else:
            # the test builds its own tree
            self.cfg = self.plugins = self.exclude = "/nowhere"
        self.ftb = self.cfg + "/freethebeam"
        self.rec = os.path.join(self.tmp, "recorder.py")
        with open(self.rec, "w") as f:
            f.write(RECORDER)
        # a fresh machine: no unit of ours is enabled yet
        self.fail_tool("systemctl-is-enabled")
        self.mr = FakeMoonraker()
        self.addCleanup(self.mr.close)
        # the fake never goes away when it restarts itself: don't wait for it
        old = moonraker.Moonraker.RESTART_DOWN
        moonraker.Moonraker.RESTART_DOWN = 0.0
        self.addCleanup(setattr, moonraker.Moonraker, "RESTART_DOWN", old)
        self.mr.restart_log = (self.log(), "/etc/init.d/S55klipper_service"
                               " restart" if self.KIND == "k1"
                               else "systemctl restart klipper")
        # the camera's address: never this machine's real one
        p = mock.patch.object(moonraker, "local_ip",
                              return_value="192.0.2.10")
        p.start()
        self.addCleanup(p.stop)
        self.lines = []

    def log(self):
        return os.path.join(self.tmp, "calls.log")

    def calls(self):
        try:
            with open(self.log()) as f:
                return f.read().splitlines()
        except OSError:
            return []

    def fail_tool(self, tool, code=1):
        """tool ("name", or "name-subcommand") exits with code from now
        on"""
        with open(os.path.join(self.tmp, os.path.basename(tool) + ".exit"),
                  "w") as f:
            f.write(str(code))

    def tools(self):
        out = []
        for t in self.TOOLS:
            out += ["--tool", "%s=%s %s %s %s" % (
                t, shlex.quote(sys.executable), shlex.quote(self.rec),
                shlex.quote(self.tmp), shlex.quote(t))]
        return out

    def run_cli(self, *args, inp=None, moonraker_url=None):
        """main()'s exit code; what it printed is in self.lines (and
        self.text())."""
        argv = list(args) + ["--root", self.root, "--moonraker",
                             moonraker_url or self.mr.url] + self.tools()
        if self.KIND == "pi":
            argv += ["--home", "/home/pi"]

        def no_input(prompt=""):
            raise AssertionError("asked: " + prompt)
        self.lines = []
        return ftb_install.main(argv, inp=inp or no_input,
                                out=self.lines.append)

    def text(self):
        return "\n".join(str(x) for x in self.lines)

    def real(self, p):
        return os.path.join(self.root, p.lstrip("/"))

    def read(self, p):
        with open(self.real(p)) as f:
            return f.read()

    def put(self, p, text):
        r = self.real(p)
        os.makedirs(os.path.dirname(r), exist_ok=True)
        with open(r, "w") as f:
            f.write(text)

    def state(self):
        with open(self.real(self.ftb + "/install.json")) as f:
            return json.load(f)

    def snap(self):
        return fakeroot.snapshot(self.root)

    def checkout_in_root(self, target="/usr/data/FreeTheBeam"):
        """A copy of what the installer reads from the checkout, at target
        in the fake root (so a file in it is on the target); its real
        path, for --repo."""
        real = self.real(target)
        for rel in ("klipper/lidar.py", "klipper/lidar_checks.py",
                    "klipper/filament_store.py", "klipper/lidar.example.cfg",
                    "k1max/lidar-k1max.cfg", "k1max/lidar-start.sh",
                    "host/lidar-direct.service", "host/lidar-helper.service",
                    "host/60-creality-lidar.rules", "helper/install.sh"):
            os.makedirs(os.path.dirname(os.path.join(real, rel)),
                        exist_ok=True)
            shutil.copy(os.path.join(REPO, rel), os.path.join(real, rel))
        return real

    def snap_without_removed(self):
        """The tree without the freethebeam.removed-* folders (the backups
        and install.json went there)."""
        cfg = os.path.relpath(self.real(self.cfg), self.root)
        return {k: v for k, v in self.snap().items()
                if not k.startswith(cfg + "/freethebeam.removed-")}
