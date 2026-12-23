"""helper/lidar-bridge.py survives accept() and socket option errors (L6);
k1max/lidar-start.sh keeps it running in a supervisor loop. Ported from the
development K1 Max's tests (2026-12-21; there the addresses come from a
network file, here from k1max/helper-ip). Run from the repo root:

    python3 -m unittest discover -s helper/tests -p 'test_bridge.py'
"""
import contextlib
import errno
import importlib.util
import io
import os
import re
import shutil
import subprocess
import tempfile
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))


def _load(rel, name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(ROOT, rel))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


class TestBridge(unittest.TestCase):
    def setUp(self):
        self.br = _load("helper/lidar-bridge.py", "lidar_bridge_t")
        self.slept = []
        self.br.time = types.SimpleNamespace(sleep=self.slept.append)

    def test_bridge_args(self):
        self.assertEqual(
            self.br.parse_args(["--bind", "192.0.2.2", "7130", "192.0.2.1"]),
            ("192.0.2.2", 7130, {"192.0.2.1"}))
        self.assertEqual(self.br.parse_args(["7130", "a", "b"]),
                         ("0.0.0.0", 7130, {"a", "b"}))

    def test_bridge_args_bad(self):
        for argv in ([], ["7130"], ["--bind"], ["x", "a"]):
            with contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit, msg=argv):
                    self.br.parse_args(argv)

    def test_bridge_accept_error_survives(self):
        class Srv:
            def accept(self):
                raise OSError(errno.ECONNABORTED, "aborted")
        self.br.log = lambda msg: None
        self.assertIsNone(self.br.accept_one(Srv()))
        self.assertEqual(self.slept, [1.0])

    def test_bridge_refuses_other_clients(self):
        closed = []

        class Conn:
            def close(self):
                closed.append(True)

        class Srv:
            def accept(self):
                return Conn(), ("192.0.2.9", 5)
        self.assertIsNone(self.br.accept_one(Srv(), {"192.0.2.1"}))
        self.assertEqual(closed, [True])

    def test_bridge_setsockopt_error_survives(self):
        closed = []

        class Conn:
            def setsockopt(self, *a):
                raise OSError(errno.EINVAL, "bad")

            def close(self):
                closed.append(True)

        class Srv:
            def accept(self):
                return Conn(), ("192.0.2.1", 5)
        self.br.log = lambda msg: None
        self.assertIsNone(self.br.accept_one(Srv()))
        self.assertEqual(closed, [True])

    def test_bridge_import_has_no_side_effects(self):
        self.assertIn('if __name__ == "__main__":',
                      _read("helper/lidar-bridge.py"))


class TestStartScript(unittest.TestCase):
    def test_bridge_supervised(self):
        src = _read("k1max/lidar-start.sh")
        self.assertIn("touch /tmp/lidar-bridge.run", src)
        self.assertIn('lidar-bridge.py" "$2" $3', src)
        i = src.index("rm -f /tmp/lidar-bridge.run")
        self.assertLess(i, src.index("stop lidar-bridge.py"))

    def test_no_fixed_addresses(self):
        src = _read("k1max/lidar-start.sh")
        self.assertIsNone(re.search(
            r"\b\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}\b",
            "\n".join(l for l in src.splitlines() if "127.0.0.1" not in l)))

    def test_lib_mode_defines_functions_only(self):
        tmp = tempfile.mkdtemp(prefix="lidar_start_")
        self.addCleanup(shutil.rmtree, tmp, True)
        script = ('LIDAR_START_LIB=1; . "$1"; type supervisor_pids'
                  ' > /dev/null && echo defined')
        r = subprocess.run(
            ["sh", "-c", script, "sh",
             os.path.join(ROOT, "k1max", "lidar-start.sh")],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            universal_newlines=True, timeout=30, cwd=tmp)
        self.assertEqual((r.returncode, r.stdout.strip()), (0, "defined"))

    def test_scripts_parse(self):
        for rel in ("k1max/lidar-start.sh", "helper/install.sh",
                    "host/install.sh"):
            r = subprocess.run(["sh", "-n", os.path.join(ROOT, rel)],
                               stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT,
                               universal_newlines=True)
            self.assertEqual(r.returncode, 0, rel + r.stdout)


if __name__ == "__main__":
    unittest.main()
