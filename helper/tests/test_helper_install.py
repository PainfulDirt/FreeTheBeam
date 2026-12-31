"""helper/install.sh and helper/k1-lidar.service: the service runs as an
unprivileged user, hardened, and only the printer may connect (L5, L4).
Ported from the development K1 Max's tests (2026-12-21; there the addresses
come from a network file, here from install.sh's PRINTER_IP). Run from the
repo root:

    python3 -m unittest discover -s helper/tests -p 'test_helper_install.py'
"""
import os
import re
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))


def _read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


class TestUnit(unittest.TestCase):
    def test_unit_hardened(self):
        unit = _read("helper/k1-lidar.service")
        lines = [l.strip() for l in unit.splitlines()]
        for want in ("User=k1lidar", "Group=k1lidar",
                     "StateDirectory=k1-lidar", "StateDirectoryMode=0750",
                     "NoNewPrivileges=yes", "ProtectSystem=strict",
                     "ProtectHome=yes", "PrivateTmp=yes",
                     "ReadWritePaths=/var/lib/k1-lidar",
                     "Environment=PYTHONDONTWRITEBYTECODE=1",
                     "OOMScoreAdjust=-500", "Restart=always"):
            self.assertIn(want, lines, want)

    def test_unit_allows_only_the_printer(self):
        unit = _read("helper/k1-lidar.service")
        start = [l for l in unit.splitlines()
                 if l.startswith("ExecStart=")][0]
        self.assertIn("--printer PRINTER_IP:7130", start)
        self.assertIn("--allow PRINTER_IP", start)
        self.assertNotIn("--allow-any", start)
        # no addresses of one setup
        self.assertIsNone(re.search(r"\b\d+\.\d+\.\d+\.\d+\b",
                                    start.replace("0.0.0.0", "")))


class TestInstall(unittest.TestCase):
    def test_install_user_and_files(self):
        sh = _read("helper/install.sh")
        self.assertIn("useradd --system", sh)
        self.assertIn("chown -R k1lidar:k1lidar /var/lib/k1-lidar", sh)
        self.assertIn("chmod 0750 /var/lib/k1-lidar", sh)
        self.assertIn("lidar_checks.py", sh)
        self.assertIn('sed "s/PRINTER_IP/$1/g"', sh)


    def test_install_checks_every_module(self):
        # the check loop after the copy names lidar_trend.py too (the trend
        # page renderer the service imports)
        sh = _read("helper/install.sh")
        i = sh.index("for m in ")
        loop = sh[i:sh.index("; do", i)].replace("\\\n", " ").split()
        for m in ("lidar.py", "lidar_checks.py", "lidar_service.py",
                  "lidar_camera.py", "lidar_pa_flow.py", "lidar_bands.py",
                  "lidar_trend.py", "lidar_xycheck.py"):
            self.assertIn(m, loop, m)


class TestOtherStarts(unittest.TestCase):
    """Every way the service is started passes --allow (it refuses to
    start without it)."""

    def test_starts_pass_allow(self):
        for rel in ("helper/k1-lidar.service", "host/lidar-helper.service",
                    "k1max/lidar-start.sh"):
            text = _read(rel)
            # the command that starts it (the script name, then options)
            i = text.index("lidar_service.py --")
            self.assertIn("--allow ", text[i:i + 300], rel)


if __name__ == "__main__":
    unittest.main()
