"""The installer on a Klipper host (a Pi with mainline Klipper, systemd):
the udev rule, the units running the checkout, moonraker.asvc, a dry run,
a second install, uninstall, check; and the helper target."""
import json
import os
import pwd
import unittest

import installbase
from installbase import REPO

INCLUDE = "[include freethebeam/freethebeam.cfg]"
RULE = "/etc/udev/rules.d/60-creality-lidar.rules"
DIRECT = "/etc/systemd/system/lidar-direct.service"
HELPER = "/etc/systemd/system/lidar-helper.service"
ASVC = "/home/pi/printer_data/moonraker.asvc"


class Host(installbase.Base):
    KIND = "pi"

    def install(self, *args, **kw):
        code = self.run_cli("install", "--yes", *args, **kw)
        self.assertEqual(code, 0, self.text())
        return code

    def user(self):
        return pwd.getpwuid(os.stat(self.real("/home/pi/printer_data"))
                            .st_uid).pw_name

    def test_host_install(self):
        self.install()
        rule = self.read(RULE)
        self.assertIn('ATTRS{serial}=="5A1F012345"', rule)
        self.assertNotIn("MODULE_SERIAL", rule)
        direct = self.read(DIRECT)
        self.assertIn("\nExecStart=/usr/bin/python3 -B %s/driver/"
                      "lidar-direct.py --socket /tmp/ai_server_uds\n"
                      % (REPO,), direct)
        self.assertIn("\nUser=%s\n" % (self.user(),), direct)
        self.assertNotIn("KLIPPER_USER", direct)
        self.assertNotIn("/opt/freethebeam", direct)
        helper = self.read(HELPER)
        self.assertIn("\nEnvironment=PYTHONPATH=%s/klipper\nExecStart="
                      "/usr/bin/python3 %s/helper/lidar_service.py --socket"
                      " /tmp/ai_server_uds --listen 127.0.0.1:7132 --allow"
                      " 127.0.0.1 --data /var/lib/lidar-helper\n"
                      % (REPO, REPO), helper)
        asvc = self.read(ASVC).splitlines()
        self.assertEqual(asvc.count("lidar-direct"), 1)
        self.assertEqual(asvc.count("lidar-helper"), 1)
        self.assertTrue(os.path.isdir(self.real("/var/lib/lidar-helper")))
        calls = self.calls()
        for c in ("udevadm control --reload",
                  "udevadm trigger --subsystem-match=tty",
                  "chown -R %s /var/lib/lidar-helper" % (self.user(),),
                  "systemctl daemon-reload",
                  "systemctl enable lidar-direct",
                  "systemctl restart lidar-direct",
                  "systemctl enable lidar-helper",
                  "systemctl restart lidar-helper",
                  "systemctl restart klipper"):
            self.assertIn(c, calls)
        # the units start after daemon-reload, Klipper after them
        self.assertLess(calls.index("systemctl daemon-reload"),
                        calls.index("systemctl enable lidar-direct"))
        self.assertLess(calls.index("systemctl restart lidar-helper"),
                        calls.index("systemctl restart klipper"))
        for f in ("lidar.py", "lidar_checks.py", "filament_store.py"):
            self.assertEqual(os.readlink(self.real(self.plugins + "/" + f)),
                             os.path.join(REPO, "klipper", f))
            self.assertIn("klippy/extras/" + f,
                          self.read(self.exclude).splitlines())
        self.assertEqual(self.read(self.cfg + "/printer.cfg").count(INCLUDE),
                         1)
        st = self.state()
        self.assertEqual(st["target"], "host")
        self.assertEqual(st["answers"]["driver_serial"], "5A1F012345")
        self.assertEqual(self.mr.scripts, ["LIDAR_STATUS",
                                           "LIDAR_SETUP_CHECK"])
        # not a K1 Max: no webcam unless asked for
        self.assertEqual(self.mr.cams, {})
        # where each hook line goes
        self.assertIn("_LIDAR_PRINT_START", self.text())

    def test_host_webcam(self):
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"webcam": True}, f)
        self.install("--answers", answers)
        # mainline Klipper has no virtual pins: the camera has no switch
        self.assertIn("lidar-direct.py --socket /tmp/ai_server_uds"
                      " --camera-port 8081 --camera-switch none\n",
                      self.read(DIRECT))
        self.assertIn("LiDAR", self.mr.cams)

    def test_host_dry_run_changes_nothing(self):
        before = self.snap()
        code = self.run_cli("install", "--yes", "--dry-run")
        self.assertEqual(code, 0, self.text())
        self.assertEqual(self.snap(), before)
        self.assertEqual(self.calls(), [])
        self.assertEqual(self.mr.scripts, [])
        t = self.text()
        self.assertIn("would write %s" % (DIRECT,), t)
        self.assertIn("would run systemctl enable lidar-direct", t)
        self.assertIn("would make /var/lib/lidar-helper/", t)

    def test_host_install_twice_no_dupes(self):
        self.install()
        self.install()
        asvc = self.read(ASVC).splitlines()
        self.assertEqual(asvc.count("lidar-direct"), 1)
        self.assertEqual(asvc.count("lidar-helper"), 1)
        ex = self.read(self.exclude).splitlines()
        for f in ("lidar.py", "lidar_checks.py", "filament_store.py"):
            self.assertEqual(ex.count("klippy/extras/" + f), 1)
        self.assertEqual(self.read(self.cfg + "/printer.cfg").count(INCLUDE),
                         1)
        self.assertNotIn("kept", self.text())

    def test_host_uninstall_restores(self):
        before = self.snap()
        self.install()
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)
        calls = self.calls()
        self.assertIn("systemctl disable --now lidar-direct", calls)
        self.assertIn("systemctl disable --now lidar-helper", calls)
        # systemd and udev read the files again once they are gone
        self.assertEqual(calls[-4:-1], [
            "systemctl daemon-reload", "udevadm control --reload",
            "udevadm trigger --subsystem-match=tty"])
        self.assertEqual(calls[-1], "systemctl restart klipper")

    def test_host_helper_answer_changed(self):
        # same_host, then none: the helper unit goes, uninstall still
        # gives the tree back
        before = self.snap()
        self.install()
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "none"}, f)
        self.install("--answers", answers)
        self.assertFalse(os.path.exists(self.real(HELPER)))
        self.assertNotIn("lidar-helper", self.read(ASVC).splitlines())
        self.assertIn("systemctl disable --now lidar-helper", self.calls())
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_host_unit_failure_then_uninstall(self):
        before = self.snap()
        self.fail_tool("systemctl")
        self.assertEqual(self.run_cli("install", "--yes"), 2)
        self.assertIn("sh install.sh uninstall", self.text())
        self.fail_tool("systemctl", 0)
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_host_check(self):
        self.install()
        self.put("/tmp/ai_server_uds", "")
        self.assertEqual(self.run_cli("check"), 0, self.text())
        self.assertIn("[ok] lidar-direct", self.text())
        self.assertIn("[ok] lidar-helper", self.text())
        self.fail_tool("systemctl", 3)
        self.assertEqual(self.run_cli("check"), 1)
        self.assertIn("[--] lidar-direct", self.text())

    def test_host_instance_default(self):
        self.put("/home/pi/printer_2_data/config/printer.cfg", "[printer]\n")
        self.assertEqual(self.run_cli("install", "--yes"), 1)
        self.assertIn("--instance", self.text())
        self.install("--instance", "default")
        self.assertTrue(os.path.exists(self.real(self.ftb + "/install.json")))

    def test_host_no_module_needs_serial(self):
        import shutil
        shutil.rmtree(self.real("/sys"))
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes"), 1)
        self.assertIn("driver_serial", self.text())
        self.assertEqual(self.snap(), before)

    def test_host_without_systemd_refused(self):
        import shutil
        shutil.rmtree(self.real("/etc/systemd"))
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes"), 1)
        self.assertIn("systemd", self.text())
        self.assertEqual(self.snap(), before)

    def test_upgrade_takes_no_answers(self):
        self.install()
        after = self.snap()
        self.assertEqual(self.run_cli("upgrade", "--preset", "ender3v3se"),
                         1)
        self.assertIn("saved answers", self.text())
        self.assertEqual(self.snap(), after)


class Helper(installbase.Base):
    KIND = "pi"

    def test_helper_dry_run(self):
        code = self.run_cli("helper", "192.168.1.34", "--dry-run")
        self.assertEqual(code, 0, self.text())
        self.assertIn("would run sh %s/helper/install.sh 192.168.1.34"
                      % (REPO,), self.text())
        self.assertEqual(self.calls(), [])

    def test_helper_runs_its_install_sh(self):
        self.assertEqual(self.run_cli("helper", "192.168.1.34"), 0, self.text())
        self.assertEqual(self.calls(), ["sh %s/helper/install.sh 192.168.1.34"
                                        % (REPO,)])

    def test_helper_bad_ip_refused(self):
        self.assertEqual(self.run_cli("helper", "192.168.1.34;reboot"), 1)
        self.assertEqual(self.calls(), [])

    def test_helper_needs_systemd(self):
        import shutil
        shutil.rmtree(self.real("/etc/systemd"))
        self.assertEqual(self.run_cli("helper", "192.168.1.34"), 1)
        self.assertIn("systemd", self.text())
        self.assertEqual(self.calls(), [])


if __name__ == "__main__":
    unittest.main()
