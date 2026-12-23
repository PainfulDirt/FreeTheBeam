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
UPDATE = "/etc/systemd/system/freethebeam.service"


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

    def test_host_module_swapped_upgrade_takes_the_new_one(self):
        self.install()
        with open(self.real("/sys/bus/usb/devices/1-1/serial"), "w") as f:
            f.write("NEWMODULE99\n")
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertIn('ATTRS{serial}=="NEWMODULE99"', self.read(RULE))
        self.assertIn("module serial: saved 5A1F012345, found NEWMODULE99:"
                      " using NEWMODULE99", self.text())
        self.assertEqual(self.state()["answers"]["driver_serial"],
                         "NEWMODULE99")
        # a given serial that isn't plugged in: refused, nothing changed
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"driver_serial": "5A1F012345"}, f)
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes", "--answers",
                                      answers), 1)
        self.assertIn("NEWMODULE99", self.text())
        self.assertEqual(self.snap(), before)

    def modules(self, *serials):
        """The CH343 devices plugged in now: these serials."""
        import shutil
        shutil.rmtree(self.real("/sys/bus/usb/devices"))
        for i, sn in enumerate(serials):
            d = "/sys/bus/usb/devices/1-%d/" % (i + 1,)
            for k, v in (("idVendor", "1a86"), ("idProduct", "55d3"),
                         ("serial", sn)):
                self.put(d + k, v + "\n")

    def test_host_two_modules_saved_serial_gone(self):
        # neither is the saved one: upgrade and --yes refuse (no stale
        # rule); interactive, the modules found are the choices
        self.install()
        self.modules("BBB", "CCC")
        before = self.snap()
        for args in (("upgrade",), ("install", "--yes")):
            with self.subTest(args=args):
                self.assertEqual(self.run_cli(*args), 1, self.text())
                self.assertIn("BBB, CCC", self.text())
                self.assertIn("driver_serial", self.text())
                self.assertEqual(self.snap(), before)

        def enter(p=""):
            return "CCC" if "serial" in p else ""
        self.assertEqual(self.run_cli("install", inp=enter), 0, self.text())
        self.assertIn('ATTRS{serial}=="CCC"', self.read(RULE))
        # CCC is plugged in: upgrade keeps it
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertIn('ATTRS{serial}=="CCC"', self.read(RULE))

    def test_host_no_module_found_saved_serial_kept(self):
        self.install()
        self.modules()
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertIn('ATTRS{serial}=="5A1F012345"', self.read(RULE))

    def test_host_uninstall_refused_while_printing(self):
        self.install()
        after = self.snap()
        n = len(self.calls())
        for state in ("printing", "paused"):
            self.mr.print_state = state
            for args in (("--yes",), ("--dry-run",), ()):
                with self.subTest(state=state, args=args):
                    code = self.run_cli("uninstall", *args,
                                        inp=lambda p="": "y")
                    self.assertEqual(code, 1, self.text())
                    self.assertIn("printing: run sh install.sh uninstall"
                                  " after the print", self.text())
                    self.assertEqual(self.snap(), after)
                    self.assertEqual(self.calls()[n:], [])
        # Moonraker down: unknown, uninstall goes on
        url, sock = installbase.nobody()
        self.addCleanup(sock.close)
        self.assertEqual(self.run_cli("uninstall", "--yes",
                                      moonraker_url=url), 0, self.text())

    def test_host_our_units_keep_their_undo(self):
        # systemd says our own units are enabled (they are, since the
        # first run): a re-install and an upgrade still take them for
        # ours, and uninstall disables them
        before = self.snap()
        self.install()
        self.fail_tool("systemctl-is-enabled", 0)
        self.install()
        self.assertNotIn("manual install", self.text())
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertNotIn("manual install", self.text())
        # every run's enable has its undo
        for unit in ("lidar-direct", "lidar-helper"):
            undos = [e["undo"] for e in self.state()["record"]
                     if e["op"] == "run" and
                     e["argv"] == ["systemctl", "enable", unit]]
            self.assertEqual(undos, [["systemctl", "disable", "--now",
                                      unit]] * 3)
        n = len(self.calls())
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        calls = self.calls()[n:]
        self.assertIn("systemctl disable --now lidar-direct", calls)
        self.assertIn("systemctl disable --now lidar-helper", calls)
        self.assertNotIn("systemctl restart lidar-direct", calls)
        self.assertEqual(self.snap_without_removed(), before)

    def manual_install(self):
        """What host/install.sh leaves: a [lidar] in printer.cfg, its
        units (enabled) and rule; the snapshot before."""
        self.put(DIRECT, "[Service]\nExecStart=/usr/bin/python3"
                 " /opt/freethebeam/driver/lidar-direct.py\n")
        self.put(HELPER, "[Service]\nExecStart=/usr/bin/python3"
                 " /opt/freethebeam/helper/lidar_service.py\n")
        self.put(RULE, 'SUBSYSTEM=="tty", ATTRS{serial}=="5A1F012345"\n')
        self.fail_tool("systemctl-is-enabled", 0)

    def test_host_manual_install_refused_names_its_pieces(self):
        p = self.cfg + "/printer.cfg"
        self.put(p, self.read(p) + "\n[lidar]\nx_offset: -30\n")
        self.manual_install()
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes"), 1)
        t = self.text()
        self.assertIn("host/install.sh", t)
        self.assertIn("lidar-direct", t)
        self.assertNotIn("lidar-k1max.cfg", t)
        self.assertNotIn("lidar-start.sh", t)
        self.assertEqual(self.snap(), before)

    def test_host_manual_install_replaced_then_back(self):
        # the units of host/install.sh were enabled: uninstall leaves them
        # enabled (their files back) and starts them again
        self.manual_install()
        before = self.snap()
        self.install()
        self.assertIn("replacing the manual install's lidar-direct.service",
                      self.text())
        self.assertIn("replacing the manual install's lidar-helper.service",
                      self.text())
        self.install()
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)
        calls = self.calls()
        self.assertNotIn("systemctl disable --now lidar-direct", calls)
        self.assertNotIn("systemctl disable --now lidar-helper", calls)
        i = len(calls) - 1 - calls[::-1].index("systemctl daemon-reload")
        self.assertIn("systemctl restart lidar-direct", calls[i:])
        self.assertIn("systemctl restart lidar-helper", calls[i:])

    def test_host_update_unit(self):
        # Moonraker's update manager restarts "freethebeam" after an update
        # (managed_services takes only klipper, moonraker or the entry's own
        # name): a oneshot unit that restarts the driver and the helper
        self.install()
        unit = self.read(UPDATE)
        self.assertIn("\nType=oneshot\n", unit)
        self.assertIn("\nExecStart=/bin/systemctl try-restart"
                      " lidar-direct.service lidar-helper.service\n", unit)
        self.assertEqual(self.read(ASVC).splitlines().count("freethebeam"), 1)
        self.install()
        self.assertEqual(self.read(ASVC).splitlines().count("freethebeam"), 1)
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertFalse(os.path.exists(self.real(UPDATE)))
        self.assertNotIn("freethebeam", self.read(ASVC).splitlines())

    def test_host_update_unit_without_helper(self):
        # try-restart of a unit that isn't there fails: only ours
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "none"}, f)
        self.install("--answers", answers)
        self.assertIn("\nExecStart=/bin/systemctl try-restart"
                      " lidar-direct.service\n", self.read(UPDATE))

    def test_host_moonraker_restarted_when_its_config_changes(self):
        # Moonraker reads its config only when it starts: the update
        # manager entry needs a restart of Moonraker (its own API)
        self.install()
        self.assertEqual(self.mr.server_restarts, 1)
        self.assertIn("restarting Moonraker", self.text())
        self.install()          # nothing changed: no restart
        self.assertEqual(self.mr.server_restarts, 1)
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.mr.server_restarts, 2)

    def test_host_moonraker_not_restarted_while_printing(self):
        self.mr.print_state = "printing"
        self.install()
        self.assertEqual(self.mr.server_restarts, 0)
        self.assertIn("restart Moonraker after the print", self.text())

    def test_host_moonraker_not_restarted_with_no_restart(self):
        self.install("--no-restart")
        self.assertEqual(self.mr.server_restarts, 0)
        self.assertIn("restart Moonraker", self.text())

    def test_host_printing_driver_not_restarted(self):
        self.mr.print_state = "printing"
        self.install()
        calls = self.calls()
        self.assertIn("systemctl enable lidar-direct", calls)
        self.assertNotIn("systemctl restart lidar-direct", calls)
        self.assertNotIn("systemctl restart lidar-helper", calls)
        self.assertNotIn("systemctl restart klipper", calls)
        self.assertIn("printing: restart the driver after the print (sudo"
                      " systemctl restart lidar-direct lidar-helper)",
                      self.text())

    def test_host_printing_no_udev_trigger(self):
        # the trigger runs the rules of every tty again (the printer's MCU
        # too): not under a print; the rules are read again all the same
        self.mr.print_state = "printing"
        self.install()
        calls = self.calls()
        self.assertIn("udevadm control --reload", calls)
        self.assertEqual([c for c in calls if c.startswith(
            "udevadm trigger")], [])
        self.assertIn("printing: replug the LiDAR's USB cable or run `sudo"
                      " udevadm trigger --subsystem-match=tty` after the"
                      " print", self.text())
        # idle: the trigger runs
        self.mr.print_state = "standby"
        self.install()
        self.assertIn("udevadm trigger --subsystem-match=tty", self.calls())

    def test_host_paused_driver_not_restarted(self):
        self.mr.print_state = "paused"
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "none"}, f)
        self.install("--answers", answers)
        self.assertNotIn("systemctl restart lidar-direct", self.calls())
        self.assertIn("(sudo systemctl restart lidar-direct)", self.text())

    def test_host_moonraker_unknown_driver_restarted(self):
        url, sock = installbase.nobody()
        self.addCleanup(sock.close)
        self.install(moonraker_url=url)
        self.assertIn("systemctl restart lidar-direct", self.calls())

    def test_host_repo_path_with_a_space_refused(self):
        import shutil
        d = os.path.join(self.tmp, "my checkout")
        shutil.copytree(os.path.join(REPO, "host"), os.path.join(d, "host"))
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes", "--repo", d), 1)
        self.assertIn("'%s'" % (d,), self.text())
        self.assertIn("space", self.text())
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

    def test_helper_host_name_refused(self):
        # the helper service lets in only the K1's address (the peer's
        # IPv4 address, it listens on IPv4 only): a name, or an IPv6
        # address, would never match
        for name in ("k1max.local", "k1max", "10.0.1", "fd00::34"):
            with self.subTest(name=name):
                self.assertEqual(self.run_cli("helper", name), 1)
                t = self.text()
                self.assertIn("refused: %r" % (name,), t)
                self.assertIn("IP address", t)
                self.assertNotIn("or host name", t)
                self.assertNotIn("or a host name", t)
                self.assertEqual(self.calls(), [])

    def test_helper_needs_systemd(self):
        import shutil
        shutil.rmtree(self.real("/etc/systemd"))
        self.assertEqual(self.run_cli("helper", "192.168.1.34"), 1)
        self.assertIn("systemd", self.text())
        self.assertEqual(self.calls(), [])


if __name__ == "__main__":
    unittest.main()
