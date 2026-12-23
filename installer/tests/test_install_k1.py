"""The installer on a K1 with Simple AF (installer/ftb/targets.py through
the CLI, installer/ftb_install.py): install, a second install, upgrade,
uninstall, check, the refusals; and the entry scripts install.sh / get.sh.
Every run is on a fake root, with recorder tools and a fake Moonraker."""
import json
import os
import re
import shutil
import stat
import subprocess
import tempfile
import unittest
from unittest import mock

import installbase
from installbase import REPO
import fakeroot
from ftb import moonraker

INCLUDE = "[include freethebeam/freethebeam.cfg]"
MR_INCLUDE = "[include freethebeam/moonraker.conf]"
PLUGINS = ("lidar.py", "lidar_checks.py", "filament_store.py")
INIT = "/etc/init.d/S57freethebeam"
KLIPPER = "/etc/init.d/S55klipper_service restart"
HAS_GIT = os.path.exists(os.path.join(REPO, ".git"))


def version():
    with open(os.path.join(REPO, "klipper", "lidar.py")) as f:
        return re.search(r'^VERSION = "([^"]+)"', f.read(), re.M).group(1)


class K1(installbase.Base):
    KIND = "k1"

    def install(self, *args, **kw):
        code = self.run_cli("install", "--yes", *args, **kw)
        self.assertEqual(code, 0, self.text())
        return code

    def test_k1_install_yes(self):
        self.install()
        for n in ("freethebeam.cfg", "lidar.cfg", "macros.cfg", "hooks.cfg",
                  "user.cfg", "next-steps.txt", "install.json"):
            self.assertTrue(os.path.isfile(self.real(self.ftb + "/" + n)), n)
        self.assertEqual(os.path.exists(self.real(
            self.ftb + "/moonraker.conf")), HAS_GIT)
        # the record of a run that went through is in install.json only
        self.assertFalse(os.path.exists(self.real(
            self.ftb + "/install-record.json")))
        pc = self.read(self.cfg + "/printer.cfg")
        self.assertEqual(pc.count(INCLUDE), 1)
        self.assertLess(pc.index(INCLUDE), pc.index("#*# <-"))
        for f in PLUGINS:
            self.assertEqual(os.readlink(self.real(self.plugins + "/" + f)),
                             os.path.join(REPO, "klipper", f))
        ex = self.read(self.exclude).splitlines()
        for f in PLUGINS:
            self.assertIn("klippy/plugins/" + f, ex)
        init = self.read(INIT)
        self.assertTrue(init.startswith("#!/bin/sh\n"))
        self.assertIn("start|\"\") %s/k1max/lidar-start.sh > /dev/null"
                      % (REPO,), init)
        self.assertIn("restart|reload) %s/k1max/lidar-start.sh restart"
                      % (REPO,), init)
        self.assertEqual(stat.S_IMODE(os.stat(self.real(INIT)).st_mode),
                         0o755)
        st = self.state()
        self.assertEqual(st["version"], version())
        self.assertEqual(st["target"], "k1")
        self.assertEqual(st["answers"]["printer"], "k1max")
        self.assertEqual(st["answers"]["helper"], "local")
        self.assertEqual(st["answers"]["mesh_max"], [270.0, 265.0])
        self.assertIn(self.ftb + "/lidar.cfg", st["hashes"])
        self.assertTrue(st["record"])
        self.assertTrue(st["saf_mesh_sha"])
        # the driver restarted, Klipper restarted and asked
        calls = self.calls()
        self.assertIn("sh %s restart" % (INIT,), calls)
        self.assertEqual(calls.count(KLIPPER), 1)
        self.assertEqual(self.mr.scripts, ["LIDAR_STATUS",
                                           "LIDAR_SETUP_CHECK"])
        self.assertIn("all set", self.text())
        # the webcam, remembered
        self.assertEqual(self.mr.cams["LiDAR"]["snapshot_url"],
                         "http://192.0.2.10:8081/snapshot")
        self.assertEqual(st["webcam"], "LiDAR")
        if HAS_GIT:
            self.assertEqual(self.read(self.cfg + "/moonraker.conf")
                             .count(MR_INCLUDE), 1)
        # the next steps, and where they are
        self.assertIn("what is left to do", self.text())
        self.assertIn(self.ftb + "/next-steps.txt", self.text())
        self.assertIn("FreeTheBeam %s" % (version(),), self.lines[0])

    def test_k1_install_twice_no_dupes(self):
        self.install()
        first = self.state()
        self.install()
        pc = self.read(self.cfg + "/printer.cfg")
        self.assertEqual(pc.count(INCLUDE), 1)
        ex = self.read(self.exclude).splitlines()
        for f in PLUGINS:
            self.assertEqual(ex.count("klippy/plugins/" + f), 1)
        if HAS_GIT:
            self.assertEqual(self.read(self.cfg + "/moonraker.conf")
                             .count(MR_INCLUDE), 1)
        names = os.listdir(self.real(self.ftb))
        self.assertEqual([n for n in names if n.endswith(".new")], [])
        self.assertNotIn("kept", self.text())
        # the second run changed nothing but restarting the driver
        st = self.state()
        added = st["record"][len(first["record"]):]
        self.assertEqual(st["record"][:len(first["record"])],
                         first["record"])
        self.assertEqual([e["op"] for e in added], ["run"])
        self.assertEqual(self.calls().count(KLIPPER), 2)

    def test_k1_foreign_link_refused(self):
        self.put(self.plugins + "/lidar.py", "# a copy\n")
        os.symlink("/home/someone/other/klipper/lidar_checks.py",
                   self.real(self.plugins + "/lidar_checks.py"))
        before = self.snap()
        code = self.run_cli("install", "--yes")
        self.assertEqual(code, 1, self.text())
        self.assertEqual(self.snap(), before)
        t = self.text()
        self.assertIn(self.plugins + "/lidar.py", t)
        self.assertIn("/home/someone/other/klipper/lidar_checks.py", t)
        self.assertIn("--replace", t)
        self.assertEqual(self.calls(), [])
        self.assertEqual(self.mr.scripts, [])

    def test_k1_replace_then_uninstall_puts_them_back(self):
        self.put(self.plugins + "/lidar.py", "# a copy\n")
        os.symlink("/home/someone/other/klipper/lidar_checks.py",
                   self.real(self.plugins + "/lidar_checks.py"))
        before = self.snap()
        self.install("--replace")
        for f in PLUGINS:
            self.assertEqual(os.readlink(self.real(self.plugins + "/" + f)),
                             os.path.join(REPO, "klipper", f))
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_upgrade_keeps_user_edit(self):
        self.install()
        p = self.ftb + "/lidar.cfg"
        generated = self.read(p)
        self.put(p, generated + "# mine\n")
        code = self.run_cli("upgrade")
        self.assertEqual(code, 0, self.text())
        self.assertEqual(self.read(p), generated + "# mine\n")
        self.assertEqual(self.read(p + ".new"), generated)
        self.assertIn("kept %s" % (p,), self.text())
        # the answers stay; the driver and Klipper restart
        self.assertEqual(self.state()["answers"]["printer"], "k1max")
        self.assertEqual(self.calls().count("sh %s restart" % (INIT,)), 2)
        self.assertEqual(self.calls().count(KLIPPER), 2)

    def test_k1_upgrade_replace(self):
        # upgrade's refusal says to give --replace: then it goes on
        self.install()
        dst = self.real(self.plugins + "/lidar.py")
        foreign = "/home/someone/other/klipper/lidar.py"
        os.remove(dst)
        os.symlink(foreign, dst)
        before = self.snap()
        n = len(self.calls())
        self.assertEqual(self.run_cli("upgrade"), 1, self.text())
        self.assertIn(foreign, self.text())
        self.assertIn("--replace", self.text())
        self.assertEqual(self.snap(), before)
        self.assertEqual(self.calls()[n:], [])
        self.assertEqual(self.run_cli("upgrade", "--replace"), 0,
                         self.text())
        self.assertNotIn("error", self.text())
        for f in PLUGINS:
            self.assertEqual(os.readlink(self.real(self.plugins + "/" + f)),
                             os.path.join(REPO, "klipper", f))
        # uninstall puts the foreign link back
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(os.readlink(dst), foreign)
        for f in PLUGINS[1:]:
            self.assertFalse(os.path.lexists(self.real(
                self.plugins + "/" + f)), f)

    def test_k1_upgrade_not_installed_refused(self):
        before = self.snap()
        self.assertEqual(self.run_cli("upgrade"), 1)
        self.assertIn("not installed by install.sh", self.text())
        self.assertEqual(self.snap(), before)

    def test_k1_uninstall_restores(self):
        before = self.snap()
        self.install()
        code = self.run_cli("uninstall", "--yes")
        self.assertEqual(code, 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)
        cfg = self.real(self.cfg)
        removed = [n for n in os.listdir(cfg)
                   if n.startswith("freethebeam.removed-")]
        self.assertEqual(len(removed), 1)
        kept = os.listdir(os.path.join(cfg, removed[0]))
        for n in ("install.json", "backup"):
            self.assertIn(n, kept)
        # (an unedited user.cfg went with the rest)
        self.assertNotIn("user.cfg", kept)
        self.assertNotIn("your user.cfg", self.text())
        self.assertIn("the backups and install.json are in it", self.text())
        self.assertNotIn("LiDAR", self.mr.cams)
        # Klipper restarted without the plugin; no LiDAR command then
        self.assertEqual(self.calls().count(KLIPPER), 2)
        self.assertEqual(self.mr.scripts, ["LIDAR_STATUS",
                                           "LIDAR_SETUP_CHECK"])
        # nothing to take back any more
        self.assertEqual(self.run_cli("uninstall", "--yes"), 1)

    def test_k1_uninstall_asks(self):
        self.install()
        after = self.snap()
        asked = []

        def no(prompt=""):
            asked.append(prompt)
            return "n"
        self.assertEqual(self.run_cli("uninstall", inp=no), 1)
        self.assertIn("Take FreeTheBeam off this printer? [y/N]", asked[0])
        self.assertEqual(self.snap(), after)
        self.assertEqual(self.run_cli("uninstall", inp=lambda p="": "y"), 0)
        self.assertFalse(os.path.exists(self.real(self.ftb)))

    def test_k1_failed_run_then_uninstall(self):
        before = self.snap()
        self.fail_tool("sh")
        code = self.run_cli("install", "--yes")
        self.assertEqual(code, 2, self.text())
        self.assertIn("sh install.sh uninstall", self.text())
        self.assertFalse(os.path.exists(self.real(
            self.ftb + "/install.json")))
        rec = self.real(self.ftb + "/install-record.json")
        with open(rec) as f:
            done = json.load(f)
        self.assertEqual(done[-1]["argv"], ["sh", INIT, "restart"])
        # Klipper was not restarted after a failed run
        self.assertNotIn(KLIPPER, self.calls())
        # it works again: the history is kept whole
        self.fail_tool("sh", 0)
        self.install()
        self.assertEqual(self.state()["record"][:len(done)], done)
        self.assertFalse(os.path.exists(rec))
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_uninstall_after_failed_first_run(self):
        before = self.snap()
        self.fail_tool("sh")
        self.assertEqual(self.run_cli("install", "--yes"), 2)
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_failed_run_files_are_ours_not_the_users(self):
        # the files a half-way run wrote have no hashes in an install.json:
        # the next run with other answers writes them again (no .new)
        self.fail_tool("sh")
        self.assertEqual(self.run_cli("install", "--yes"), 2)
        self.fail_tool("sh", 0)
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "none", "hooks": False}, f)
        self.install("--answers", answers)
        self.assertNotIn("kept", self.text())
        self.assertNotIn("service:", self.read(self.ftb + "/lidar.cfg"))
        self.assertFalse(os.path.exists(self.real(
            self.ftb + "/lidar.cfg.new")))

    def test_k1_answers_changed(self):
        # hooks and the update manager first on, then off: their files and
        # the moonraker.conf include go; uninstall still gives it all back
        before = self.snap()
        self.install()
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"hooks": False, "update_manager": False,
                       "webcam": False}, f)
        self.install("--answers", answers)
        self.assertFalse(os.path.exists(self.real(self.ftb + "/hooks.cfg")))
        self.assertNotIn("hooks.cfg", self.read(self.ftb +
                                                "/freethebeam.cfg"))
        self.assertFalse(os.path.exists(self.real(
            self.ftb + "/moonraker.conf")))
        self.assertNotIn(MR_INCLUDE, self.read(self.cfg + "/moonraker.conf"))
        self.assertNotIn("LiDAR", self.mr.cams)
        self.assertIsNone(self.state()["webcam"])
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_dry_run_changes_nothing(self):
        before = self.snap()
        code = self.run_cli("install", "--yes", "--dry-run")
        self.assertEqual(code, 0, self.text())
        self.assertEqual(self.snap(), before)
        self.assertEqual(self.calls(), [])
        self.assertEqual(self.mr.scripts, [])
        self.assertEqual(self.mr.cams, {})
        t = self.text()
        for w in ("would link", "would write", "would add", "would run sh"):
            self.assertIn(w, t)
        for w in ("wrote ", "linked ", "ran "):
            self.assertNotIn("\n" + w, "\n" + t)

    def test_k1_remote_helper_ip(self):
        before = self.snap()
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "remote", "helper_ip": "192.168.1.34"}, f)
        self.install("--answers", answers)
        self.assertEqual(self.read(self.ftb + "/helper-ip"), "192.168.1.34\n")
        self.assertIn("service: 192.168.1.34:7131",
                      self.read(self.ftb + "/lidar.cfg"))
        # another answer: no helper computer any more
        with open(answers, "w") as f:
            json.dump({"helper": "local"}, f)
        self.install("--answers", answers)
        self.assertFalse(os.path.exists(self.real(self.ftb + "/helper-ip")))
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_second_install_offers_saved_answers(self):
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "remote", "helper_ip": "192.168.1.34",
                       "hooks": False}, f)
        self.install("--answers", answers)
        prompts = []

        def enter(prompt=""):
            prompts.append(prompt)
            return ""
        self.assertEqual(self.run_cli("install", inp=enter), 0, self.text())
        a = self.state()["answers"]
        self.assertEqual((a["helper"], a["helper_ip"], a["hooks"]),
                         ("remote", "192.168.1.34", False))
        self.assertTrue(any("[remote]" in p for p in prompts), prompts)
        self.assertTrue(any("[192.168.1.34]" in p for p in prompts), prompts)

    def test_k1_manual_lidar_refused(self):
        self.put(self.cfg + "/client.cfg", "[gcode_macro PAUSE]\ngcode:\n\n"
                 "[lidar]\nx_offset: -30\n")
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes"), 1)
        self.assertEqual(self.snap(), before)
        self.assertIn("client.cfg", self.text())
        self.assertIn("--replace", self.text())
        self.install("--replace")
        self.assertIn("client.cfg", self.text())
        # a later run doesn't stop on it again
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())

    def test_k1_restart_skipped_while_printing(self):
        self.mr.print_state = "printing"
        self.install()
        self.assertNotIn(KLIPPER, self.calls())
        self.assertIn("Klipper is printing", self.text())
        self.assertEqual(self.mr.scripts, [])

    def test_k1_no_restart_flag(self):
        self.install("--no-restart")
        self.assertNotIn(KLIPPER, self.calls())
        self.assertEqual(self.mr.scripts, [])

    def test_k1_moonraker_down(self):
        url, sock = installbase.nobody()
        self.addCleanup(sock.close)
        self.install(moonraker_url=url)
        self.assertNotIn(KLIPPER, self.calls())
        self.assertIn("Moonraker doesn't answer", self.text())
        self.assertIsNone(self.state()["webcam"])

    def test_k1_klipper_not_back(self):
        with mock.patch.object(moonraker.Moonraker, "wait_restarted",
                               return_value=False):
            code = self.run_cli("install", "--yes")
        self.assertEqual(code, 2, self.text())
        self.assertIn("klippy.log", self.text())
        self.assertIn("sh install.sh uninstall", self.text())

    def test_k1_setup_check_error_printed(self):
        self.mr.errors["LIDAR_STATUS"] = "LIDAR_STATUS: no answer"
        self.install()
        self.assertIn("LIDAR_STATUS: no answer", self.text())

    def test_k1_check(self):
        self.install()
        self.put("/tmp/ai_server_uds", "")
        code = self.run_cli("check")
        self.assertEqual(code, 0, self.text())
        rows = [ln for ln in self.lines if ln.startswith("[")]
        self.assertTrue(rows)
        self.assertEqual([r for r in rows if not r.startswith("[ok]")], [])
        self.assertIn("LIDAR_SETUP_CHECK", self.mr.scripts[-1])
        # a link gone, the setup check missing something
        os.remove(self.real(self.plugins + "/lidar_checks.py"))
        self.mr.answers["LIDAR_SETUP_CHECK"] = [installbase.SETUP_MISSING]
        self.assertEqual(self.run_cli("check"), 1)
        bad = [ln for ln in self.lines if ln.startswith("[--]")]
        self.assertTrue(any("lidar_checks.py" in ln for ln in bad), bad)
        self.assertTrue(any("setup check" in ln for ln in bad), bad)

    def test_k1_check_simple_af_changed(self):
        self.install()
        self.put("/tmp/ai_server_uds", "")
        self.assertEqual(self.run_cli("check"), 0, self.text())
        self.assertIn("[ok] Simple AF hooks", self.text())
        p = self.cfg + "/start_end.cfg"
        self.put(p, self.read(p).replace("ADAPTIVE=1", "ADAPTIVE=1 X=1"))
        self.assertEqual(self.run_cli("check"), 1)
        bad = [ln for ln in self.lines if ln.startswith("[--]")]
        self.assertEqual(bad, ["[--] Simple AF hooks: Simple AF changed"
                               " _START_PRINT_BED_MESH: sh install.sh"
                               " upgrade"])

    def test_k1_check_simple_af_changed_hooks_kept(self):
        # hooks.cfg edited by the user: an upgrade keeps it (the new copy
        # goes to hooks.cfg.new), so its copy of the mesh macro is still
        # the old one; check must not call it current
        self.install()
        self.put("/tmp/ai_server_uds", "")
        hooks = self.ftb + "/hooks.cfg"
        self.put(hooks, self.read(hooks) + "# mine\n")
        p = self.cfg + "/start_end.cfg"
        self.put(p, self.read(p).replace("ADAPTIVE=1", "ADAPTIVE=1 X=1"))
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertIn("kept %s" % (hooks,), self.text())
        self.assertEqual(self.run_cli("check"), 1, self.text())
        bad = [ln for ln in self.lines if ln.startswith("[--]")]
        self.assertEqual(len(bad), 1, bad)
        self.assertTrue(bad[0].startswith(
            "[--] Simple AF hooks: Simple AF changed _START_PRINT_BED_MESH"),
            bad)
        self.assertIn("hooks.cfg.new", bad[0])
        # the user takes the new copy over: current again, also while the
        # file stays theirs (kept)
        new = self.read(hooks + ".new")
        self.put(hooks, new + "# mine\n")
        self.assertEqual(self.run_cli("upgrade"), 0, self.text())
        self.assertIn("kept %s" % (hooks,), self.text())
        self.assertEqual(self.run_cli("check"), 0, self.text())
        self.assertIn("[ok] Simple AF hooks", self.text())

    def test_k1_check_not_installed(self):
        self.assertEqual(self.run_cli("check"), 1)
        self.assertIn("[--] install.json", self.text())

    def test_damaged_install_json(self):
        # a damaged install.json: exit 2 naming the field, no traceback
        self.install()
        p = self.real(self.ftb + "/install.json")
        with open(p) as f:
            good = json.load(f)
        for field, bad in (("answers", "x"), ("answers", [1]),
                           ("hashes", [1, 2]), ("hashes", {"a": 1}),
                           ("record", "abc"), ("record", [1]),
                           ("record", [{"op": 5}]),
                           ("record", [{"op": "write"}]),
                           ("record", [{"op": "run", "argv": "sh x"}]),
                           ("webcam", 5)):
            for cmd in (["install", "--yes"], ["upgrade"],
                        ["uninstall", "--yes"], ["check"]):
                with self.subTest(field=field, bad=bad, cmd=cmd[0]):
                    with open(p, "w") as f:
                        json.dump(dict(good, **{field: bad}), f)
                    self.assertEqual(self.run_cli(*cmd), 2, self.text())
                    self.assertIn("%s is damaged: %s" % (
                        self.ftb + "/install.json", field), self.text())
        with open(p, "w") as f:
            f.write("{not json")
        self.assertEqual(self.run_cli("upgrade"), 2)
        self.assertIn("is damaged", self.text())

    def test_damaged_record_file(self):
        self.put(self.ftb + "/install-record.json", '{"op": "write"}')
        self.assertEqual(self.run_cli("uninstall", "--yes"), 2)
        self.assertIn(self.ftb + "/install-record.json is damaged",
                      self.text())

    def test_check_non_utf8_printer_cfg(self):
        self.install()
        with open(self.real(self.cfg + "/printer.cfg"), "ab") as f:
            f.write(b"# caf\xe9\n")
        self.put("/tmp/ai_server_uds", "")
        self.assertEqual(self.run_cli("check"), 0, self.text())
        self.assertIn("[ok] printer.cfg", self.text())

    def test_unexpected_error_logged(self):
        from ftb import targets
        self.install()
        with mock.patch.object(targets, "install",
                               side_effect=RuntimeError("boom")):
            code = self.run_cli("install", "--yes")
        self.assertEqual(code, 2)
        log = self.ftb + "/install-error.log"
        self.assertIn("error: RuntimeError: boom", self.text())
        self.assertIn("details: " + log, self.text())
        self.assertIn("Traceback", self.read(log))
        self.assertIn("RuntimeError: boom", self.read(log))

    def test_unexpected_error_without_the_folder(self):
        from ftb import targets
        with mock.patch.object(targets, "install",
                               side_effect=RuntimeError("boom")), \
                mock.patch("sys.stderr") as err:
            code = self.run_cli("install", "--yes")
        self.assertEqual(code, 2)
        self.assertIn("error: RuntimeError: boom", self.text())
        self.assertIn("details: the traceback above", self.text())
        written = "".join(c.args[0] for c in err.write.call_args_list)
        self.assertIn("Traceback", written)
        self.assertFalse(os.path.exists(self.real(self.ftb)))

    def test_k1_uninstall_refused_while_printing(self):
        self.install()
        after = self.snap()
        n = len(self.calls())
        self.mr.print_state = "printing"
        for args in (("--yes",), ("--dry-run",)):
            with self.subTest(args=args):
                self.assertEqual(self.run_cli("uninstall", *args), 1)
                self.assertIn("refused: printing: run sh install.sh"
                              " uninstall after the print", self.text())
                self.assertEqual(self.snap(), after)
                self.assertEqual(self.calls()[n:], [])
        self.mr.print_state = "complete"
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())

    def test_k1_uninstall_print_started_while_asking(self):
        # a print started while the question waited: asked again after the
        # answer, the same refusal
        self.install()
        after = self.snap()
        n = len(self.calls())

        def yes_but_printing(prompt=""):
            self.mr.print_state = "printing"
            return "y"
        self.assertEqual(self.run_cli("uninstall", inp=yes_but_printing), 1)
        self.assertIn("refused: printing: run sh install.sh uninstall after"
                      " the print", self.text())
        self.assertEqual(self.snap(), after)
        self.assertEqual(self.calls()[n:], [])

    def test_unexpected_error_in_a_dry_run_writes_nothing(self):
        from ftb import targets
        self.install()
        before = self.snap()
        with mock.patch.object(targets, "install",
                               side_effect=RuntimeError("boom")), \
                mock.patch("sys.stderr") as err:
            code = self.run_cli("install", "--yes", "--dry-run")
        self.assertEqual(code, 2)
        self.assertEqual(self.snap(), before)
        self.assertIn("details: the traceback above", self.text())
        written = "".join(c.args[0] for c in err.write.call_args_list)
        self.assertIn("RuntimeError: boom", written)

    def test_k1_leftover_checkout_helper_ip(self):
        # a manual install's k1max/helper-ip would win over the answer:
        # backed up and removed; uninstall puts it back
        repo = self.checkout_in_root()
        with open(os.path.join(repo, "k1max", "helper-ip"), "w") as f:
            f.write("192.168.1.50\n")
        before = self.snap()
        self.install("--repo", repo)
        self.assertFalse(os.path.exists(os.path.join(repo, "k1max",
                                                     "helper-ip")))
        self.assertIn("/usr/data/FreeTheBeam/k1max/helper-ip", self.text())
        self.assertIn("192.168.1.50", self.text())
        self.assertEqual(self.run_cli("uninstall", "--yes", "--repo", repo),
                         0, self.text())
        self.assertEqual(self.snap_without_removed(), before)

    def test_k1_checkout_helper_ip_same_answer_kept(self):
        repo = self.checkout_in_root()
        with open(os.path.join(repo, "k1max", "helper-ip"), "w") as f:
            f.write("192.168.1.34\n")
        answers = os.path.join(self.tmp, "a.json")
        with open(answers, "w") as f:
            json.dump({"helper": "remote", "helper_ip": "192.168.1.34"}, f)
        self.install("--repo", repo, "--answers", answers)
        self.assertTrue(os.path.exists(os.path.join(repo, "k1max",
                                                    "helper-ip")))

    def test_k1_printing_driver_not_restarted(self):
        self.mr.print_state = "printing"
        self.install()
        self.assertNotIn("sh %s restart" % (INIT,), self.calls())
        self.assertIn("printing: restart the driver after the print (sh"
                      " %s restart)" % (INIT,), self.text())
        # the init script is there for the next boot
        self.assertTrue(os.path.exists(self.real(INIT)))

    def test_k1_uninstall_left_names_the_moved_folder(self):
        self.install()
        p = self.ftb + "/lidar.cfg"
        self.put(p, self.read(p) + "# mine\n")
        self.assertEqual(self.run_cli("uninstall", "--yes"), 0, self.text())
        # the summary at the end: where the file is now
        i = self.lines.index("left in place (changed since the installer"
                             " made it):")
        left = [ln for ln in self.lines[i + 1:] if ln.startswith("  ")]
        self.assertEqual(len(left), 1, self.text())
        self.assertRegex(left[0], r"^  %s/freethebeam\.removed-[^/]+/"
                         r"lidar\.cfg \(changed since" % (
                             re.escape(self.cfg),))

    def test_k1_check_unknown_command(self):
        # an older plugin: Klipper answers the command as unknown
        self.install()
        self.put("/tmp/ai_server_uds", "")
        for answer, want in (
                (['Unknown command:"LIDAR_SETUP_CHECK"'],
                 "[--] setup check: LIDAR_SETUP_CHECK not available: the"
                 " plugin isn't this checkout's (sh install.sh)"),
                ([], "[--] setup check"),
                (["!! LIDAR_SETUP_CHECK: something failed"],
                 "[--] setup check")):
            with self.subTest(answer=answer):
                self.mr.answers["LIDAR_SETUP_CHECK"] = answer
                self.assertEqual(self.run_cli("check"), 1)
                self.assertIn(want, self.text())

    def test_k1_unknown_command_after_restart(self):
        self.mr.answers["LIDAR_STATUS"] = ['Unknown command:"LIDAR_STATUS"']
        self.assertEqual(self.run_cli("install", "--yes"), 2, self.text())
        self.assertIn("LIDAR_STATUS not available", self.text())

    def test_k1_check_hints_without_install_json(self):
        # nothing installed: the hints say install, never upgrade
        self.assertEqual(self.run_cli("check"), 1)
        bad = [ln for ln in self.lines if ln.startswith("[--]")]
        self.assertTrue(any("sh install.sh" in ln for ln in bad), bad)
        self.assertFalse(any("upgrade" in ln for ln in bad), bad)
        # installed, the include gone: upgrade puts it back
        self.install()
        p = self.cfg + "/printer.cfg"
        self.put(p, self.read(p).replace(INCLUDE, ""))
        self.assertEqual(self.run_cli("check"), 1)
        self.assertIn("[--] printer.cfg: no %s: sh install.sh upgrade"
                      % (INCLUDE,), self.text())

    def test_repo_path_with_a_space_refused(self):
        d = os.path.join(self.tmp, "my checkout")
        os.makedirs(d)
        before = self.snap()
        self.assertEqual(self.run_cli("install", "--yes", "--repo", d), 1)
        self.assertIn("my checkout", self.text())
        self.assertEqual(self.snap(), before)

    def test_unfaked_tool_under_a_root_is_refused(self):
        # under --root no command of the real system runs unless faked
        self.TOOLS = ("/etc/init.d/S55klipper_service",)
        code = self.run_cli("install", "--yes")
        self.assertEqual(code, 2)
        self.assertIn("--tool sh=", self.text())


class Stock(installbase.Base):
    KIND = None

    def test_cli_stock_k1_refused(self):
        fakeroot.build(self.root, {
            "usr/data/printer_data/config/printer.cfg": "[printer]\n",
            "usr/data/creality/userdata/config/system_config.json": "{}\n",
            "usr/apps/etc/version": "1.3.5.19\n"})
        before = self.snap()
        code = self.run_cli("install", "--yes")
        self.assertEqual(code, 1, self.text())
        self.assertIn("Simple AF", self.text())
        self.assertEqual(self.snap(), before)
        self.assertEqual(self.calls(), [])

    def test_no_klipper_refused(self):
        code = self.run_cli("install", "--yes", "--home", "/home/nobody")
        self.assertEqual(code, 1, self.text())
        self.assertIn("--home", self.text())
        self.assertEqual(os.listdir(self.root), [])


class Cli(unittest.TestCase):
    def test_help(self):
        import ftb_install
        with mock.patch("sys.stdout") as so:
            self.assertEqual(ftb_install.main(["--help"]), 0)
        text = "".join(c.args[0] for c in so.write.call_args_list)
        for w in ("upgrade", "uninstall", "--dry-run", "--replace",
                  "--moonraker", "--instance"):
            self.assertIn(w, text)

    def test_bad_command_is_an_error(self):
        import ftb_install
        lines = []
        with mock.patch("sys.stderr"):
            self.assertEqual(ftb_install.main(["frobnicate"]), 2)
            self.assertEqual(ftb_install.main(["helper"], out=lines.append),
                             2)
            self.assertEqual(ftb_install.main(["check", "192.168.1.34"],
                                              out=lines.append), 2)
        self.assertIn("helper needs the K1's IP", lines[0])

    def test_argument_orders(self):
        import ftb_install
        p = ftb_install.parser()
        for argv, cmd, ip in (
                ([], "install", None),
                (["--yes"], "install", None),
                (["--dry-run", "uninstall", "--yes"], "uninstall", None),
                (["upgrade", "--no-restart"], "upgrade", None),
                (["helper", "192.168.1.34", "--dry-run"], "helper", "192.168.1.34"),
                (["--dry-run", "helper", "192.168.1.34"], "helper",
                 "192.168.1.34")):
            o = p.parse_args(argv)
            self.assertEqual((o.command, o.ip), (cmd, ip), argv)
        o = p.parse_args(["--tool", "sh=true", "--tool", "chown=true"])
        self.assertEqual(o.tool, ["sh=true", "chown=true"])
        self.assertEqual(o.moonraker, "http://127.0.0.1:7125")

    def test_real_run_needs_root(self):
        from ftb import detect
        import ftb_install
        env = detect.Env(root="/", target="host")
        self.assertIn("sudo", ftb_install.need_root(env, False, euid=1000))
        self.assertIsNone(ftb_install.need_root(env, False, euid=0))
        self.assertIsNone(ftb_install.need_root(env, True, euid=1000))
        env = detect.Env(root="/tmp/x", target="host")
        self.assertIsNone(ftb_install.need_root(env, False, euid=1000))


def script_env(d, **kw):
    """The environment of a get.sh / install.sh test: HOME, FTB_DIR and
    FTB_ROOT (get.sh's machine probes) all under d, never a real path."""
    env = dict(os.environ, HOME=os.path.join(d, "home"),
               FTB_DIR=os.path.join(d, "checkout"),
               FTB_ROOT=os.path.join(d, "machine"))
    for k in ("HOME", "FTB_ROOT"):
        os.makedirs(env[k], exist_ok=True)
    env.update(kw)
    return {k: v for k, v in env.items() if v is not None}


class Scripts(unittest.TestCase):
    def test_scripts_parse(self):
        for rel in ("install.sh", "get.sh", "k1max/lidar-start.sh"):
            r = subprocess.run(["sh", "-n", os.path.join(REPO, rel)],
                               stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT,
                               universal_newlines=True)
            self.assertEqual(r.returncode, 0, rel + r.stdout)

    def test_ci_checks_the_scripts(self):
        # CI's "Shell syntax" step runs sh -n on every entry script
        with open(os.path.join(REPO, ".github", "workflows",
                               "tests.yml")) as f:
            text = f.read()
        step = text.split("- name: Shell syntax", 1)[1].split("- name:")[0]
        for rel in ("install.sh", "get.sh", "k1max/lidar-start.sh",
                    "helper/install.sh", "host/install.sh"):
            self.assertIn("sh -n %s" % (rel,), step)

    def test_install_sh_runs(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        r = subprocess.run(["sh", os.path.join(REPO, "install.sh"), "--help"],
                           env=script_env(d), stdin=subprocess.DEVNULL,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           universal_newlines=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("uninstall", r.stdout)

    def test_install_sh_refuses_old_python(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        fake = os.path.join(d, "python3")
        with open(fake, "w") as f:
            f.write("#!/bin/sh\n[ \"$1\" = -V ] && echo 'Python 3.7.3'"
                    " && exit 0\nexit 1\n")
        os.chmod(fake, 0o755)
        r = subprocess.run(
            ["sh", os.path.join(REPO, "install.sh"), "--help"],
            env=script_env(d, PATH=d + os.pathsep + os.environ["PATH"]),
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, universal_newlines=True, timeout=60)
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("3.8", r.stdout)

    def get_sh(self, uid="1000", machine=(), **env):
        """Run get.sh twice with fake git / sudo / id; (exit codes, the log
        lines, d)."""
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        bin_ = os.path.join(d, "bin")
        os.makedirs(bin_)
        log = os.path.join(d, "log")
        tools = {
            # clone: a checkout whose install.sh logs how it was run
            "git": "echo \"git $*\" >> %s\n"
                   "if [ \"$1\" = clone ]; then mkdir -p \"$3/.git\";"
                   " echo 'echo \"install.sh $*\" >> %s' > \"$3/install.sh\";"
                   " fi\n" % (log, log),
            "sudo": "echo \"sudo $*\" >> %s\nexec \"$@\"\n" % (log,),
            "id": "echo %s\n" % (uid,),
        }
        for name, body in tools.items():
            p = os.path.join(bin_, name)
            with open(p, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(p, 0o755)
        e = script_env(d, PATH=bin_ + os.pathsep + os.environ["PATH"],
                       **env)
        for m in machine:
            os.makedirs(os.path.join(e["FTB_ROOT"], m.lstrip("/")))
        codes = []
        for _ in range(2):
            r = subprocess.run(
                ["sh", os.path.join(REPO, "get.sh"), "--dry-run"], env=e,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, universal_newlines=True,
                timeout=60, start_new_session=True)
            codes.append((r.returncode, r.stdout))
        try:
            with open(log) as f:
                lines = f.read().splitlines()
        except OSError:
            lines = []
        return codes, lines, d

    def test_get_sh_clones_then_pulls(self):
        codes, lines, d = self.get_sh()
        self.assertEqual([c for c, _ in codes], [0, 0], codes)
        dest = os.path.join(d, "checkout")
        self.assertEqual(lines, [
            "git clone https://github.com/PainfulDirt/FreeTheBeam.git "
            + dest,
            "sudo sh %s/install.sh --dry-run" % (dest,),
            "install.sh --dry-run",
            "git -C %s pull --ff-only" % (dest,),
            "sudo sh %s/install.sh --dry-run" % (dest,),
            "install.sh --dry-run"])

    def test_get_sh_home_by_default(self):
        codes, lines, d = self.get_sh(FTB_DIR=None)
        self.assertEqual([c for c, _ in codes], [0, 0], codes)
        self.assertEqual(lines[0], "git clone https://github.com/PainfulDirt/"
                         "FreeTheBeam.git " + os.path.join(d, "home",
                                                           "FreeTheBeam"))

    def test_get_sh_on_a_k1(self):
        # Simple AF, as root: no sudo; the default place is the K1's
        codes, lines, d = self.get_sh(uid="0", machine=["/usr/data/pellcorp"],
                                      FTB_DIR=None)
        self.assertEqual([c for c, _ in codes], [0, 0], codes)
        dest = os.path.join(d, "machine", "usr", "data", "FreeTheBeam")
        self.assertEqual(lines[:2], [
            "git clone https://github.com/PainfulDirt/FreeTheBeam.git "
            + dest, "install.sh --dry-run"])

    def test_get_sh_stock_k1_refused(self):
        codes, lines, d = self.get_sh(uid="0",
                                      machine=["/usr/data", "/usr/apps"])
        self.assertEqual([c for c, _ in codes], [1, 1])
        self.assertIn("Simple AF", codes[0][1])
        self.assertEqual(lines, [])

    def test_get_sh_root_on_a_host_refused(self):
        # (without FTB_DIR on purpose: it stops before any git)
        codes, lines, d = self.get_sh(uid="0", FTB_DIR=None)
        self.assertEqual([c for c, _ in codes], [1, 1])
        self.assertIn("not as root", codes[0][1])
        self.assertEqual(lines, [])

if __name__ == "__main__":
    unittest.main()
