"""installer/ftb/actions.py: the recorded plan of actions (dry run, backups,
the hashes that tell the user's edits from ours, the record on disk after
every action, an exact undo)."""
import hashlib
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import fakeroot  # noqa: E402
from ftb import actions, detect, klipcfg  # noqa: E402

STAMP = "20261223-120000"
CFG = "/usr/data/printer_data/config"
FTB = CFG + "/freethebeam"
BACKUP = FTB + "/backup/" + STAMP
PLUGINS = "/usr/data/klipper/klippy/plugins"
EXCLUDE = "/usr/data/klipper/.git/info/exclude"
ASVC = "/usr/data/printer_data/moonraker.asvc"
PRINTER = CFG + "/printer.cfg"
LIDAR_CFG = FTB + "/lidar.cfg"
INCLUDE = "[include freethebeam/freethebeam.cfg]"


def sha(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


class Base(unittest.TestCase):
    EXTRA = {}

    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root, True)
        fakeroot.k1(self.root, self.EXTRA)
        self.env = detect.detect(self.root)
        # the checkout: real paths, outside the fake root
        self.repo = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.repo, True)
        os.makedirs(os.path.join(self.repo, "klipper"))
        self.src = {}
        for n in ("lidar.py", "lidar_checks.py", "filament_store.py"):
            p = os.path.join(self.repo, "klipper", n)
            with open(p, "w") as f:
                f.write("# %s\n" % (n,))
            self.src[n] = p
        # a fake systemctl that logs its arguments
        self.log = os.path.join(self.repo, "calls.log")
        self.tools = {"systemctl": [
            sys.executable, "-c",
            "import sys; open(%r, 'a').write(' '.join(sys.argv[1:]) + '\\n')"
            % (self.log,)]}
        self.lines = []

    def plan(self, **kw):
        kw.setdefault("stamp", STAMP)
        kw.setdefault("out", self.lines.append)
        kw.setdefault("tools", self.tools)
        return actions.Plan(self.env, **kw)

    def undo(self, record, **kw):
        kw.setdefault("out", self.lines.append)
        kw.setdefault("tools", self.tools)
        return actions.undo(self.env, record, **kw)

    def real(self, p):
        return self.env.path(p)

    def read(self, p):
        with open(self.real(p), encoding="utf-8", newline="") as f:
            return f.read()

    def put(self, p, text):
        r = self.real(p)
        os.makedirs(os.path.dirname(r), exist_ok=True)
        with open(r, "w", encoding="utf-8", newline="") as f:
            f.write(text)

    def calls(self):
        if not os.path.exists(self.log):
            return []
        with open(self.log) as f:
            return f.read().splitlines()

    def snap(self):
        """The tree without the backup folder (nor freethebeam/ itself
        when it holds the backups: they made it)."""
        ftb = os.path.relpath(self.real(FTB), self.root)
        skip = ftb + "/backup"
        snap = fakeroot.snapshot(self.root)
        out = {k: v for k, v in snap.items() if not k.startswith(skip + "/")}
        if skip + "/" in snap:
            out.pop(ftb + "/", None)
        return out


class Links(Base):
    EXTRA = {PLUGINS.lstrip("/") + "/lidar.py": "# another checkout\n"}

    def test_link_foreign_refused(self):
        before = fakeroot.snapshot(self.root)
        p = self.plan()
        with self.assertRaises(actions.PlanError) as cm:
            p.link(self.src["lidar.py"], PLUGINS + "/lidar.py")
        self.assertIn(PLUGINS + "/lidar.py", str(cm.exception))
        self.assertIn("file", str(cm.exception))
        # a link to another checkout
        os.symlink("/home/someone/other/lidar_checks.py",
                   self.real(PLUGINS + "/lidar_checks.py"))
        before = fakeroot.snapshot(self.root)
        with self.assertRaises(actions.PlanError) as cm:
            p.link(self.src["lidar_checks.py"], PLUGINS + "/lidar_checks.py")
        self.assertIn(PLUGINS + "/lidar_checks.py", str(cm.exception))
        self.assertIn("/home/someone/other/lidar_checks.py", str(cm.exception))
        self.assertEqual(fakeroot.snapshot(self.root), before)
        self.assertEqual(p.record, [])

    def test_link_replace_backs_up(self):
        os.symlink("/home/someone/other/lidar_checks.py",
                   self.real(PLUGINS + "/lidar_checks.py"))
        p = self.plan()
        for n in ("lidar.py", "lidar_checks.py"):
            dst = PLUGINS + "/" + n
            self.assertEqual(p.link(self.src[n], dst, replace=True), "linked")
            self.assertEqual(os.readlink(self.real(dst)), self.src[n])
        # the file as a file, the link as a link
        with open(self.real(BACKUP + PLUGINS + "/lidar.py")) as f:
            self.assertEqual(f.read(), "# another checkout\n")
        self.assertEqual(
            os.readlink(self.real(BACKUP + PLUGINS + "/lidar_checks.py")),
            "/home/someone/other/lidar_checks.py")
        self.assertEqual(p.record, [
            {"op": "link", "src": self.src["lidar.py"],
             "dst": PLUGINS + "/lidar.py",
             "backup": BACKUP + PLUGINS + "/lidar.py"},
            {"op": "link", "src": self.src["lidar_checks.py"],
             "dst": PLUGINS + "/lidar_checks.py",
             "backup": BACKUP + PLUGINS + "/lidar_checks.py"}])

    def test_link_new_and_already_correct(self):
        dst = PLUGINS + "/filament_store.py"
        p = self.plan()
        self.assertEqual(p.link(self.src["filament_store.py"], dst), "linked")
        self.assertEqual(p.record, [{"op": "link",
                                     "src": self.src["filament_store.py"],
                                     "dst": dst, "backup": None}])
        self.assertEqual(len(self.lines), 1)
        self.assertIn("linked", self.lines[0])
        q = self.plan()
        self.assertEqual(q.link(self.src["filament_store.py"], dst), "same")
        self.assertEqual(q.record, [])
        self.assertEqual(len(self.lines), 1)


class Writes(Base):
    def test_write_new_and_same(self):
        p = self.plan()
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\n"), "written")
        self.assertEqual(self.read(LIDAR_CFG), "[lidar]\n")
        self.assertEqual(os.stat(self.real(LIDAR_CFG)).st_mode & 0o777,
                         0o644)
        # the folder it made is recorded before the file
        self.assertEqual(p.record, [
            {"op": "mkdir", "path": FTB, "new": True},
            {"op": "write", "path": LIDAR_CFG, "new": True, "backup": None,
             "sha": sha("[lidar]\n")}])
        self.assertEqual(p.hashes, {LIDAR_CFG: sha("[lidar]\n")})
        q = self.plan(prev_hashes=p.hashes)
        self.assertEqual(q.write(LIDAR_CFG, "[lidar]\n"), "same")
        self.assertEqual(q.record, [])
        self.assertEqual(q.hashes, {LIDAR_CFG: sha("[lidar]\n")})
        # even without hashes: the same text is no edit of the user's
        self.assertEqual(self.plan().write(LIDAR_CFG, "[lidar]\n"), "same")

    def test_write_mode(self):
        p = self.plan()
        p.write("/etc/init.d/S57freethebeam", "#!/bin/sh\n", mode=0o755,
                managed=False)
        self.assertEqual(
            os.stat(self.real("/etc/init.d/S57freethebeam")).st_mode & 0o777,
            0o755)
        self.assertEqual(p.hashes, {})

    def test_write_kept_on_user_edit(self):
        self.put(LIDAR_CFG, "[lidar]\nx_dir: -1\n# mine\n")
        before = self.snap()
        prev = {LIDAR_CFG: sha("[lidar]\nx_dir: -1\n")}
        p = self.plan(prev_hashes=prev)
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\nx_dir: 1\n"), "kept")
        self.assertEqual(self.read(LIDAR_CFG), "[lidar]\nx_dir: -1\n# mine\n")
        self.assertEqual(self.read(LIDAR_CFG + ".new"), "[lidar]\nx_dir: 1\n")
        # still the old hash: the next upgrade sees the user's edit again
        self.assertEqual(p.hashes, {LIDAR_CFG: prev[LIDAR_CFG]})
        self.assertEqual(len(self.lines), 1)
        self.assertIn("kept " + LIDAR_CFG, self.lines[0])
        self.assertIn(LIDAR_CFG + ".new", self.lines[0])
        # undo takes away the .new only
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_write_kept_without_hashes(self):
        # a file there before the first install is the user's
        self.put(LIDAR_CFG, "[lidar]\n# by hand\n")
        p = self.plan()
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\n"), "kept")
        self.assertEqual(self.read(LIDAR_CFG), "[lidar]\n# by hand\n")
        self.assertEqual(p.hashes, {})

    def test_write_unedited_overwritten(self):
        self.put(LIDAR_CFG, "[lidar]\nx_dir: -1\n")
        p = self.plan(prev_hashes={LIDAR_CFG: sha("[lidar]\nx_dir: -1\n")})
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\nx_dir: 1\n"), "written")
        self.assertEqual(self.read(LIDAR_CFG), "[lidar]\nx_dir: 1\n")
        self.assertEqual(self.read(BACKUP + LIDAR_CFG), "[lidar]\nx_dir: -1\n")
        self.assertFalse(os.path.exists(self.real(LIDAR_CFG + ".new")))
        self.assertEqual(p.record, [
            {"op": "write", "path": LIDAR_CFG, "new": False,
             "backup": BACKUP + LIDAR_CFG, "sha": sha("[lidar]\nx_dir: 1\n")}])
        self.assertEqual(p.hashes, {LIDAR_CFG: sha("[lidar]\nx_dir: 1\n")})

    def test_write_unmanaged_replaces_and_backs_up(self):
        unit = "/etc/init.d/S57freethebeam"
        self.put(unit, "#!/bin/sh\n# changed\n")
        p = self.plan()
        self.assertEqual(p.write(unit, "#!/bin/sh\n", managed=False),
                         "written")
        self.assertEqual(self.read(unit), "#!/bin/sh\n")
        self.assertEqual(self.read(BACKUP + unit), "#!/bin/sh\n# changed\n")

    def test_write_replaces_a_link(self):
        unit = "/etc/init.d/S57freethebeam"
        self.put("/usr/data/other/S57", "#!/bin/sh\n# someone's\n")
        os.symlink("/usr/data/other/S57", self.real(unit))
        before = self.snap()
        p = self.plan()
        self.assertEqual(p.write(unit, "#!/bin/sh\n", managed=False),
                         "written")
        self.assertFalse(os.path.islink(self.real(unit)))
        self.assertEqual(self.read(unit), "#!/bin/sh\n")
        # what it pointed to is untouched, the backup is the link
        self.assertEqual(self.read("/usr/data/other/S57"),
                         "#!/bin/sh\n# someone's\n")
        self.assertEqual(os.readlink(self.real(BACKUP + unit)),
                         "/usr/data/other/S57")
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_backup_once_per_stamp(self):
        before = self.snap()
        p = self.plan()
        moon = CFG + "/moonraker.conf"
        original = self.read(moon)
        p.write(moon, "one\n", managed=False)
        p.write(moon, "two\n", managed=False)
        self.assertEqual(self.read(BACKUP + moon), original)
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)


class Lines(Base):
    def test_add_line_idempotent(self):
        p = self.plan()
        self.assertTrue(p.add_line(PRINTER, INCLUDE, where="include"))
        self.assertFalse(p.add_line(PRINTER, INCLUDE, where="include"))
        text = self.read(PRINTER)
        self.assertEqual(text.count(INCLUDE), 1)
        # before the SAVE_CONFIG block, which stays as it was
        self.assertLess(text.index(INCLUDE), text.index(klipcfg.MARKER_START))
        self.assertTrue(text.endswith(fakeroot.K1_PRINTER_CFG[
            fakeroot.K1_PRINTER_CFG.index(klipcfg.MARKER_START):]))
        self.assertTrue(p.add_line(EXCLUDE, "lidar.py"))
        self.assertFalse(p.add_line(EXCLUDE, "lidar.py"))
        self.assertFalse(p.add_line(EXCLUDE, "  lidar.py "))
        self.assertEqual(self.read(EXCLUDE),
                         "# git ls-files --others\nlidar.py\n")
        self.assertEqual(p.record, [
            {"op": "add_line", "path": PRINTER, "line": INCLUDE,
             "where": "include", "new": False, "backup": BACKUP + PRINTER},
            {"op": "add_line", "path": EXCLUDE, "line": "lidar.py",
             "where": "end", "new": False, "backup": BACKUP + EXCLUDE,
             "nl": False}])
        self.assertEqual(self.read(BACKUP + PRINTER), fakeroot.K1_PRINTER_CFG)
        # a later run changes nothing
        q = self.plan(stamp="20261224-000000")
        self.assertFalse(q.add_line(PRINTER, INCLUDE, where="include"))
        self.assertFalse(q.add_line(EXCLUDE, "lidar.py"))
        self.assertEqual(q.record, [])

    def test_add_line_end_without_final_newline(self):
        self.put(EXCLUDE, "a\nb")
        before = self.snap()
        p = self.plan()
        self.assertTrue(p.add_line(EXCLUDE, "lidar.py"))
        self.assertEqual(self.read(EXCLUDE), "a\nb\nlidar.py\n")
        self.assertTrue(p.record[-1]["nl"])
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_add_line_end_creates_file(self):
        before = self.snap()
        p = self.plan()
        self.assertTrue(p.add_line(ASVC, "lidar-direct"))
        self.assertTrue(p.add_line(ASVC, "lidar-helper"))
        self.assertEqual(self.read(ASVC), "lidar-direct\nlidar-helper\n")
        self.assertTrue(p.record[0]["new"])
        self.assertEqual(self.undo(p.record), [])
        self.assertFalse(os.path.exists(self.real(ASVC)))
        self.assertEqual(self.snap(), before)

    def test_add_line_keeps_mode_and_link(self):
        os.chmod(self.real(EXCLUDE), 0o600)
        # printer.cfg a link to a file in a config repo (inside the root)
        repo_cfg = "/usr/data/cfgrepo/printer.cfg"
        self.put(repo_cfg, fakeroot.K1_PRINTER_CFG)
        os.unlink(self.real(PRINTER))
        os.symlink(repo_cfg, self.real(PRINTER))
        before = self.snap()
        p = self.plan()
        p.add_line(EXCLUDE, "lidar.py")
        p.add_line(PRINTER, INCLUDE, where="include")
        self.assertEqual(os.stat(self.real(EXCLUDE)).st_mode & 0o777, 0o600)
        self.assertEqual(os.readlink(self.real(PRINTER)), repo_cfg)
        self.assertIn(INCLUDE, self.read(repo_cfg))
        # the backup is the text, not the link
        self.assertEqual(self.read(BACKUP + PRINTER), fakeroot.K1_PRINTER_CFG)
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_add_line_crlf(self):
        self.put(EXCLUDE, "a\r\nb")
        before = self.snap()
        p = self.plan()
        p.add_line(EXCLUDE, "lidar.py")
        self.assertEqual(self.read(EXCLUDE), "a\r\nb\r\nlidar.py\r\n")
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_add_line_include_needs_the_file(self):
        with self.assertRaises(actions.PlanError):
            self.plan().add_line(CFG + "/nothere.cfg", INCLUDE,
                                 where="include")

    def test_remove_line_and_undo(self):
        self.put(PRINTER, klipcfg.add_include(fakeroot.K1_PRINTER_CFG,
                                              INCLUDE))
        self.put(ASVC, "klipper_mcu\nlidar-direct\nwebcamd\n")
        before = self.snap()
        p = self.plan()
        self.assertTrue(p.remove_line(PRINTER, INCLUDE, where="include"))
        self.assertEqual(self.read(PRINTER), fakeroot.K1_PRINTER_CFG)
        self.assertFalse(p.remove_line(PRINTER, INCLUDE, where="include"))
        self.assertTrue(p.remove_line(ASVC, "lidar-direct"))
        self.assertEqual(self.read(ASVC), "klipper_mcu\nwebcamd\n")
        self.assertFalse(p.remove_line(ASVC, "lidar-direct"))
        self.assertEqual([e["op"] for e in p.record],
                         ["remove_line", "remove_line"])
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_undo_removes_only_the_exact_line(self):
        p = self.plan()
        p.add_line(PRINTER, INCLUDE, where="include")
        # the user adds their own lines afterwards
        text = self.read(PRINTER)
        self.put(PRINTER, text.replace("[probe]\npin",
                                       "[mine]\n\n[probe]\npin"))
        self.assertEqual(self.undo(p.record), [])
        text = self.read(PRINTER)
        self.assertNotIn(INCLUDE, text)
        self.assertNotIn(klipcfg.TAG, text)
        self.assertIn("[mine]", text)


class Commands(Base):
    def test_run_and_undo_with_fake_tool(self):
        p = self.plan()
        r = p.run(["systemctl", "enable", "lidar-direct"],
                  undo=["systemctl", "disable", "lidar-direct"])
        self.assertEqual(r.returncode, 0)
        self.assertEqual(self.calls(), ["enable lidar-direct"])
        p.run(["systemctl", "daemon-reload"])
        self.assertEqual(p.record, [
            {"op": "run", "argv": ["systemctl", "enable", "lidar-direct"],
             "undo": ["systemctl", "disable", "lidar-direct"]},
            {"op": "run", "argv": ["systemctl", "daemon-reload"],
             "undo": None}])
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.calls(), ["enable lidar-direct",
                                        "daemon-reload",
                                        "disable lidar-direct"])

    def test_run_failure(self):
        tools = {"sh": [sys.executable, "-c",
                        "import sys; sys.stderr.write('one\\nboom\\n');"
                        " sys.exit(3)"]}
        p = self.plan(tools=tools)
        with self.assertRaises(actions.PlanError) as cm:
            p.run(["sh", "/etc/init.d/S57freethebeam", "start"])
        self.assertIn("boom", str(cm.exception))
        # it ran: its record stays, for the undo
        self.assertEqual(p.record[-1]["argv"],
                         ["sh", "/etc/init.d/S57freethebeam", "start"])
        r = p.run(["sh", "x"], check=False)
        self.assertEqual(r.returncode, 3)

    def test_run_unknown_command(self):
        with self.assertRaises(actions.PlanError):
            self.plan().run(["/nonexistent/ftb-tool"])

    def test_undo_command_failure_reported(self):
        p = self.plan()
        p.run(["true"], undo=["false"])
        left = self.undo(p.record)
        self.assertEqual(len(left), 1)
        self.assertIn("false", left[0])


class DryRun(Base):
    EXTRA = {PLUGINS.lstrip("/") + "/lidar.py": "# another checkout\n"}

    def test_dry_run_writes_nothing(self):
        self.put(LIDAR_CFG, "[lidar]\n# mine\n")
        before = fakeroot.snapshot(self.root)
        p = self.plan(dry_run=True, record_path=FTB + "/install.json")
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\n"), "kept")
        self.assertEqual(p.write(FTB + "/sub/macros.cfg", "[x]\n"), "written")
        self.assertEqual(p.write(CFG + "/moonraker.conf", "x\n",
                                 managed=False), "written")
        with self.assertRaises(actions.PlanError):
            p.link(self.src["lidar.py"], PLUGINS + "/lidar.py")
        self.assertEqual(p.link(self.src["lidar.py"], PLUGINS + "/lidar.py",
                                replace=True), "linked")
        self.assertTrue(p.add_line(PRINTER, INCLUDE, where="include"))
        self.assertTrue(p.add_line(EXCLUDE, "lidar.py"))
        self.assertTrue(p.add_line(ASVC, "lidar-direct"))
        self.assertTrue(p.mkdir(CFG + "/extra.d"))
        self.assertTrue(p.remove(CFG + "/variables.cfg"))
        self.assertTrue(p.move(CFG + "/client.cfg", CFG + "/client.old"))
        self.assertEqual(p.run(["systemctl", "enable", "x"]).returncode, 0)
        p.save(FTB + "/record.json")
        self.assertEqual(fakeroot.snapshot(self.root), before)
        self.assertEqual(self.calls(), [])
        self.assertTrue(self.lines)
        for ln in self.lines:
            self.assertTrue(ln.startswith("would "), ln)
        # undo in a dry run changes nothing either
        real = self.plan()
        real.write(FTB + "/a.cfg", "a\n")
        real.run(["systemctl", "enable", "x"], undo=["systemctl", "disable",
                                                     "x"])
        before = fakeroot.snapshot(self.root)
        del self.lines[:]
        self.assertEqual(self.undo(real.record, dry_run=True), [])
        self.assertEqual(fakeroot.snapshot(self.root), before)
        self.assertEqual(self.calls(), ["enable x"])
        self.assertTrue(self.lines)
        for ln in self.lines:
            self.assertTrue(ln.startswith("would "), ln)


class Record(Base):
    def test_record_saved_after_each_action(self):
        rp = FTB + "/install.json"
        p = self.plan(record_path=rp)

        def on_disk():
            with open(self.real(rp)) as f:
                return json.load(f)
        p.add_line(PRINTER, INCLUDE, where="include")
        self.assertEqual(on_disk(), p.record)
        p.write(LIDAR_CFG, "[lidar]\n")
        self.assertEqual(on_disk(), p.record)
        p.link(self.src["lidar.py"], PLUGINS + "/lidar.py")
        self.assertEqual(on_disk(), p.record)
        p.run(["systemctl", "start", "x"])
        self.assertEqual(on_disk(), p.record)
        done = list(p.record)
        self.put(PLUGINS + "/lidar_checks.py", "# not ours\n")
        with self.assertRaises(actions.PlanError):
            p.link(self.src["lidar_checks.py"], PLUGINS + "/lidar_checks.py")
        # what was done before the failure, and nothing else
        self.assertEqual(on_disk(), done)
        # (no mkdir: the backup of printer.cfg made freethebeam/ first, and
        # that one is not undone, it keeps the backups)
        self.assertEqual([e["op"] for e in on_disk()],
                         ["add_line", "write", "link", "run"])
        p.save(FTB + "/copy.json")
        with open(self.real(FTB + "/copy.json")) as f:
            self.assertEqual(json.load(f), done)

    def test_base_record_in_the_record_file(self):
        # an upgrade after an install: the file on disk is the whole history
        before = self.snap()
        old = self.plan()
        old.write(LIDAR_CFG, "[lidar]\nx_dir: 1\n")
        old.add_line(EXCLUDE, "lidar.py")
        base = json.loads(json.dumps(old.record))
        rp = FTB + "/install-record.json"
        p = self.plan(stamp="20261224-000000", prev_hashes=old.hashes,
                      base_record=base, record_path=rp)

        def on_disk():
            with open(self.real(rp)) as f:
                return json.load(f)
        self.assertEqual(p.write(LIDAR_CFG, "[lidar]\nx_dir: -1\n"),
                         "written")
        self.assertEqual(on_disk(), base + p.record)
        p.add_line(PRINTER, INCLUDE, where="include")
        self.assertEqual(on_disk(), base + p.record)
        # .record is this plan's own
        self.assertEqual([e["op"] for e in p.record], ["write", "add_line"])
        self.assertEqual(p.record[0]["path"], LIDAR_CFG)
        p.save(FTB + "/copy.json")
        with open(self.real(FTB + "/copy.json")) as f:
            self.assertEqual(json.load(f), base + p.record)
        # undoing the file takes back both runs
        history = on_disk()
        for n in (rp, FTB + "/copy.json"):
            os.unlink(self.real(n))
        self.assertEqual(self.undo(history), [])
        self.assertEqual(self.snap(), before)


class Undo(Base):
    EXTRA = {PLUGINS.lstrip("/") + "/lidar.py": "# another checkout\n"}

    def test_undo_restores_tree(self):
        before = self.snap()
        p = self.plan()
        self.assertTrue(p.mkdir(FTB))
        self.assertTrue(p.mkdir(CFG + "/extra.d"))
        self.assertFalse(p.mkdir(CFG))
        p.write(LIDAR_CFG, "[lidar]\nx_dir: 1\n")
        p.write(FTB + "/sub/deep.cfg", "[x]\n")
        p.write(CFG + "/moonraker.conf", "[server]\nhost: 127.0.0.1\n",
                managed=False)
        p.link(self.src["lidar.py"], PLUGINS + "/lidar.py", replace=True)
        p.link(self.src["lidar_checks.py"], PLUGINS + "/lidar_checks.py")
        p.add_line(PRINTER, INCLUDE, where="include")
        p.add_line(EXCLUDE, "lidar.py")
        p.add_line(EXCLUDE, "lidar_checks.py")
        p.add_line(ASVC, "lidar-direct")
        p.run(["systemctl", "enable", "lidar-direct"],
              undo=["systemctl", "disable", "lidar-direct"])
        self.assertNotEqual(self.snap(), before)
        self.assertIn(INCLUDE, self.read(PRINTER))
        # through JSON, as install.json keeps it
        record = json.loads(json.dumps(p.record))
        del self.lines[:]
        self.assertEqual(self.undo(record), [])
        self.assertEqual(self.snap(), before)
        self.assertFalse(os.path.exists(self.real(CFG + "/extra.d")))
        self.assertFalse(os.path.exists(self.real(FTB + "/sub")))
        # the backups stay
        self.assertTrue(os.path.isdir(self.real(BACKUP)))
        self.assertEqual(self.calls(), ["enable lidar-direct",
                                        "disable lidar-direct"])
        # undoing again finds everything undone and changes nothing
        self.assertEqual(self.undo(record), [])
        self.assertEqual(self.snap(), before)

    def test_undo_remove_and_move(self):
        before = self.snap()
        p = self.plan()
        self.assertTrue(p.remove(CFG + "/variables.cfg"))
        self.assertFalse(p.remove(CFG + "/variables.cfg"))
        self.assertTrue(p.move(CFG + "/client.cfg", CFG + "/old/client.cfg"))
        self.assertFalse(os.path.exists(self.real(CFG + "/variables.cfg")))
        self.assertEqual(self.read(CFG + "/old/client.cfg"),
                         fakeroot.K1_FILES[
                             "usr/data/printer_data/config/client.cfg"])
        with self.assertRaises(actions.PlanError):
            p.move(CFG + "/tuning.cfg", CFG + "/old/client.cfg")
        # a dry run first: the folder is empty once the file is back
        now = fakeroot.snapshot(self.root)
        self.assertEqual(self.undo(p.record, dry_run=True), [])
        self.assertIn("would remove %s/old/" % (CFG,), self.lines)
        self.assertEqual(fakeroot.snapshot(self.root), now)
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)
        self.assertFalse(os.path.exists(self.real(CFG + "/old")))
        # a second undo finds it all put back
        self.assertEqual(self.undo(p.record), [])
        self.assertEqual(self.snap(), before)

    def test_undo_leaves_what_changed(self):
        p = self.plan()
        p.write(LIDAR_CFG, "[lidar]\n")
        p.write(CFG + "/moonraker.conf", "ours\n", managed=False)
        p.link(self.src["lidar_checks.py"], PLUGINS + "/lidar_checks.py")
        p.link(self.src["filament_store.py"],
               PLUGINS + "/filament_store.py")
        self.put(LIDAR_CFG, "[lidar]\n# mine\n")
        self.put(CFG + "/moonraker.conf", "theirs\n")
        os.unlink(self.real(PLUGINS + "/lidar_checks.py"))
        os.symlink("/elsewhere", self.real(PLUGINS + "/lidar_checks.py"))
        os.unlink(self.real(PLUGINS + "/filament_store.py"))
        left = self.undo(p.record)
        self.assertEqual(len(left), 3)
        for path, piece in ((LIDAR_CFG, "[lidar]\n# mine\n"),
                            (CFG + "/moonraker.conf", "theirs\n")):
            self.assertTrue(any(x.startswith(path) for x in left), left)
            self.assertEqual(self.read(path), piece)
        self.assertTrue(any(x.startswith(PLUGINS + "/lidar_checks.py")
                            for x in left), left)
        self.assertEqual(os.readlink(self.real(PLUGINS + "/lidar_checks.py")),
                         "/elsewhere")

    def test_dry_run_undo_of_install_and_upgrade(self):
        other = os.path.join(self.repo, "other", "lidar_checks.py")
        os.makedirs(os.path.dirname(other))
        with open(other, "w") as f:
            f.write("# another checkout\n")
        old = self.plan()
        old.write(LIDAR_CFG, "[lidar]\nx_dir: 1\n")
        old.write(FTB + "/macros.cfg", "[gcode_macro A]\n")
        old.write(FTB + "/sub/deeper/x.cfg", "[x]\n")
        old.write(CFG + "/moonraker.conf", "ours 1\n", managed=False)
        old.link(self.src["lidar_checks.py"], PLUGINS + "/lidar_checks.py")
        old.add_line(EXCLUDE, "lidar.py")
        old.add_line(ASVC, "lidar-direct")
        up = self.plan(stamp="20261224-000000", prev_hashes=old.hashes)
        self.assertEqual(up.write(LIDAR_CFG, "[lidar]\nx_dir: -1\n"),
                         "written")
        # twice in one run
        up.write(CFG + "/moonraker.conf", "ours 2\n", managed=False)
        up.write(CFG + "/moonraker.conf", "ours 3\n", managed=False)
        up.link(other, PLUGINS + "/lidar_checks.py", replace=True)
        up.link(self.src["lidar.py"], PLUGINS + "/lidar.py", replace=True)
        up.add_line(EXCLUDE, "lidar_checks.py")
        up.add_line(ASVC, "lidar-helper")
        # the user's own edit: the one thing an undo leaves
        self.put(FTB + "/macros.cfg", "[gcode_macro A]\n# mine\n")
        history = json.loads(json.dumps(old.record + up.record))
        before = fakeroot.snapshot(self.root)
        del self.lines[:]
        dry = self.undo(history, dry_run=True)
        self.assertEqual(fakeroot.snapshot(self.root), before)
        # a new file emptied on the way is gone at the end, and so are
        # the folders emptied on the way
        self.assertIn("would remove %s (empty)" % (ASVC,), self.lines)
        self.assertIn("would remove %s/sub/" % (FTB,), self.lines)
        real = self.undo(history)
        self.assertEqual(dry, real)
        self.assertEqual(len(real), 1)
        self.assertTrue(real[0].startswith(FTB + "/macros.cfg"), real)
        self.assertFalse(os.path.exists(self.real(ASVC)))

    def dry_and_real(self, record):
        """(lines, left) of a dry-run undo, then of the real one."""
        del self.lines[:]
        now = fakeroot.snapshot(self.root)
        dry = self.undo(record, dry_run=True)
        self.assertEqual(fakeroot.snapshot(self.root), now)
        dry_lines = list(self.lines)
        del self.lines[:]
        real = self.undo(record)
        return (dry_lines, dry), (list(self.lines), real)

    def test_dry_run_undo_of_a_folder_move(self):
        x, y = CFG + "/x", CFG + "/y"
        before = self.snap()
        p = self.plan()
        p.write(x + "/a.cfg", "[a]\n")
        p.move(x, y)
        dry, real = self.dry_and_real(p.record)
        self.assertEqual(dry, (["would move %s back to %s" % (y, x),
                                "would remove %s/a.cfg" % (x,),
                                "would remove %s/" % (x,)], []))
        self.assertEqual(real, (["moved %s back to %s" % (y, x),
                                 "removed %s/a.cfg" % (x,),
                                 "removed %s/" % (x,)], []))
        self.assertEqual(self.snap(), before)

    def test_dry_run_undo_of_a_folder_remove(self):
        x = CFG + "/x"
        before = self.snap()
        p = self.plan()
        p.write(x + "/a.cfg", "[a]\n")
        p.remove(x)
        dry, real = self.dry_and_real(p.record)
        self.assertEqual(dry, (["would restore %s from %s" % (x, BACKUP + x),
                                "would remove %s/a.cfg" % (x,),
                                "would remove %s/" % (x,)], []))
        self.assertEqual(real, (["restored %s" % (x,),
                                 "removed %s/a.cfg" % (x,),
                                 "removed %s/" % (x,)], []))
        self.assertEqual(self.snap(), before)

    def test_dry_run_undo_makes_the_folders_a_restore_makes(self):
        d, other = CFG + "/d", os.path.join(self.repo, "other.py")
        with open(other, "w") as f:
            f.write("# other\n")
        before = self.snap()
        old = self.plan()
        old.link(self.src["lidar.py"], d + "/l.py")
        up = self.plan(stamp="20261224-000000")
        up.link(other, d + "/l.py", replace=True)
        # the user deletes the folder: the restore makes it again
        shutil.rmtree(self.real(d))
        backup = FTB + "/backup/20261224-000000" + d + "/l.py"
        dry, real = self.dry_and_real(old.record + up.record)
        self.assertEqual(dry, (["would restore %s/l.py from %s" % (d, backup),
                                "would remove link %s/l.py" % (d,),
                                "would remove %s/" % (d,)], []))
        self.assertEqual(real, (["restored %s/l.py" % (d,),
                                 "removed link %s/l.py" % (d,),
                                 "removed %s/" % (d,)], []))
        self.assertEqual(self.snap(), before)

    def test_dry_run_undo_makes_the_folders_a_move_makes(self):
        a, c = CFG + "/a", CFG + "/c.cfg"
        before = self.snap()
        p = self.plan()
        p.write(a + "/b.cfg", "[b]\n")
        p.move(a + "/b.cfg", c)
        # the user removes the empty folder: moving back makes it again
        os.rmdir(self.real(a))
        dry, real = self.dry_and_real(p.record)
        self.assertEqual(dry, (["would move %s back to %s/b.cfg" % (c, a),
                                "would remove %s/b.cfg" % (a,),
                                "would remove %s/" % (a,)], []))
        self.assertEqual(real, (["moved %s back to %s/b.cfg" % (c, a),
                                 "removed %s/b.cfg" % (a,),
                                 "removed %s/" % (a,)], []))
        self.assertEqual(self.snap(), before)

    def test_undo_leaves_a_link_in_place_of_a_new_file(self):
        p = self.plan()
        p.write(LIDAR_CFG, "[lidar]\n")
        # the user keeps the file in their own repo now, same content
        self.put("/usr/data/cfgrepo/lidar.cfg", "[lidar]\n")
        os.unlink(self.real(LIDAR_CFG))
        os.symlink("/usr/data/cfgrepo/lidar.cfg", self.real(LIDAR_CFG))
        left = self.undo(p.record)
        self.assertEqual(len(left), 1)
        self.assertTrue(left[0].startswith(LIDAR_CFG), left)
        self.assertEqual(os.readlink(self.real(LIDAR_CFG)),
                         "/usr/data/cfgrepo/lidar.cfg")
        self.assertEqual(self.read("/usr/data/cfgrepo/lidar.cfg"),
                         "[lidar]\n")

    def test_undo_tolerates_missing_files(self):
        p = self.plan()
        p.add_line(EXCLUDE, "lidar.py")
        p.write(CFG + "/moonraker.conf", "ours\n", managed=False)
        os.unlink(self.real(EXCLUDE))
        shutil.rmtree(self.real(FTB + "/backup"))
        left = self.undo(p.record)
        self.assertEqual(len(left), 1)
        self.assertTrue(left[0].startswith(CFG + "/moonraker.conf"), left)
        # (in reverse, like everything else)
        self.assertEqual(self.undo([{"op": "nonsense"}, {}]), [
            "unknown action {}", "unknown action {'op': 'nonsense'}"])


if __name__ == "__main__":
    unittest.main()
