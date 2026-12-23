"""The installer's plan of actions. Every change the installer makes to the
target (files, links, one-line edits, folders, commands) goes through a
Plan, which

- in a dry run changes nothing and only says what it would do;
- backs a file up once per run, before its first change, into
  <config>/freethebeam/backup/<stamp>/<its path>;
- keeps a generated file the user edited since the last install and puts
  the new text next to it as <file>.new (the last install's sha256 of each
  file tells the user's edits from ours);
- records every action, and with record_path writes the record to disk
  after each one, so that a run that fails half way can still be undone
  (after base_record, the earlier runs' record: the file is the whole
  history).

undo() walks a record back, and touches only what is still as the
installer left it.

Every path here is a path on the target machine; env.path() puts it under
the root (--root, "/" normally). The one exception is the src of a link:
the checkout, a real path.

Record entries ("new": the path was not there before this run's first
change to it; "backup": where it was backed up then, a target path):
  {"op": "write", "path", "new", "backup", "sha"}
  {"op": "link", "src", "dst", "backup"}
  {"op": "add_line", "path", "line", "where", "new", "backup"[, "nl"]}
  {"op": "remove_line", "path", "line", "where", "backup", "sha", "at",
   "cut", "tail"}
  {"op": "run", "argv", "undo"}
  {"op": "mkdir", "path", "new": True}
  {"op": "remove", "path", "backup"}
  {"op": "move", "src", "dst"}
"""
import functools
import hashlib
import json
import os
import shlex
import shutil
import stat
import subprocess
import time

from . import klipcfg

TAIL = 5            # lines of a failed command's output in its error


class PlanError(Exception):
    pass


# ------------------------------------------------------------- helpers

def _bytes(text):
    if isinstance(text, bytes):
        return text
    return text.encode("utf-8", "surrogateescape")


def sha256(data):
    """sha256 hex of data (bytes, or text as UTF-8)."""
    return hashlib.sha256(_bytes(data)).hexdigest()


def _norm(s):
    return " ".join(s.split())


def _has_line(text, line):
    want = _norm(line)
    return any(_norm(ln) == want for ln in text.splitlines())


def _eol(text):
    return "\r\n" if "\r\n" in text else "\n"


def _cmdline(argv):
    return " ".join(shlex.quote(a) for a in argv)


def _is_root():
    return hasattr(os, "geteuid") and os.geteuid() == 0


def _own_like(real, like):
    """As root, give real (not following a link) the owner of like: files
    the installer makes in the user's config stay the user's."""
    if not _is_root():
        return
    try:
        st = os.stat(like)
        os.lchown(real, st.st_uid, st.st_gid)
    except OSError:
        pass


def _makedirs(real):
    """The folders up to real (a real path), each owned like its parent."""
    missing = []
    d = real
    while not os.path.isdir(d):
        missing.append(d)
        up = os.path.dirname(d)
        if up == d:
            break
        d = up
    for m in reversed(missing):
        os.mkdir(m, 0o755)
        _own_like(m, os.path.dirname(m))


def _follow(env, real):
    """real with its links followed as the target sees them: an absolute
    link target is under the root too."""
    for _ in range(40):
        if not os.path.islink(real):
            return real
        t = os.readlink(real)
        real = env.path(t) if os.path.isabs(t) else \
            os.path.join(os.path.dirname(real), t)
    raise OSError("too many levels of links: %s" % (real,))


def _file_sha(env, real):
    """sha256 of the file at real, None when there is no readable file."""
    try:
        with open(_follow(env, real), "rb") as f:
            return sha256(f.read())
    except OSError:
        return None


def _read_text(real):
    with open(real, "rb") as f:
        return f.read().decode("utf-8", "surrogateescape")


def _put(real, data, mode=None):
    """data (bytes or text) into real at once: a temporary file renamed
    over it, so a link at real is replaced by the file. mode None keeps the
    old file's mode (0644 for a new one). As root, the owner is the old
    file's, or the folder's for a new one."""
    data = _bytes(data)
    old = None
    if os.path.exists(real) and not os.path.islink(real):
        old = os.stat(real)
    if mode is None:
        mode = stat.S_IMODE(old.st_mode) if old else 0o644
    tmp = "%s.ftb-%d.tmp" % (real, os.getpid())
    try:
        with open(tmp, "wb") as f:
            f.write(data)
        os.chmod(tmp, mode)
        if _is_root():
            st = old or os.stat(os.path.dirname(real))
            try:
                os.chown(tmp, st.st_uid, st.st_gid)
            except OSError:
                pass
        os.replace(tmp, real)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _remove(real):
    if os.path.isdir(real) and not os.path.islink(real):
        shutil.rmtree(real)
    else:
        os.unlink(real)


def _copy(src, dst):
    """src (a file, a link as a link, a folder) to dst, which is not there;
    the owner is kept (as root)."""
    _makedirs(os.path.dirname(dst))
    if os.path.islink(src):
        os.symlink(os.readlink(src), dst)
    elif os.path.isdir(src):
        shutil.copytree(src, dst, symlinks=True)
    else:
        shutil.copy2(src, dst)
    _own_like(dst, src)


def _kind(real):
    if os.path.islink(real):
        return "a link to %s" % (os.readlink(real),)
    if os.path.isdir(real):
        return "a folder"
    return "a file"


def _argv(argv, tools):
    """argv with argv[0] replaced by its tools prefix, if it has one."""
    argv = list(argv)
    if tools and argv and argv[0] in tools:
        return list(tools[argv[0]]) + argv[1:]
    return argv


def _exec(argv, tools):
    return subprocess.run(
        _argv(argv, tools), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, encoding="utf-8", errors="replace")


def _tail(r):
    text = (r.stderr or "").strip() or (r.stdout or "").strip()
    lines = text.splitlines()[-TAIL:]
    return "".join("\n  " + ln for ln in lines)


def _drop_last(text, line, nl):
    """text without the last line that is exactly line; nl: the newline
    before it was added with it (the file had no final newline)."""
    lines = text.splitlines(True)
    for i in range(len(lines) - 1, -1, -1):
        if lines[i].rstrip("\r\n") == line:
            head, rest = "".join(lines[:i]), "".join(lines[i + 1:])
            if nl and not rest:
                for e in ("\r\n", "\n"):
                    if head.endswith(e):
                        head = head[:-len(e)]
                        break
            return head + rest
    return text


def _hunk(old, new):
    """(at, cut, tail): old == new[:at] + cut + new[len(new) - tail:]."""
    n = min(len(old), len(new))
    at = 0
    while at < n and old[at] == new[at]:
        at += 1
    tail = 0
    while tail < n - at and old[-1 - tail] == new[-1 - tail]:
        tail += 1
    return at, old[at:len(old) - tail], tail


def _action(fn):
    """A failure of the file system is a PlanError, which stops the run."""
    @functools.wraps(fn)
    def wrapper(self, *args, **kw):
        try:
            return fn(self, *args, **kw)
        except OSError as e:
            raise PlanError("%s %s: %s" % (
                fn.__name__, args[0] if args else "", e))
    return wrapper


# ---------------------------------------------------------------- Plan

class Plan:
    """The actions of one run. Each method changes the target (or, in a
    dry run, says what it would change), prints one line through out and
    records what it did in .record; one that finds nothing to do records
    nothing."""

    def __init__(self, env, dry_run=False, out=print, stamp=None,
                 tools=None, prev_hashes=None, record_path=None,
                 base_record=None):
        self.env = env
        self.dry_run = dry_run
        self.out = out
        self.stamp = stamp or time.strftime("%Y%m%d-%H%M%S")
        self.tools = dict(tools or {})
        self.prev_hashes = dict(prev_hashes or {})
        self.record_path = record_path
        # the earlier runs' record: the files written hold it first
        self.base_record = list(base_record or [])
        self.record = []        # this run's own
        self.hashes = {}
        self._first = {}        # path -> its backup (None: was not there)
        self._dirs = set()      # dry run: the folders it would have made

    @property
    def backup_dir(self):
        """This run's backup folder (a target path)."""
        if self.env.ftb_dir is None:
            return None
        return self.env.ftb_dir + "/backup/" + self.stamp

    # ------------------------------------------------------- internals

    def _say(self, done, would):
        self.out(would if self.dry_run else done)

    def _add(self, entry):
        self.record.append(entry)
        if self.record_path and not self.dry_run:
            self._dump(self.record_path)

    def _dump(self, path):
        real = self.env.path(path)
        _makedirs(os.path.dirname(real))
        _put(real, json.dumps(self.base_record + self.record, indent=1)
             + "\n", 0o644)

    def _backup(self, path, follow=False):
        """Back path up before this run's first change to it (a link as a
        link; follow: the file it points to). Returns the backup, None if
        path was not there before this run."""
        if path in self._first:
            return self._first[path]
        real = self.env.path(path)
        b = None
        if os.path.lexists(real):
            bd = self.backup_dir
            if bd is None:
                raise PlanError("no config folder to keep the backup of %s"
                                " in" % (path,))
            if bd == path or bd.startswith(path.rstrip("/") + "/"):
                raise PlanError("%s holds the backups: it cannot be backed"
                                " up itself" % (path,))
            b = base = bd + "/" + path.lstrip("/")
            n = 1
            # a plan with the same stamp before this one keeps its backup
            while os.path.lexists(self.env.path(b)):
                b = "%s.%d" % (base, n)
                n += 1
            if not self.dry_run:
                _copy(_follow(self.env, real) if follow else real,
                      self.env.path(b))
        self._first[path] = b
        return b

    def _isdir(self, d):
        return os.path.isdir(self.env.path(d)) or \
            (self.dry_run and d in self._dirs)

    def _mkdir(self, path, mode=0o755):
        missing = []
        d = path.rstrip("/") or "/"
        while d != "/" and not self._isdir(d):
            if os.path.lexists(self.env.path(d)):
                raise PlanError("%s is %s, not a folder" % (
                    d, _kind(self.env.path(d))))
            missing.append(d)
            d = os.path.dirname(d)
        for m in reversed(missing):
            if self.dry_run:
                self._dirs.add(m)
            else:
                real = self.env.path(m)
                os.mkdir(real, mode)
                _own_like(real, os.path.dirname(real))
            self._say("made %s/" % (m,), "would make %s/" % (m,))
            self._add({"op": "mkdir", "path": m, "new": True})
        return bool(missing)

    def _parents(self, path):
        self._mkdir(os.path.dirname(path))

    def _text(self, path):
        return _read_text(_follow(self.env, self.env.path(path)))

    def _write(self, path, text, mode, managed, quiet=False):
        data = _bytes(text)
        new_sha = sha256(data)
        real = self.env.path(path)
        if os.path.isdir(real) and not os.path.islink(real):
            raise PlanError("%s is a folder, not a file" % (path,))
        there = os.path.lexists(real)
        cur = _file_sha(self.env, real) if there else None
        if cur == new_sha:
            if managed:
                self.hashes[path] = new_sha
            if not self.dry_run and not os.path.islink(real) and \
                    stat.S_IMODE(os.stat(real).st_mode) != mode:
                os.chmod(real, mode)
            return "same"
        if managed and there and cur != self.prev_hashes.get(path):
            # edited since we wrote it (or there before us): it stays
            if path in self.prev_hashes:
                self.hashes[path] = self.prev_hashes[path]
            self._write(path + ".new", data, mode, False, quiet=True)
            self._say("kept %s (yours; new version in %s.new)" % (path, path),
                      "would keep %s (yours; new version in %s.new)" % (
                          path, path))
            return "kept"
        backup = self._backup(path)
        self._parents(path)
        if not self.dry_run:
            _put(real, data, mode)
        if managed:
            self.hashes[path] = new_sha
        if not quiet:
            self._say("wrote %s" % (path,), "would write %s" % (path,))
        self._add({"op": "write", "path": path, "new": backup is None,
                   "backup": backup, "sha": new_sha})
        return "written"

    # --------------------------------------------------------- actions

    @_action
    def write(self, path, text, mode=0o644, managed=True):
        """Write text to path: "written", "same" (it has that text already)
        or "kept" (managed, and the user's edit since the last install, or a
        file of theirs: it stays, the text goes to path.new). managed=False
        (units, rules, init scripts) always writes."""
        return self._write(path, text, mode, managed)

    @_action
    def link(self, src, dst, replace=False):
        """A link at dst to src (a real path): "linked", or "same" if it is
        there already. Anything else at dst stops the run (PlanError),
        unless replace: then it is backed up and replaced."""
        real = self.env.path(dst)
        if os.path.islink(real) and os.readlink(real) == src:
            return "same"
        if os.path.lexists(real) and not replace:
            raise PlanError(
                "%s is there already (%s, not a link to %s): give --replace"
                " to back it up and replace it" % (dst, _kind(real), src))
        backup = self._backup(dst)
        self._parents(dst)
        if not self.dry_run:
            if os.path.lexists(real):
                _remove(real)
            os.symlink(src, real)
            _own_like(real, os.path.dirname(real))
        self._say("linked %s -> %s" % (dst, src),
                  "would link %s -> %s" % (dst, src))
        self._add({"op": "link", "src": src, "dst": dst, "backup": backup})
        return "linked"

    @_action
    def add_line(self, path, line, where="end"):
        """Add line to path unless it is there (spacing aside): where="end"
        appends it (a missing file is made), "include" puts it before the
        SAVE_CONFIG block with a comment (klipcfg.add_include). True if it
        changed the file."""
        if where not in ("end", "include"):
            raise ValueError("where: %r" % (where,))
        real = self.env.path(path)
        there = os.path.lexists(real)
        if not there and where == "include":
            raise PlanError("no %s to add %s to" % (path, line))
        text = self._text(path) if there else ""
        nl = False
        if where == "include":
            new = klipcfg.add_include(text, line)
        elif _has_line(text, line):
            new = text
        else:
            eol = _eol(text)
            nl = bool(text) and not text.endswith("\n")
            new = text + (eol if nl else "") + line + eol
        if new == text:
            return False
        backup = self._backup(path, follow=True)
        self._parents(path)
        if not self.dry_run:
            _put(_follow(self.env, real), new)
        self._say("added %s to %s" % (line, path),
                  "would add %s to %s" % (line, path))
        e = {"op": "add_line", "path": path, "line": line, "where": where,
             "new": backup is None, "backup": backup}
        if where == "end":
            e["nl"] = nl
        self._add(e)
        return True

    @_action
    def remove_line(self, path, line, where="end"):
        """Take line out of path (where="include": what add_line put in,
        klipcfg.remove_line; "end": every line equal to it, spacing aside).
        True if it changed the file."""
        if where not in ("end", "include"):
            raise ValueError("where: %r" % (where,))
        real = self.env.path(path)
        if not os.path.lexists(real):
            return False
        text = self._text(path)
        if where == "include":
            new = klipcfg.remove_line(text, line)
        else:
            new = "".join(ln for ln in text.splitlines(True)
                          if _norm(ln) != _norm(line))
        if new == text:
            return False
        backup = self._backup(path, follow=True)
        if not self.dry_run:
            _put(_follow(self.env, real), new)
        self._say("removed %s from %s" % (line, path),
                  "would remove %s from %s" % (line, path))
        at, cut, tail = _hunk(text, new)
        self._add({"op": "remove_line", "path": path, "line": line,
                   "where": where, "backup": backup, "sha": sha256(new),
                   "at": at, "cut": cut, "tail": tail})
        return True

    def run(self, argv, undo=None, check=True):
        """Run argv (no shell; argv[0] through tools). undo: the command
        that takes it back, run by undo(). A failure (with check) stops the
        run; the command is in the record all the same, its undo may be
        needed. Returns the CompletedProcess (output as text)."""
        argv = [str(a) for a in argv]
        undo = None if undo is None else [str(a) for a in undo]
        cmd = _cmdline(argv)
        entry = {"op": "run", "argv": argv, "undo": undo}
        if self.dry_run:
            self._say("", "would run %s" % (cmd,))
            self._add(entry)
            return subprocess.CompletedProcess(argv, 0, "", "")
        try:
            r = _exec(argv, self.tools)
        except OSError as e:
            raise PlanError("%s: %s" % (cmd, e))
        self._say("ran %s" % (cmd,), "")
        try:
            self._add(entry)
        except OSError as e:
            raise PlanError("record %s: %s" % (self.record_path, e))
        if check and r.returncode != 0:
            raise PlanError("%s: exit status %d%s" % (
                cmd, r.returncode, _tail(r)))
        return r

    @_action
    def mkdir(self, path, mode=0o755):
        """The folder path (and the ones above it). True if it made any."""
        return self._mkdir(path, mode)

    @_action
    def remove(self, path):
        """Back path up (a file, a link or a folder) and remove it. True if
        it was there."""
        real = self.env.path(path)
        if not os.path.lexists(real):
            return False
        backup = self._backup(path)
        if not self.dry_run:
            _remove(real)
        self._say("removed %s" % (path,), "would remove %s" % (path,))
        self._add({"op": "remove", "path": path, "backup": backup})
        return True

    @_action
    def move(self, src, dst):
        """Move src to dst (nothing may be at dst). True if src was there."""
        rs, rd = self.env.path(src), self.env.path(dst)
        if not os.path.lexists(rs):
            return False
        if os.path.lexists(rd):
            raise PlanError("%s is there already (%s): not moving %s over"
                            " it" % (dst, _kind(rd), src))
        self._parents(dst)
        if not self.dry_run:
            shutil.move(rs, rd)
        self._say("moved %s to %s" % (src, dst),
                  "would move %s to %s" % (src, dst))
        self._add({"op": "move", "src": src, "dst": dst})
        return True

    @_action
    def save(self, path):
        """base_record + the record as JSON at path (not in a dry run)."""
        if not self.dry_run:
            self._dump(path)


# ---------------------------------------------------------------- undo

class _View:
    """The target as undo sees it. A dry run changes nothing on disk, so
    what undo would have done so far is laid over the disk: {real path:
    tree, or None (not there)} for the path and everything below it. A
    tree is ("file", bytes), ("link", target) or ("dir", [(name, tree)]
    sorted by name). Without anything laid over, it is the disk."""

    def __init__(self, env):
        self.env = env
        self.over = {}

    def _over(self, real):
        """(True, tree) if real is at or below something laid over."""
        p, names = real, []
        while p not in self.over:
            up = os.path.dirname(p)
            if up == p:
                return False, None
            names.append(os.path.basename(p))
            p = up
        t = self.over[p]
        for n in reversed(names):
            if t is None or t[0] != "dir":
                return True, None
            t = dict(t[1]).get(n)
        return True, t

    def lay(self, real, tree):
        below = real.rstrip("/") + "/"
        for p in [p for p in self.over if p.startswith(below)]:
            del self.over[p]
        self.over[real] = tree

    def kind(self, real):
        """One of "file", "link", "dir", or None (not there)."""
        hit, t = self._over(real)
        if hit:
            return t[0] if t else None
        if os.path.islink(real):
            return "link"
        if os.path.isdir(real):
            return "dir"
        return "file" if os.path.exists(real) else None

    def what(self, real):
        k = self.kind(real)
        if k == "link":
            return "a link to %s" % (self.readlink(real),)
        return {"dir": "a folder", "file": "a file"}.get(k, "nothing")

    def readlink(self, real):
        hit, t = self._over(real)
        return t[1] if hit else os.readlink(real)

    def read(self, real):
        """The bytes of the file at real (not following a link)."""
        hit, t = self._over(real)
        if not hit:
            with open(real, "rb") as f:
                return f.read()
        if not t or t[0] != "file":
            raise OSError("not a file: %s" % (real,))
        return t[1]

    def text(self, real):
        return self.read(real).decode("utf-8", "surrogateescape")

    def lay_parents(self, real):
        """Lay the folders above real that are not there, as _makedirs
        would make them."""
        missing = []
        d = os.path.dirname(real)
        while self.kind(d) is None and os.path.dirname(d) != d:
            missing.append(d)
            d = os.path.dirname(d)
        for m in reversed(missing):
            self.lay(m, ("dir", []))

    def listdir(self, real):
        """The names in the folder real: what is on disk, or in what was
        laid over it, and what was laid over in it since."""
        hit, t = self._over(real)
        if hit:
            names = set(n for n, _ in t[1]) if t and t[0] == "dir" else set()
        else:
            names = set(os.listdir(real))
        for p, t in self.over.items():
            if os.path.dirname(p) == real:
                if t is None:
                    names.discard(os.path.basename(p))
                else:
                    names.add(os.path.basename(p))
        return sorted(names)

    def tree(self, real):
        """The tree at real, None if nothing is there."""
        k = self.kind(real)
        if k == "link":
            return ("link", self.readlink(real))
        if k == "file":
            return ("file", self.read(real))
        if k == "dir":
            return ("dir", [(n, self.tree(os.path.join(real, n)))
                            for n in self.listdir(real)])
        return None

    def same(self, a, b):
        try:
            ta = self.tree(a)
            return ta is not None and ta == self.tree(b)
        except OSError:
            return False

    def follow(self, real):
        """real with its links followed (as _follow)."""
        for _ in range(40):
            if self.kind(real) != "link":
                return real
            t = self.readlink(real)
            real = self.env.path(t) if os.path.isabs(t) else \
                os.path.join(os.path.dirname(real), t)
        raise OSError("too many levels of links: %s" % (real,))

    def sha(self, real):
        """sha256 of the file at real (links followed), None if none."""
        try:
            r = self.follow(real)
            return sha256(self.read(r)) if self.kind(r) == "file" else None
        except OSError:
            return None


class _Undo:
    def __init__(self, env, out, tools, dry_run):
        self.env, self.out, self.tools, self.dry_run = \
            env, out, tools, dry_run
        self.v = _View(env)
        self.left = []
        self._left = set()

    def say(self, done, would):
        self.out(would if self.dry_run else done)

    def leave(self, what, why):
        self.say("left %s (%s)" % (what, why),
                 "would leave %s (%s)" % (what, why))
        if what not in self._left:
            self._left.add(what)
            self.left.append("%s (%s)" % (what, why))

    def one(self, e):
        op = e.get("op") if isinstance(e, dict) else None
        fn = getattr(self, "u_" + op, None) if isinstance(op, str) else None
        if fn is None:
            what = "unknown action %r" % (e,)
            self.say(what, "would skip " + what)
            self.left.append(what)
            return
        try:
            fn(e)
        except (OSError, KeyError, TypeError, ValueError) as ex:
            what = e.get("path") or e.get("dst") or repr(e)
            self.leave(what, "could not undo %s: %s" % (op, ex))

    # what undo changes: on disk, or in a dry run laid over it

    def _unlink(self, real):
        if self.dry_run:
            self.v.lay(real, None)
        else:
            os.unlink(real)

    def _rmdir(self, real):
        if self.dry_run:
            self.v.lay(real, None)
        else:
            os.rmdir(real)

    def _put(self, real, text):
        if self.dry_run:
            self.v.lay(real, ("file", _bytes(text)))
        else:
            _put(real, text)

    def _restore(self, path, backup):
        """Put backup back at path (whatever is there goes)."""
        real, breal = self.env.path(path), self.env.path(backup)
        self.say("restored %s" % (path,),
                 "would restore %s from %s" % (path, backup))
        if self.dry_run:
            tree = self.v.tree(breal)
            self.v.lay_parents(real)
            self.v.lay(real, tree)
        else:
            if os.path.lexists(real):
                _remove(real)
            _copy(breal, real)

    def _move(self, rd, rs):
        if self.dry_run:
            tree = self.v.tree(rd)
            self.v.lay_parents(rs)
            self.v.lay(rs, tree)
            self.v.lay(rd, None)
        else:
            _makedirs(os.path.dirname(rs))
            shutil.move(rd, rs)

    # one per op

    def u_write(self, e):
        path, backup, sha = e["path"], e.get("backup"), e["sha"]
        v, real = self.v, self.env.path(path)
        kind = v.kind(real)
        if backup is None:
            if kind is None:
                return
            # (a link there is the user's, whatever it points to)
            if kind == "file" and v.sha(real) == sha:
                self.say("removed %s" % (path,), "would remove %s" % (path,))
                self._unlink(real)
            else:
                self.leave(path, "changed since FreeTheBeam wrote it")
            return
        breal = self.env.path(backup)
        if v.kind(breal) is None:
            self.leave(path, "its backup %s is gone" % (backup,))
        elif kind is not None and v.same(real, breal):
            # put back already (by a later change to it in that run, or an
            # undo before this one)
            pass
        elif kind is None:
            self.leave(path, "gone; the one from before is in %s" % (backup,))
        elif kind != "file" or v.sha(real) != sha:
            self.leave(path, "changed since FreeTheBeam wrote it; the one"
                       " from before is in %s" % (backup,))
        else:
            self._restore(path, backup)

    def u_link(self, e):
        src, dst, backup = e["src"], e["dst"], e.get("backup")
        v, real = self.v, self.env.path(dst)
        kind = v.kind(real)
        if kind == "link" and v.readlink(real) == src:
            self.say("removed link %s" % (dst,),
                     "would remove link %s" % (dst,))
            self._unlink(real)
        elif kind is not None:
            # (the one from before, put back already: nothing to do)
            if not (backup and v.same(real, self.env.path(backup))):
                self.leave(dst, "not FreeTheBeam's link any more: %s"
                           % (v.what(real),))
            return
        if backup:
            if v.kind(self.env.path(backup)) is not None:
                self._restore(dst, backup)
            else:
                self.leave(dst, "its backup %s is gone" % (backup,))

    def u_add_line(self, e):
        path, line, where = e["path"], e["line"], e.get("where", "end")
        v, real = self.v, self.env.path(path)
        if v.kind(real) is None:
            return
        target = v.follow(real)
        text = v.text(target)
        if where == "include":
            new = klipcfg.remove_line(text, line)
        else:
            new = _drop_last(text, line, e.get("nl"))
        if new != text:
            self.say("removed %s from %s" % (line, path),
                     "would remove %s from %s" % (line, path))
            self._put(target, new)
        if e.get("new") and new == "":
            self.say("removed %s (empty)" % (path,),
                     "would remove %s (empty)" % (path,))
            self._unlink(real)

    def u_remove_line(self, e):
        path, line, where = e["path"], e["line"], e.get("where", "end")
        v, real = self.v, self.env.path(path)
        if v.kind(real) is None:
            self.leave(path, "gone: %s not put back" % (line,))
            return
        target = v.follow(real)
        text = v.text(target)
        if sha256(text) == e["sha"]:
            tail = e["tail"]
            old = text[:e["at"]] + e["cut"] + text[len(text) - tail:]
        elif _has_line(text, line):
            return
        elif where == "include":
            old = klipcfg.add_include(text, line)
        else:
            eol = _eol(text)
            old = text + ("" if not text or text.endswith("\n") else eol) \
                + line + eol
        self.say("put %s back into %s" % (line, path),
                 "would put %s back into %s" % (line, path))
        self._put(target, old)

    def u_run(self, e):
        argv = e.get("undo")
        if not argv:
            return
        cmd = _cmdline(argv)
        if self.dry_run:
            self.say("", "would run %s" % (cmd,))
            return
        try:
            r = _exec(argv, self.tools)
        except OSError as ex:
            self.leave(cmd, "could not run it: %s" % (ex,))
            return
        if r.returncode != 0:
            self.leave(cmd, "failed, exit status %d%s" % (
                r.returncode, _tail(r)))
            return
        self.say("ran %s" % (cmd,), "")

    def u_mkdir(self, e):
        if not e.get("new"):
            return
        path = e["path"]
        v, real = self.v, self.env.path(path)
        if v.kind(real) != "dir":
            return
        if v.listdir(real):
            self.say("kept %s/ (not empty)" % (path,),
                     "would keep %s/ (not empty)" % (path,))
            return
        self.say("removed %s/" % (path,), "would remove %s/" % (path,))
        self._rmdir(real)

    def u_remove(self, e):
        path, backup = e["path"], e.get("backup")
        if backup is None:
            # made earlier in that run: the earlier action undoes it
            return
        v, real, breal = self.v, self.env.path(path), self.env.path(backup)
        if v.kind(real) is not None:
            # (or it is the one from before, put back already)
            if not v.same(real, breal):
                self.leave(path, "something is there again; the removed one"
                           " is in %s" % (backup,))
        elif v.kind(breal) is None:
            self.leave(path, "its backup %s is gone" % (backup,))
        else:
            self._restore(path, backup)

    def u_move(self, e):
        src, dst = e["src"], e["dst"]
        v, rs, rd = self.v, self.env.path(src), self.env.path(dst)
        if v.kind(rd) is not None and v.kind(rs) is None:
            self.say("moved %s back to %s" % (dst, src),
                     "would move %s back to %s" % (dst, src))
            self._move(rd, rs)
        elif v.kind(rd) is not None:
            self.leave(dst, "not moved back: %s is there again" % (src,))
        elif v.kind(rs) is None:
            self.leave(src, "not moved back: %s is gone" % (dst,))


def undo(env, record, out=print, tools=None, dry_run=False):
    """Undo record (a Plan's .record, or a dict with one under "record"),
    last action first. What changed since is left as it is: undo never
    stops on a missing or changed file, it says so and goes on. Returns
    what it left in place, as "<path or command> (<why>)"."""
    if isinstance(record, dict):
        record = record.get("record") or []
    u = _Undo(env, out, tools, dry_run)
    for e in reversed(list(record)):
        u.one(e)
    return u.left
