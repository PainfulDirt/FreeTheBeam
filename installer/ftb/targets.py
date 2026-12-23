"""What the installer does on each target, as the actions of a Plan (so a
dry run shows them and uninstall takes them back): install (also upgrade),
uninstall, check, and the helper computer.

Both targets: the plugin links into Klipper (and their names in Klipper's
.git/info/exclude), the generated files in <config>/freethebeam/, the include
in printer.cfg (and moonraker.conf).
- k1: /etc/init.d/S57freethebeam runs k1max/lidar-start.sh at boot;
  freethebeam/helper-ip names a helper computer for it.
- host: the udev rule pinned to the module's USB serial, the units
  lidar-direct (and lidar-helper) running this checkout, their names in
  moonraker.asvc.

<config>/freethebeam/install.json keeps the version, the answers, the
sha256 of each generated file (the user's edits are told from ours by them)
and the record of every action of every run, for uninstall. During a run
the record is written after each action to install-record.json (the whole
history: the earlier runs' record first), which goes when install.json is
written: one left behind is a run that stopped half way."""
import json
import os
import re
import shlex
import time

from . import actions, ask, detect, generate, moonraker

PLUGINS = ("lidar.py", "lidar_checks.py", "filament_store.py")
INIT = "/etc/init.d/S57freethebeam"
K1_KLIPPER = "/etc/init.d/S55klipper_service"
RULE = "/etc/udev/rules.d/60-creality-lidar.rules"
UNIT_DIR = "/etc/systemd/system"
HELPER_DATA = "/var/lib/lidar-helper"
SOCKET = "/tmp/ai_server_uds"
CAMERA_PORT = 8081
WEBCAM = "LiDAR"
STATE = "install.json"
RECORD = "install-record.json"
# generated files the user may edit (kept, the new one as .new); the others
# are always written again
MANAGED = ("lidar.cfg", "macros.cfg", "hooks.cfg", "moonraker.conf")
# generated only for some answers: an earlier run's goes when not wanted
OPTIONAL = ("hooks.cfg", "moonraker.conf")
SETUP_CHECK = "LIDAR_SETUP_CHECK"


class Refused(Exception):
    """The installer doesn't go on (exit 1); the text says what to do."""


class Error(Exception):
    """Something the installer can't work with (exit 2)."""


# ------------------------------------------------------------ install.json

def version(repo):
    """VERSION of klipper/lidar.py in the checkout, None if not found."""
    try:
        with open(os.path.join(repo, "klipper", "lidar.py")) as f:
            text = f.read()
    except OSError:
        return None
    m = re.search(r"""^VERSION\s*=\s*["']([^"']+)["']""", text, re.M)
    return m.group(1) if m else None


def state_path(env):
    return env.ftb_dir + "/" + STATE


def record_path(env):
    return env.ftb_dir + "/" + RECORD


def _load(env, path, kind):
    real = env.path(path)
    if not os.path.exists(real):
        return None
    try:
        with open(real) as f:
            data = json.load(f)
    except (OSError, ValueError) as e:
        raise Error("%s: %s (move it away to start over)" % (path, e))
    if not isinstance(data, kind):
        raise Error("%s: not what sh install.sh writes (move it away to"
                    " start over)" % (path,))
    return data


def load_state(env):
    """install.json, None when there is none."""
    if env.ftb_dir is None:
        return None
    return _load(env, state_path(env), dict)


def load_pending(env, state=None):
    """The record a run that stopped half way left (install-record.json,
    the whole history), None without one or when install.json is newer."""
    if env.ftb_dir is None:
        return None
    rec = _load(env, record_path(env), list)
    if rec is None:
        return None
    if state is not None and os.path.getmtime(env.path(record_path(env))) \
            < os.path.getmtime(env.path(state_path(env))):
        return None
    return rec


def save_state(env, state):
    """install.json (not through the plan: it holds the plan's record).
    Written at once; as root it gets the folder's owner."""
    real = env.path(state_path(env))
    actions._makedirs(os.path.dirname(real))
    actions._put(real, json.dumps(state, indent=1, sort_keys=True) + "\n",
                 0o644)


def history(env, state):
    """The record of every earlier run: a half-way run's record file (it
    already holds the whole history), else install.json's."""
    pending = load_pending(env, state)
    if pending is not None:
        return pending
    return list((state or {}).get("record") or [])


def new_plan(env, state, dry_run=False, out=print, tools=None):
    """The Plan of an install: the earlier runs' record and file hashes
    first, the record written to install-record.json after each action."""
    base = history(env, state)
    hashes = dict((state or {}).get("hashes") or {})
    # a run that stopped half way wrote files no install.json has the
    # hashes of: they are its own, not the user's
    done = list((state or {}).get("record") or [])
    extra = base[len(done):] if base[:len(done)] == done else base
    for e in extra:
        if isinstance(e, dict) and e.get("op") == "write" and e.get("sha"):
            hashes[e["path"]] = e["sha"]
    return actions.Plan(env, dry_run=dry_run, out=out, tools=tools,
                        prev_hashes=hashes, record_path=record_path(env),
                        base_record=base)


def describe(e):
    """One record entry as a line."""
    op = e.get("op") if isinstance(e, dict) else None
    if op == "write":
        return "wrote " + e["path"]
    if op == "link":
        return "linked %s -> %s" % (e["dst"], e["src"])
    if op == "add_line":
        return "added %s to %s" % (e["line"], e["path"])
    if op == "remove_line":
        return "removed %s from %s" % (e["line"], e["path"])
    if op == "run":
        return "ran " + " ".join(shlex.quote(a) for a in e["argv"])
    if op == "mkdir":
        return "made %s/" % (e["path"],)
    if op == "remove":
        return "removed " + e["path"]
    if op == "move":
        return "moved %s to %s" % (e["src"], e["dst"])
    return repr(e)


def _ours(record, op, path):
    """An earlier run did op on path (so it may take it away again)."""
    return any(isinstance(e, dict) and e.get("op") == op and
               path in (e.get("path"), e.get("dst")) for e in record)


# --------------------------------------------------------------- checks

def _rel(env, path):
    try:
        return os.path.relpath(path, env.path(env.config_dir))
    except ValueError:
        return path


def manual_lidar(env):
    """The user's files with a [lidar] section (a manual install)."""
    return [_rel(env, f) for f in detect.user_files(env, "lidar")]


def foreign_links(env, repo):
    """[(plugin path, what is there)] for the plugin files that are there
    and not this checkout's links."""
    out = []
    for f in PLUGINS:
        dst = env.plugin_dir + "/" + f
        real = env.path(dst)
        if os.path.islink(real) and os.readlink(real) == _src(repo, f):
            continue
        if os.path.lexists(real):
            out.append((dst, actions._kind(real)))
    return out


def precheck(env, repo, replace=False, state=None):
    """Before any change: Refused for what install must not touch without
    --replace; with it, the notes to print."""
    notes = []
    if env.target == "host" and not env.systemd:
        raise Refused(
            "no systemd here (no %s): the driver and the helper run as"
            " systemd services; install by hand instead"
            " (docs/install-other-printer.md)" % (UNIT_DIR,))
    mine = manual_lidar(env) if state is None else []
    if mine:
        if not replace:
            raise Refused(
                "your config has a [lidar] section of its own (%s): a manual"
                " install. Remove it, with the includes of lidar-k1max.cfg /"
                " lidar.example.cfg and your boot line for lidar-start.sh,"
                " then run sh install.sh again; or give --replace to keep it"
                " (freethebeam/lidar.cfg is included after it, so its options"
                " win one by one)" % (", ".join(mine),))
        notes.append("--replace: your [lidar] (%s) stays; freethebeam/"
                     "lidar.cfg is included after it, so its options win"
                     " one by one (next-steps.txt lists them)"
                     % (", ".join(mine),))
    bad = foreign_links(env, repo)
    if bad:
        what = "; ".join("%s (%s)" % b for b in bad)
        if not replace:
            raise Refused(
                "not this checkout's plugin: %s. Run sh install.sh from the"
                " checkout they belong to, or give --replace to back them up"
                " and link this one (%s)" % (what, repo))
        notes.append("--replace: backed up and replaced: " + what)
    return notes


# -------------------------------------------------------------- install

def _src(repo, f):
    return os.path.join(repo, "klipper", f)


def init_script(repo):
    """/etc/init.d/S57freethebeam: lidar-start.sh in the background."""
    start = shlex.quote(repo.rstrip("/") + "/k1max/lidar-start.sh")
    return ("#!/bin/sh\n"
            "# FreeTheBeam: the LiDAR driver at boot (sh install.sh; sh"
            " install.sh uninstall removes it)\n"
            "case \"$1\" in\n"
            "    start|\"\") %s > /dev/null 2>&1 & ;;\n"
            "    restart|reload) %s restart > /dev/null 2>&1 & ;;\n"
            "esac\n"
            "exit 0\n" % (start, start))


def _read(path):
    with open(path) as f:
        return f.read()


def udev_rule(repo, serial):
    """host/60-creality-lidar.rules for the module's USB serial."""
    return _read(os.path.join(repo, "host", "60-creality-lidar.rules")) \
        .replace("MODULE_SERIAL", serial)


def _unit(repo, name, user, execstart, environment=None):
    text = _read(os.path.join(repo, "host", name + ".service"))
    # (the templates are host/install.sh's too)
    text = re.sub(r"Installed by host/install\.sh[^.\n]*\.",
                  "Installed by sh install.sh.", text)
    out = []
    for ln in text.replace("KLIPPER_USER", user).splitlines():
        if ln.startswith("ExecStart="):
            if environment:
                out.append("Environment=" + environment)
            ln = "ExecStart=" + execstart
        out.append(ln)
    return "\n".join(out) + "\n"


def units(env, a, repo):
    """{unit: text}: the host's services, running this checkout."""
    repo = repo.rstrip("/")
    cmd = "/usr/bin/python3 -B %s/driver/lidar-direct.py --socket %s" % (
        repo, SOCKET)
    if a.get("webcam"):
        cmd += " --camera-port %d" % (CAMERA_PORT,)
        if not env.virtual_pins:
            # no LiDAR_Camera switch without virtual pins: always on
            cmd += " --camera-switch none"
    out = {"lidar-direct": _unit(repo, "lidar-direct", env.user, cmd)}
    if a.get("helper") == "same_host":
        out["lidar-helper"] = _unit(
            repo, "lidar-helper", env.user,
            "/usr/bin/python3 %s/helper/lidar_service.py --socket %s"
            " --listen 127.0.0.1:7132 --allow 127.0.0.1 --data %s"
            % (repo, SOCKET, HELPER_DATA),
            environment="PYTHONPATH=%s/klipper" % (repo,))
    return out


def _unit_path(unit):
    return "%s/%s.service" % (UNIT_DIR, unit)


def install(env, a, plan, repo, replace=False, state=None):
    """Install FreeTheBeam on env's target with the answers a, as plan's
    actions; then install.json (not in a dry run). state: the earlier
    install.json. Returns (the new state, the text of next-steps.txt).
    A failed action raises actions.PlanError: the record file has what was
    done."""
    repo = repo.rstrip("/") or "/"
    ftb = env.ftb_dir
    # everything read and made before the first change
    texts, notes = generate.files(env, a, repo)
    host = env.target == "host"
    unit_texts = units(env, a, repo) if host else {}
    rule = udev_rule(repo, a["driver_serial"]) if host else None
    before = plan.base_record

    plan.mkdir(ftb)
    for f in PLUGINS:
        plan.link(_src(repo, f), env.plugin_dir + "/" + f, replace=replace)
    if os.path.isdir(env.path(env.klipper_dir + "/.git")):
        # Moonraker would call Klipper's checkout dirty
        rel = os.path.relpath(env.plugin_dir, env.klipper_dir)
        for f in PLUGINS:
            plan.add_line(env.klipper_dir + "/.git/info/exclude",
                          rel + "/" + f)
    for name, text in texts.items():
        plan.write(ftb + "/" + name, text, managed=name in MANAGED)
    if not env.exists(ftb + "/user.cfg"):
        plan.write(ftb + "/user.cfg", generate.user_cfg())
    for name in OPTIONAL:
        p = ftb + "/" + name
        if name not in texts and env.exists(p) and _ours(before, "write", p):
            plan.remove(p)
    if env.target == "k1":
        p = ftb + "/helper-ip"
        if a.get("helper") == "remote":
            plan.write(p, a["helper_ip"] + "\n", managed=False)
        elif env.exists(p):
            plan.remove(p)
    plan.add_line(env.printer_cfg, generate.INCLUDE, where="include")
    if "moonraker.conf" in texts:
        if env.exists(env.moonraker_conf):
            plan.add_line(env.moonraker_conf, generate.MR_INCLUDE,
                          where="include")
        else:
            plan.out("note: no %s to include freethebeam/moonraker.conf"
                     " from" % (env.moonraker_conf,))
    elif _ours(before, "add_line", env.moonraker_conf):
        plan.remove_line(env.moonraker_conf, generate.MR_INCLUDE,
                         where="include")
    if env.target == "k1":
        plan.write(INIT, init_script(repo), mode=0o755, managed=False)
        plan.run(["sh", INIT, "restart"])
    if host:
        plan.write(RULE, rule, managed=False)
        plan.run(["udevadm", "control", "--reload"])
        plan.run(["udevadm", "trigger", "--subsystem-match=tty"])
        for unit, text in unit_texts.items():
            plan.write(_unit_path(unit), text, managed=False)
        if "lidar-helper" in unit_texts:
            plan.mkdir(HELPER_DATA)
            plan.run(["chown", "-R", env.user, HELPER_DATA])
        for unit in unit_texts:
            plan.add_line(env.asvc, unit)
        if "lidar-helper" not in unit_texts and \
                _ours(before, "write", _unit_path("lidar-helper")) and \
                env.exists(_unit_path("lidar-helper")):
            # an earlier run's helper service, no longer wanted (the
            # earlier run's enable is taken back by uninstall)
            plan.run(["systemctl", "disable", "--now", "lidar-helper"],
                     check=False)
            plan.remove(_unit_path("lidar-helper"))
            plan.remove_line(env.asvc, "lidar-helper")
        plan.run(["systemctl", "daemon-reload"])
        for unit in unit_texts:
            plan.run(["systemctl", "enable", unit],
                     undo=["systemctl", "disable", "--now", unit])
            # also after an update: the new code runs
            plan.run(["systemctl", "restart", unit])

    new = {
        "version": version(repo),
        "date": time.strftime("%Y-%m-%d %H:%M:%S"),
        "target": env.target,
        "repo": repo,
        "answers": json.loads(json.dumps(a)),
        "hashes": dict(plan.hashes),
        # (the record file holds exactly this: base_record + this run's)
        "record": plan.base_record + plan.record,
        "webcam": (state or {}).get("webcam"),
        "saf_mesh_sha": notes.get("saf_mesh_sha"),
    }
    if not plan.dry_run:
        save_state(env, new)
        try:
            os.remove(env.path(record_path(env)))
        except FileNotFoundError:
            pass
    return new, texts["next-steps.txt"]


def upgrade(env, repo, plan, state=None, out=print):
    """install() again with install.json's answers, without questions.
    Returns what install() returns."""
    state = load_state(env) if state is None else state
    if state is None:
        raise Refused("not installed by install.sh (no %s): run sh"
                      " install.sh" % (state_path(env),))
    a = ask.collect(env, ask.Asker(state.get("answers") or {},
                                   interactive=False, out=out))
    return install(env, a, plan, repo, state=state)


# ------------------------------------------------------------ uninstall

def uninstall_record(env, state=None):
    """The record to take back: install.json's, or a newer
    install-record.json (the whole history), None without either."""
    pending = load_pending(env, state)
    if pending is not None:
        return pending
    if state is not None:
        return list(state.get("record") or [])
    return None


def removed_dir(env, stamp):
    """<config>/freethebeam.removed-<stamp>, one that isn't there yet."""
    base = d = "%s/freethebeam.removed-%s" % (env.config_dir, stamp)
    n = 1
    while os.path.lexists(env.path(d)):
        d = "%s.%d" % (base, n)
        n += 1
    return d


def uninstall(env, plan, record=None):
    """Take back what the record says was done (only what is still as the
    installer left it), let systemd and udev read the files again, then move
    freethebeam/ aside, last. plan: a Plan without record_path (a record
    written later would make the folder again). Returns (what undo left in
    place, where freethebeam/ went)."""
    if plan.record_path is not None:
        raise ValueError("uninstall: the plan must not write a record")
    if record is None:
        record = uninstall_record(env, load_state(env))
        if record is None:
            raise Refused("nothing to take back: no %s (not installed by"
                          " sh install.sh)" % (state_path(env),))
    left = actions.undo(env, record, out=plan.out, tools=plan.tools,
                        dry_run=plan.dry_run)
    paths = set()
    for e in record:
        if isinstance(e, dict):
            paths.add(e.get("path") or e.get("dst"))
    if any(p and p.startswith(UNIT_DIR + "/") for p in paths):
        plan.run(["systemctl", "daemon-reload"], check=False)
    if RULE in paths:
        plan.run(["udevadm", "control", "--reload"], check=False)
        plan.run(["udevadm", "trigger", "--subsystem-match=tty"],
                 check=False)
    dst = removed_dir(env, plan.stamp)
    if not plan.move(env.ftb_dir, dst):
        dst = None
    return left, dst


# ---------------------------------------------------------------- check

def _line_in(path, line):
    try:
        with open(path) as f:
            text = f.read()
    except OSError:
        return False
    want = " ".join(line.split())
    return any(" ".join(ln.split()) == want for ln in text.splitlines())


def setup_lines(mr):
    """LIDAR_SETUP_CHECK's console lines (MoonrakerError if it fails)."""
    return [ln for m in mr.gcode(SETUP_CHECK) for ln in m.splitlines()]


def check(env, mr, tools=None, repo=None, state=None):
    """[(item, ok, text)]: what is installed and whether it answers."""
    out = []
    if state is None:
        state = load_state(env)
    repo = (repo or (state or {}).get("repo") or "").rstrip("/")
    have = version(repo) if repo else None
    if state is None:
        out.append(("install.json", False, "not installed by sh install.sh"
                    " (no %s)" % (state_path(env),)))
    elif have and state.get("version") != have:
        out.append(("install.json", False, "version %s installed, the"
                    " checkout has %s: sh install.sh upgrade"
                    % (state.get("version"), have)))
    else:
        out.append(("install.json", True, "version %s, installed %s" % (
            state.get("version"), state.get("date"))))
    for f in PLUGINS:
        dst = env.plugin_dir + "/" + f
        real = env.path(dst)
        if os.path.islink(real) and os.readlink(real) == _src(repo, f):
            out.append(("plugin " + f, True, "%s -> %s" % (
                dst, os.readlink(real))))
        elif os.path.lexists(real):
            out.append(("plugin " + f, False, "%s is %s, not this"
                        " checkout's: sh install.sh --replace" % (
                            dst, actions._kind(real))))
        else:
            out.append(("plugin " + f, False, "no %s: sh install.sh"
                        " upgrade" % (dst,)))
    ok = _line_in(env.path(env.printer_cfg), generate.INCLUDE)
    out.append(("printer.cfg", ok, generate.INCLUDE if ok else
                "no %s: sh install.sh upgrade" % (generate.INCLUDE,)))
    answers = (state or {}).get("answers") or {}
    if env.target == "k1":
        ok = env.exists(INIT)
        out.append(("boot", ok, INIT if ok else
                    "no %s: sh install.sh upgrade" % (INIT,)))
    elif env.target == "host":
        names = ["lidar-direct"]
        if answers.get("helper") == "same_host":
            names.append("lidar-helper")
        for unit in names:
            try:
                r = actions._exec(["systemctl", "is-active", unit], tools)
                ok = r.returncode == 0
                what = (r.stdout or "").strip() or (
                    "active" if ok else "exit status %d" % (r.returncode,))
            except OSError as e:
                ok, what = False, str(e)
            out.append((unit, ok, what if ok else "%s: journalctl -u %s"
                        % (what, unit)))
    ok = env.exists(SOCKET)
    out.append(("driver", ok, "%s is there" % (SOCKET,) if ok else
                "no %s: the driver isn't running (%s)" % (SOCKET, (
                    "LIDAR_DRIVER, or /tmp/lidar-start.log"
                    if env.target == "k1" else "journalctl -u lidar-direct"))))
    st = mr.status() if mr is not None else None
    if st is None:
        out.append(("Moonraker", False, "no answer at %s" % (
            getattr(mr, "url", "?"),)))
    else:
        ready = st["klippy_state"] == "ready"
        out.append(("Klipper", ready, st["klippy_state"] if ready else
                    "%s: see klippy.log" % (st["klippy_state"],)))
        if ready:
            try:
                lines = setup_lines(mr)
                out.append(("setup check", not any("[--]" in ln
                                                   for ln in lines),
                            "\n".join(lines)))
            except moonraker.MoonrakerError as e:
                out.append(("setup check", False, "\n".join(
                    [str(e)] + list(e.lines))))
    saved = (state or {}).get("saf_mesh_sha")
    if saved:
        now = generate.mesh_hook_sha(env)
        out.append(("Simple AF hooks", now == saved, "hooks.cfg copies"
                    " _START_PRINT_BED_MESH as it is" if now == saved else
                    "Simple AF changed _START_PRINT_BED_MESH: sh install.sh"
                    " upgrade"))
    return out


# --------------------------------------------------------------- helper

def helper(env, printer_ip, plan, repo):
    """A helper computer for the K1 at printer_ip: helper/install.sh (the
    k1-lidar service). Returns the CompletedProcess."""
    if not ask.IP.match(printer_ip or ""):
        raise Refused("%r: give the printer's IP address or host name, e.g."
                      " sh install.sh helper 192.168.1.20" % (printer_ip,))
    if not plan.dry_run and not os.path.isdir(env.path(UNIT_DIR)):
        raise Refused("no systemd here (%s): the helper service needs it"
                      % (UNIT_DIR,))
    return plan.run(["sh", os.path.join(repo, "helper", "install.sh"),
                     printer_ip])


def restart_command(env):
    """The command that restarts Klipper, None when there is none."""
    if env.target == "k1":
        return [K1_KLIPPER, "restart"]
    if env.klipper_unit:
        return ["systemctl", "restart", env.klipper_unit]
    return None
