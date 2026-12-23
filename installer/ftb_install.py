"""FreeTheBeam's installer (sh install.sh runs this):

  sh install.sh [install]      ask, then install (again: your saved answers
                               are the defaults)
  sh install.sh upgrade        install again with the saved answers
  sh install.sh uninstall      take back what the installer did
  sh install.sh check          what is installed, and whether it answers
  sh install.sh helper IP      a helper computer for the K1 at IP

Exit codes: 0 ok, 1 refused (the reason and what to do are printed), 2 an
error. docs/install.md has the questions, the flags and the files."""
import argparse
import json
import os
import platform
import shlex
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from ftb import actions, ask, detect, moonraker, presets, targets  # noqa

REPO = os.path.dirname(HERE)
COMMANDS = ("install", "upgrade", "uninstall", "check", "helper")
# the commands the installer runs; under --root (a test) each one must be
# given with --tool, or it fails: nothing of the real system runs
TOOLS = ("sh", "systemctl", "udevadm", "chown", targets.K1_KLIPPER)
RESTART_WAIT = 90


def parser():
    p = argparse.ArgumentParser(
        prog="sh install.sh",
        description="FreeTheBeam's installer: the LiDAR plugin, driver,"
                    " helper service and config on a K1 with Simple AF or a"
                    " Klipper host (docs/install.md).",
        epilog="exit codes: 0 ok, 1 refused (the reason is printed),"
               " 2 error")
    p.add_argument("command", nargs="?", default="install", choices=COMMANDS,
                   help="install (the default; run again to change an"
                        " answer), upgrade (the saved answers, no"
                        " questions), uninstall, check, helper IP (a helper"
                        " computer for the K1 at IP)")
    p.add_argument("ip", nargs="?", help="helper: the K1's IP address")
    p.add_argument("--yes", "-y", action="store_true",
                   help="take every default; uninstall: don't ask")
    p.add_argument("--answers", metavar="FILE",
                   help="answers from a JSON file (keys: docs/install.md)")
    p.add_argument("--dry-run", action="store_true",
                   help="show every action and do none of them")
    p.add_argument("--root", default="/", metavar="DIR",
                   help="work on a copy of a file system under DIR (tests)")
    p.add_argument("--home", metavar="DIR",
                   help="the home folder that holds klipper/ (host; default:"
                        " sudo's user's)")
    p.add_argument("--instance", metavar="NAME",
                   help="use printer_NAME_data and klipper-NAME (%s:"
                        " printer_data)" % (detect.DEFAULT_INSTANCE,))
    p.add_argument("--replace", action="store_true",
                   help="replace plugin files or links that are not this"
                        " checkout's (backed up), go on past your own"
                        " [lidar]")
    p.add_argument("--moonraker", default=moonraker.URL, metavar="URL",
                   help="Moonraker's address (default: %(default)s)")
    p.add_argument("--no-restart", action="store_true",
                   help="don't restart Klipper")
    p.add_argument("--preset", metavar="NAME",
                   help="the printer preset: %s" % (
                       ", ".join(presets.ORDER),))
    p.add_argument("--repo", default=REPO, metavar="DIR",
                   help="the checkout to install (default: %(default)s)")
    # tests: NAME=CMD runs CMD in place of the command NAME
    p.add_argument("--tool", action="append", default=[],
                   help=argparse.SUPPRESS)
    return p


def need_root(env, dry_run, euid=None):
    """Why a run can't go on as this user (None: it can). A real run on
    this machine (root /) writes /etc; a dry run or a --root doesn't."""
    if dry_run or env.root.rstrip("/") != "":
        return None
    euid = os.geteuid() if euid is None else euid
    if euid == 0:
        return None
    if env.target == "k1":
        return "run it as root (ssh root@<printer>)"
    return "run it as root: sudo sh install.sh ..."


def _tools(o):
    tools = {}
    for t in o.tool:
        name, sep, cmd = t.partition("=")
        if not sep or not name or not cmd.strip():
            raise targets.Error("--tool NAME=CMD, not %r" % (t,))
        tools[name] = shlex.split(cmd)
    if o.root.rstrip("/") != "":
        for name in TOOLS:
            if name not in tools:
                tools[name] = [sys.executable, "-c",
                               "import sys; sys.exit(%r)" % (
                                   "ftb_install: %s does not run under"
                                   " --root %s: give --tool %s=CMD" % (
                                       name, o.root, name),)]
    return tools


def _machine(env):
    if env.target == "k1":
        what = "K1 with Simple AF (%s)" % (
            "Kalico" if env.flavour == "kalico" else "Klipper",)
    elif env.target == "host":
        what = "Klipper host (%s, %s, user %s)" % (
            "Kalico" if env.flavour == "kalico" else "Klipper",
            "systemd" if env.systemd else "no systemd", env.user)
    elif env.target == "k1_stock":
        return "a K1 on Creality's stock firmware"
    else:
        return "no Klipper found"
    if env.config_dir:
        what += ", config %s" % (env.config_dir,)
    return what


def header(o, out, env=None, what=None):
    out("FreeTheBeam %s installer (%s): %s%s" % (
        targets.version(o.repo) or "?", o.repo,
        what or _machine(env),
        "" if o.root.rstrip("/") == "" else " [root %s]" % (o.root,)))


def _detect(o, out, strict=True):
    """The machine; Refused for one the installer can't work on (strict:
    any problem; else only what makes the folder unknown)."""
    env = detect.detect(o.root, o.home, o.instance)
    o.env = env     # (main's error log goes into its folder)
    header(o, out, env)
    if env.target not in ("k1", "host") or (strict and env.problems) or \
            env.ftb_dir is None:
        raise targets.Refused("\n".join(env.problems + [
            "nothing was changed: fix that, then run sh install.sh again"]))
    for p in env.problems:
        out("note: " + p)
    why = need_root(env, o.dry_run)
    if why and o.command != "check":
        raise targets.Refused(why)
    return env


def _answers(o):
    if not o.answers:
        return {}
    try:
        with open(o.answers) as f:
            given = json.load(f)
    except (OSError, ValueError) as e:
        raise targets.Refused("--answers %s: %s" % (o.answers, e))
    if not isinstance(given, dict):
        raise targets.Refused("--answers %s: a JSON object of answers by key"
                              " (docs/install.md)" % (o.answers,))
    return given


def _failed(env, plan, e, out):
    out("")
    out("error: %s" % (e,))
    if plan.record:
        out("done before it stopped:")
        for entry in plan.record:
            out("  " + targets.describe(entry))
        out("sh install.sh uninstall takes it back (the record is in %s)"
            % (targets.record_path(env),))
    else:
        out("nothing was changed")
    return 2


def moonraker_changed(env, record):
    """Whether record (actions) changed Moonraker's config: its include of
    freethebeam/moonraker.conf, or that file."""
    ours = env.ftb_dir + "/moonraker.conf"
    for e in record:
        if not isinstance(e, dict):
            continue
        if e.get("op") in ("add_line", "remove_line") and \
                e.get("path") == env.moonraker_conf:
            return True
        if e.get("op") in ("write", "remove") and e.get("path") == ours:
            return True
    return False


def _restart_moonraker(mr, out, allowed):
    """Moonraker reads its config only when it starts: restart it (its own
    API) when it is idle, so the update manager entry is there now."""
    what = "it loads freethebeam/moonraker.conf (the update manager entry)"
    if not allowed:
        out("restart Moonraker (or reboot): %s" % (what,))
        return
    idle = mr.idle()
    if idle is None:
        out("Moonraker doesn't answer at %s: restart it yourself: %s"
            % (mr.url, what))
        return
    if not idle:
        out("printing: restart Moonraker after the print: %s" % (what,))
        return
    try:
        mr.restart_server()
    except moonraker.MoonrakerError as e:
        out("Moonraker: %s: restart it yourself: %s" % (e, what))
        return
    out("restarting Moonraker (its config changed: the update manager"
        " entry) ...")
    if not mr.wait_up():
        out("Moonraker doesn't answer after its restart: see moonraker.log")


def _restart(env, mr, tools, out, setup_check):
    """Restart Klipper if Moonraker says it is idle; with setup_check show
    LIDAR_STATUS and LIDAR_SETUP_CHECK. False when Klipper didn't come
    back."""
    cmd = targets.restart_command(env)
    how = " ".join(cmd) if cmd else "restart its service"
    idle = mr.idle()
    if idle is None:
        out("Moonraker doesn't answer at %s: restart Klipper yourself (%s)"
            % (mr.url, how))
        return True
    if not idle:
        out("Klipper is printing: restart it when the print is done (%s;"
            " RESTART is not enough)" % (how,))
        return True
    if cmd is None:
        out("no Klipper service found: restart Klipper yourself")
        return True
    actions.Plan(env, out=out, tools=tools).run(cmd)
    out("waiting for Klipper (up to %d s) ..." % (RESTART_WAIT,))
    if not mr.wait_restarted(RESTART_WAIT):
        st = mr.status()
        out("Klipper is not ready after the restart (%s): see klippy.log%s"
            % (st["klippy_state"] if st else "Moonraker doesn't answer",
               "; sh install.sh uninstall takes FreeTheBeam back"
               if setup_check else ""))
        return False
    out("Klipper is ready.")
    if not setup_check:
        return True
    for script in ("LIDAR_STATUS", targets.SETUP_CHECK):
        out("")
        out("$ " + script)
        try:
            lines = mr.gcode(script)
        except moonraker.MoonrakerError as e:
            lines = list(e.lines) + ["%s: %s" % (script, e)]
            if script == "LIDAR_STATUS":
                lines.append("(the driver may still be starting: run"
                             " LIDAR_STATUS again in a minute)")
        for ln in lines:
            out(ln)
        if targets.unknown_command(lines):
            out("")
            out("error: %s not available: Klipper didn't load this"
                " checkout's plugin (see klippy.log; sh install.sh check;"
                " sh install.sh uninstall takes FreeTheBeam back)"
                % (script,))
            return False
    return True


def _webcam(env, a, state, mr, out):
    """The LiDAR's IR camera as Moonraker's webcam "LiDAR" (only one the
    installer added is taken away again); install.json remembers it."""
    want = bool(a.get("webcam"))
    had = state.get("webcam")
    if not want and not had:
        return
    try:
        cams = mr.webcams()
        if want and targets.WEBCAM not in cams:
            url = "http://%s:%d/snapshot" % (moonraker.local_ip(),
                                             targets.CAMERA_PORT)
            mr.add_webcam(targets.WEBCAM, url)
            out("added webcam %s: %s" % (targets.WEBCAM, url))
            state["webcam"] = targets.WEBCAM
        elif want and had != targets.WEBCAM:
            out("a webcam %s is there already: left as it is"
                % (targets.WEBCAM,))
        elif not want and had in cams:
            mr.remove_webcam(had)
            out("removed webcam %s" % (had,))
            state["webcam"] = None
        elif not want:
            state["webcam"] = None
    except moonraker.MoonrakerError as e:
        out("webcam: %s (sh install.sh upgrade tries again)" % (e,))
    targets.save_state(env, state)


def _printing(mr):
    """A print runs or is paused (Moonraker says so): the driver and the
    helper aren't restarted under it. Unknown is not printing."""
    return mr.idle() is False


def cmd_install(o, inp, out, tools):
    upgrade = o.command == "upgrade"
    env = _detect(o, out)
    state = targets.load_state(env)
    if upgrade and state is None:
        raise targets.Refused(
            "not installed by install.sh (no %s): run sh install.sh"
            % (targets.state_path(env),))
    if upgrade and (o.answers or o.preset):
        raise targets.Refused(
            "upgrade takes the saved answers: to change them, run sh"
            " install.sh (they are its defaults) with --answers / --preset")
    for note in targets.precheck(env, o.repo, o.replace, state):
        out(note)
    if upgrade:
        out("Upgrade with your saved answers (%s)." % (
            targets.state_path(env),))
        asker = None
    else:
        given = _answers(o)
        if o.preset:
            given["printer"] = o.preset
        # a second install: the saved answers are the defaults
        asker = ask.Asker(given, interactive=not o.yes, inp=inp, out=out,
                          defaults=(state or {}).get("answers"))
        if state is not None and not o.yes:
            out("Your saved answers (%s) are the defaults."
                % (targets.state_path(env),))
    mr = moonraker.Moonraker(o.moonraker)
    plan = targets.new_plan(env, state, o.dry_run, out, tools)
    try:
        if upgrade:
            new, steps = targets.upgrade(env, o.repo, plan, state=state,
                                         out=out, printing=_printing(mr),
                                         replace=o.replace)
        else:
            a = ask.collect(env, asker)
            out("")
            new, steps = targets.install(env, a, plan, o.repo,
                                         replace=o.replace, state=state,
                                         printing=_printing(mr))
    except actions.PlanError as e:
        return _failed(env, plan, e, out)
    a = new["answers"]
    out("")
    if o.dry_run:
        go = a.get("restart") and not o.no_restart
        out("dry run: nothing was changed. Then it would%s%s%s." % (
            " restart Moonraker if it is idle," if go and
            moonraker_changed(env, plan.record) else "",
            " add the webcam %s," % (targets.WEBCAM,) if a.get("webcam")
            else "", " restart Klipper if it is idle" if go
            else " leave Klipper running"))
    else:
        if moonraker_changed(env, plan.record):
            _restart_moonraker(mr, out, a.get("restart")
                               and not o.no_restart)
        _webcam(env, a, new, mr, out)
        if a.get("restart") and not o.no_restart:
            try:
                back = _restart(env, mr, tools, out, setup_check=True)
            except actions.PlanError as e:
                out("error: %s" % (e,))
                back = False
            if not back:
                return 2
        else:
            out("Klipper was not restarted: restart it to load the plugin"
                " (RESTART is not enough)")
    out("")
    out(steps.rstrip("\n"))
    out("")
    out("(this is %s/next-steps.txt)" % (env.ftb_dir,))
    return 0


def cmd_uninstall(o, inp, out, tools):
    env = _detect(o, out, strict=False)
    state = targets.load_state(env)
    record = targets.uninstall_record(env, state)
    if record is None:
        raise targets.Refused("nothing to take back: no %s (not installed by"
                              " sh install.sh)" % (targets.state_path(env),))
    mr = moonraker.Moonraker(o.moonraker)
    # the driver stops with its service: a LiDAR command in the print would
    # fail and stop it (unknown, Moonraker down: it goes on)
    printing = targets.Refused("printing: run sh install.sh uninstall after"
                               " the print")
    if _printing(mr):
        raise printing
    if not (o.yes or o.dry_run):
        if inp("Take FreeTheBeam off this printer? [y/N] ").strip().lower() \
                not in ("y", "yes"):
            raise targets.Refused("not confirmed: nothing was changed")
        # (a print may have started while the question waited)
        if _printing(mr):
            raise printing
    plan = actions.Plan(env, o.dry_run, out, tools=tools)
    left, moved = targets.uninstall(env, plan, record)
    out("")
    if moved:
        mine = [] if o.dry_run else sorted(
            n for n in os.listdir(env.path(moved))
            if n not in ("backup", targets.STATE, targets.RECORD))
        out("%s %s: the backups and install.json are in it%s" % (
            "would move freethebeam/ to" if o.dry_run else
            "freethebeam/ is now", moved,
            ", and what you changed: " + ", ".join(mine) if mine else ""))
    if left:
        out("left in place (changed since the installer made it):")
        for ln in left:
            out("  " + ln)
    if o.dry_run:
        out("dry run: nothing was changed.")
        return 0
    cam = (state or {}).get("webcam")
    if cam:
        try:
            if cam in mr.webcams():
                mr.remove_webcam(cam)
                out("removed webcam %s" % (cam,))
        except moonraker.MoonrakerError as e:
            out("webcam %s: %s (remove it in Fluidd/Mainsail)" % (cam, e))
    restart = ((state or {}).get("answers") or {}).get("restart", True)
    if moonraker_changed(env, record):
        _restart_moonraker(mr, out, restart and not o.no_restart)
    if restart and not o.no_restart:
        if not _restart(env, mr, tools, out, setup_check=False):
            return 2
    else:
        out("restart Klipper to unload the plugin")
    out("Remove the hook lines you added to your own macros and the slicer's"
        " LiDAR lines by hand; variables.cfg keeps your calibrations.")
    return 0


def cmd_check(o, inp, out, tools):
    env = _detect(o, out, strict=False)
    mr = moonraker.Moonraker(o.moonraker)
    items = targets.check(env, mr, tools, repo=o.repo)
    for item, ok, text in items:
        lines = str(text).splitlines() or [""]
        out("[%s] %s: %s" % ("ok" if ok else "--", item, lines[0]))
        for ln in lines[1:]:
            out("       " + ln)
    return 0 if all(ok for _, ok, _ in items) else 1


def cmd_helper(o, inp, out, tools):
    env = detect.Env(root=o.root, target="helper")
    header(o, out, what="helper computer for the K1 at %s" % (o.ip,))
    why = need_root(env, o.dry_run)
    if why:
        raise targets.Refused(why)
    plan = actions.Plan(env, o.dry_run, out, tools=tools)
    try:
        r = targets.helper(env, o.ip, plan, o.repo)
    except actions.PlanError as e:
        out("error: %s" % (e,))
        return 2
    for ln in (r.stdout or "").splitlines():
        out(ln)
    return 0


ERROR_LOG = "install-error.log"


def _crashed(o, argv, e, out):
    """An error the installer has no words for (a bug): one line here, the
    traceback in <freethebeam>/install-error.log (on stderr without the
    folder, and in a dry run). Exit status 2."""
    tb = traceback.format_exc()
    out("")
    out("error: %s: %s" % (type(e).__name__, e))
    env = getattr(o, "env", None)
    log = None
    # (a dry run writes nothing, not even this)
    if env is not None and env.ftb_dir and not o.dry_run and \
            os.path.isdir(env.path(env.ftb_dir)):
        log = env.ftb_dir + "/" + ERROR_LOG
        try:
            actions._put(env.path(log), "sh install.sh %s\nFreeTheBeam %s"
                         " (%s), Python %s\n\n%s" % (
                             " ".join(shlex.quote(a) for a in argv),
                             targets.version(o.repo) or "?", o.repo,
                             platform.python_version(), tb), 0o644)
        except OSError:
            log = None
    if log is None:
        sys.stderr.write(tb)
        out("details: the traceback above")
    else:
        out("details: " + log)
    out("(a bug in the installer: please report it with the details; if it"
        " changed something, sh install.sh uninstall takes it back)")
    return 2


RUN = {"install": cmd_install, "upgrade": cmd_install,
       "uninstall": cmd_uninstall, "check": cmd_check, "helper": cmd_helper}


def main(argv=None, inp=input, out=print):
    argv = sys.argv[1:] if argv is None else list(argv)
    p = parser()
    try:
        o = p.parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else 2
    if (o.command == "helper") != bool(o.ip):
        p.print_usage(sys.stderr)
        out("sh install.sh: helper needs the K1's IP (sh install.sh helper"
            " 192.168.1.20); no other command takes one")
        return 2
    o.repo = os.path.abspath(o.repo)
    try:
        return RUN[o.command](o, inp, out, _tools(o))
    except targets.Refused as e:
        out("refused: %s" % (e,))
        return 1
    except (ask.AskError, detect.DetectError) as e:
        out("refused: %s" % (e,))
        return 1
    except EOFError:
        out("refused: no answer (no terminal to ask on): give --yes or"
            " --answers FILE")
        return 1
    except KeyboardInterrupt:
        out("")
        out("stopped (sh install.sh uninstall takes back what was done)")
        return 2
    except (targets.Error, actions.PlanError, moonraker.MoonrakerError,
            OSError) as e:
        out("error: %s" % (e,))
        return 2
    except Exception as e:     # never a bare traceback
        return _crashed(o, argv, e, out)


if __name__ == "__main__":
    sys.exit(main())
