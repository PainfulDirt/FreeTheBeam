"""The files the installer writes into <config>/freethebeam/, as text: pure
functions of the machine (Env) and the answers (ask.collect()).

printer.cfg gets one line, INCLUDE; freethebeam.cfg includes the others in
order and user.cfg last, so a [lidar] option there overrides the generated
one. Sections the user's own config already has are never generated again
(their macros win); only files outside freethebeam/ count as the user's.
No date or time in any of them: the same machine and answers give the same
text (install.json keeps the date)."""
import ast
import hashlib
import os
import re

from . import detect, klipcfg

INCLUDE = "[include freethebeam/freethebeam.cfg]"
MR_INCLUDE = "[include freethebeam/moonraker.conf]"
ORIGIN = "https://github.com/PainfulDirt/FreeTheBeam.git"

HEAD = ("# FreeTheBeam: written by sh install.sh. `sh install.sh upgrade`\n"
        "# writes it again; put your own changes in user.cfg (a later\n"
        "# [lidar] there overrides single options).\n")

FILAMENT_APPLY = ('FILAMENT_APPLY NAME="{params.FILAMENT_NAME|default(\'\')}"'
                  ' TYPE="{params.FILAMENT_TYPE|default(\'\')}"'
                  ' NOZZLE="{params.NOZZLE|default(\'\')}"')
PURGE = ("_LIDAR_PURGE PRINT_MIN={params.PRINT_MIN|default('')}"
         " PRINT_MAX={params.PRINT_MAX|default('')}")
# (with your purge as well, Purge_Check on purges twice)
PURGE_HINT = ("in place of your purge (set _LIDAR_PURGE's variable_line_purge"
              " to your purge macro)")

# Simple AF's hook macros: (macro, lines, what it is for)
SAF_HOOKS = [
    ("_SAF_START_PRINT_START", ["_LIDAR_PRINT_START"],
     "forget a first-layer check a cancelled print left behind"),
    ("_SAF_START_PRINT_BEFORE_BED_MESH",
     ["_LIDAR_PREFLIGHT {rawparams}", "_LIDAR_SOAK"],
     "after homing and the bed heat: the LiDAR pre-flight and soak"),
    ("_SAF_START_PRINT_AFTER_BED_MESH",
     [FILAMENT_APPLY, "_LIDAR_PRINT_SCAN {rawparams}"],
     "the filament's saved values, the bare-plate scan of the first-layer"
     " check"),
    ("_SAF_LINE_PURGE", [PURGE],
     "the purge patch the LiDAR measures (Purge_Check), else the line"
     " purge"),
    ("_SAF_END_PRINT_START", ["_LIDAR_PRINT_END"],
     "the first-layer check of a one-layer print"),
    ("_SAF_ON_CANCEL", ["_LIDAR_PRINT_CANCEL"],
     "the first-layer check; PA and flow back after a calibration print"),
]
MESH_MACRO = "_START_PRINT_BED_MESH"
SAF_FILE = "start_end.cfg"

# where each hook goes in a START_PRINT / END_PRINT / CANCEL_PRINT of your
# own (docs/install-other-printer.md, install-k1max.md)
HOST_HOOKS = [
    ("START_PRINT", "_LIDAR_PRINT_START", "first thing"),
    ("START_PRINT", "_LIDAR_PREFLIGHT {rawparams}",
     "after homing and heating the bed, before the mesh"),
    ("START_PRINT", "_LIDAR_SOAK", "after _LIDAR_PREFLIGHT, before the final"
     " Z home (LiDAR_Soak switch)"),
    ("START_PRINT", "_LIDAR_START_PRINT_MESH ADAPTIVE=1",
     "in place of BED_MESH_CALIBRATE (the probe meshes while LiDAR_Mesh is"
     " off)"),
    ("START_PRINT", FILAMENT_APPLY, "after the mesh and the nozzle touch / Z"
     " offset"),
    ("START_PRINT", "_LIDAR_PRINT_SCAN {rawparams}",
     "right after FILAMENT_APPLY, before heating to print temperature"),
    ("START_PRINT", PURGE, PURGE_HINT),
    ("END_PRINT", "_LIDAR_PRINT_END", "first thing, before moving away"),
    ("CANCEL_PRINT", "_LIDAR_PRINT_CANCEL", "first thing"),
]


def _g(v):
    return "%g" % (v,)


def _pair(p):
    return "%g, %g" % tuple(p)


# the files outside freethebeam/ that have [section] (detect.py has the
# rule: ask.py decides from the user's files too)
user_files = detect.user_files


def _rel(env, path):
    try:
        return os.path.relpath(path, env.path(env.config_dir))
    except ValueError:
        return path


def _read(path):
    with open(path) as f:
        return f.read()


def _chunk(text, name):
    for n, c in klipcfg.split_sections(text):
        if n is not None and " ".join(n.split()).lower() == name.lower():
            return c
    return None


def _files(env, files):
    return ", ".join(_rel(env, f) for f in files)


def _commands(gcode):
    """The commands (first words, upper case) of a macro's gcode lines,
    Jinja tags left out."""
    out = set()
    for ln in (gcode or "").splitlines():
        w = re.sub(r"\{%.*?%\}|\{#.*?#\}", " ", ln).split()
        if w:
            out.add(w[0].upper())
    return out


def _todo(env, manual):
    """manual without the lines whose command the user's macro of that name
    (in the user's files) has already."""
    cfg = detect.user_config(env)
    have = {}
    out = []
    for macro, line, where in manual:
        if macro not in have:
            have[macro] = _commands(cfg.get("gcode_macro " + macro, "gcode")
                                    if cfg is not None else None)
        if line.split()[0].upper() not in have[macro]:
            out.append((macro, line, where))
    return out


# every [lidar] option _lidar_section() may write: the installer decides
# them from the answers
LIDAR_OPTIONS = ("x_offset", "y_offset", "x_dir", "scan_z", "offset_z",
                 "service", "service_local", "mesh_min", "mesh_max",
                 "twist_y", "ytwist_x", "touch", "touch_gcode",
                 "touch_result", "dwell_settle", "dwell_margin")


def _lidar_section(a):
    """The [lidar] section's lines, from its header on."""
    out = ["[lidar]",
           "x_offset: " + _g(a["x_offset"]),
           "y_offset: " + _g(a["y_offset"]),
           "x_dir: %d" % (a["x_dir"],)]
    if a["scan_z"] != 3.0:
        out += ["scan_z: " + _g(a["scan_z"]), "offset_z: " + _g(a["offset_z"])]
    h = a["helper"]
    if h == "local":
        out += ["# the analysis service on this printer (local mode)",
                "service: 127.0.0.1:7131", "service_local: True"]
    elif h == "remote":
        out += ["# the analysis service on the helper computer",
                "service: %s:7131" % (a["helper_ip"],)]
    elif h == "same_host":
        out += ["# the helper service on this computer (lidar-helper)",
                "service: 127.0.0.1:7132"]
    out += ["mesh_min: " + _pair(a["mesh_min"]),
            "mesh_max: " + _pair(a["mesh_max"])]
    if a.get("twist_y") is not None:
        out.append("twist_y: " + _g(a["twist_y"]))
    if a.get("ytwist_x") is not None:
        out.append("ytwist_x: " + ", ".join(_g(v) for v in a["ytwist_x"]))
    out.append("touch: " + a["touch"])
    if a["touch"] == "gcode":
        out += ["touch_gcode: " + a["touch_gcode"],
                "touch_result: " + a["touch_result"]]
    out += ["# dwell scans locked to the frames (LIDAR_TIMING measures the"
            " frame window)", "dwell_settle: 0.03", "dwell_margin: 0.01"]
    return out


def _lidar_options(a):
    """The options the generated [lidar] sets, in order."""
    return [ln.split(":", 1)[0].strip() for ln in _lidar_section(a)[1:]
            if ln and not ln.startswith("#")]


def lidar_cfg(env, a, repo):
    out = [HEAD, "",
           "# where the laser looks and how it is mounted (%s; measured"
           " offsets from" % (a["printer"],),
           "# LIDAR_OFFSET_CALIBRATION, saved in variables.cfg, override"
           " these)"]
    out += _lidar_section(a) + [""]
    if env.target == "k1":
        k1 = _read(os.path.join(repo, "k1max", "lidar-k1max.cfg"))
        out += ["# K1: starts the driver (k1max/lidar-start.sh; LIDAR_DRIVER"
                " restarts it)",
                "[gcode_shell_command k1_lidar_start]",
                "command: %s/k1max/lidar-start.sh" % (repo.rstrip("/"),),
                "timeout: 60", "verbose: True", ""]
        macro = _chunk(k1, "gcode_macro LIDAR_DRIVER")
        if macro:
            out.append(macro.rstrip("\n"))
            out.append("")
    cfg = env.config
    if cfg is None or not user_files(env, "save_variables"):
        out += ["# calibrations, tables and switches are saved here",
                "[save_variables]",
                "filename: %s/variables.cfg" % (env.config_dir,), ""]
    if cfg is None or not user_files(env, "exclude_object"):
        out += ["# object labels: adaptive meshes and the first-layer check",
                "[exclude_object]", ""]
    if env.virtual_pins and (cfg is None or
                             not user_files(env, "virtual_pins")):
        out += ["# the on/off switches in macros.cfg are virtual pins",
                "[virtual_pins]", ""]
    if a.get("zero_ref") is not None and cfg is not None and \
            user_files(env, "bed_mesh"):
        out += ["# LiDAR meshes are made 0 here: where Z is homed",
                "[bed_mesh]",
                "zero_reference_position: " + _pair(a["zero_ref"]), ""]
    return "\n".join(out)


def macros_cfg(env, example_text):
    """klipper/lidar.example.cfg without the sections the user's config has
    and, without virtual pins, without the [output_pin] switches.
    (text, [(section, why)])."""
    out = [HEAD,
           "# The macros of klipper/lidar.example.cfg (commands, switches,"
           " print hooks).", ""]
    skipped = []
    for name, chunk in klipcfg.split_sections(example_text):
        if name is None:
            continue
        mine = user_files(env, name)
        if mine:
            skipped.append((name, "you have it in %s" % (_files(env, mine),)))
            continue
        if name.lower().startswith("output_pin ") and \
                "virtual_pin:" in chunk and not env.virtual_pins:
            skipped.append((name, "no virtual pins in this Klipper: the"
                            " switch is the saved variable instead"))
            continue
        out.append(chunk)
    return "".join(s if s.endswith("\n") else s + "\n" for s in out), skipped


def _sha(chunk):
    return hashlib.sha256(chunk.encode()).hexdigest()[:16]


def mesh_hook_sha(env):
    """The sha256 (16 hex digits) of Simple AF's _START_PRINT_BED_MESH as
    start_end.cfg has it now: the value in the header of hooks.cfg's copy
    (install.json keeps it as notes["saf_mesh_sha"], so a check can tell
    that Simple AF changed it). None when there is none (not a K1, no such
    file or macro)."""
    if env.target != "k1" or env.config_dir is None:
        return None
    try:
        text = _read(env.path(env.config_dir + "/" + SAF_FILE))
    except OSError:
        return None
    chunk = _chunk(text, "gcode_macro " + MESH_MACRO)
    return None if chunk is None else _sha(chunk)


def _mesh_hook(env):
    """(chunk, None) Simple AF's own _START_PRINT_BED_MESH with the LiDAR
    mesh in place of the probe's, or (None, why) when it isn't Simple AF's
    own or can't be changed safely."""
    name = "gcode_macro " + MESH_MACRO
    files = user_files(env, name)
    saf = env.path(env.config_dir + "/" + SAF_FILE)
    if not files:
        return None, "not found"
    if [os.path.abspath(f) for f in files] != [os.path.abspath(saf)]:
        return None, "yours"
    chunk = _chunk(_read(saf), name)
    if chunk is None:
        return None, "not found"
    lines = chunk.splitlines(True)
    while lines and lines[0].lstrip().startswith(("#", ";")):
        lines.pop(0)
    hits = [i for i, ln in enumerate(lines)
            if re.match(r"^\s*BED_MESH_CALIBRATE(\s|$)", ln)]
    if len(hits) != 1:
        return None, "changed"
    i = hits[0]
    lines[i] = re.sub(r"BED_MESH_CALIBRATE", "_LIDAR_START_PRINT_MESH",
                      lines[i], count=1)
    sha = _sha(chunk)
    # (copied_mesh_sha() reads the sha back)
    head = ("# Simple AF's %s (%s, sha256 %s) with the LiDAR mesh in place\n"
            "# of the probe's: _LIDAR_START_PRINT_MESH meshes with the"
            " LiDAR while\n# LiDAR_Mesh is on, else runs the probe mesh"
            " with the same parameters.\n" % (MESH_MACRO, SAF_FILE, sha))
    return head + "".join(lines), None


def copied_mesh_sha(text):
    """The sha256 in the header of a hooks.cfg's copy of Simple AF's mesh
    macro (text: the file), None without one: the version of the macro
    the copy was taken from."""
    m = re.search(r"^# Simple AF's %s \(%s, sha256 ([0-9a-f]{16})\)" % (
        re.escape(MESH_MACRO), re.escape(SAF_FILE)), text or "", re.M)
    return m.group(1) if m else None


def _users_line_purge(env):
    """The purge the user's own _LIDAR_PURGE runs (its
    variable_line_purge, as Klipper reads it), "" when it names none or
    there is no such macro."""
    cfg = detect.user_config(env)
    raw = cfg.get("gcode_macro _LIDAR_PURGE", "variable_line_purge") \
        if cfg is not None else None
    if raw is None:
        return ""
    try:
        v = ast.literal_eval(raw.strip())
    except (ValueError, SyntaxError):
        v = raw
    return v.strip() if isinstance(v, str) else v


def _line_purge(env):
    """hooks.cfg's _LIDAR_PURGE variable: the purge Simple AF would run
    without our _SAF_LINE_PURGE (a user's LINE_PURGE, "the old way", else
    its _LINE_PURGE). [] when the user's own _LIDAR_PURGE names a purge:
    their variable_line_purge stays (one that names none, like
    lidar.example.cfg's "", would leave the print without a purge)."""
    if _users_line_purge(env):
        return []
    if user_files(env, "gcode_macro LINE_PURGE"):
        return ["# with Purge_Check off: your LINE_PURGE (Simple AF ran it in"
                " place of", "# its _LINE_PURGE)",
                "[gcode_macro _LIDAR_PURGE]",
                'variable_line_purge: "LINE_PURGE"', ""]
    return ["# with Purge_Check off: Simple AF's line purge",
            "[gcode_macro _LIDAR_PURGE]",
            'variable_line_purge: "_LINE_PURGE"', ""]


def hooks_cfg(env):
    """(text, [(macro, line, where)]): on Simple AF the hook macros the
    user hasn't defined; everything else is listed to add by hand."""
    manual = []
    if env.target != "k1":
        return "", _todo(env, list(HOST_HOOKS))
    out = [HEAD,
           "# Simple AF's print hooks, calling the LiDAR's. Only the hooks"
           " your config", "# didn't have; the others are in"
           " next-steps.txt.", ""]
    for macro, lines, why in SAF_HOOKS:
        mine = user_files(env, "gcode_macro " + macro)
        if mine:
            manual += [(macro, line, _files(env, mine)) for line in lines]
            continue
        out += ["# " + why, "[gcode_macro %s]" % (macro,), "gcode:"]
        out += ["    " + line for line in lines]
        out.append("")
        if macro == "_SAF_LINE_PURGE":
            out += _line_purge(env)
    chunk, why = _mesh_hook(env)
    if chunk is None:
        where = _files(env, user_files(env, "gcode_macro " + MESH_MACRO)) \
            or "Simple AF's start_end.cfg"
        manual.append((MESH_MACRO, "_LIDAR_START_PRINT_MESH <its"
                       " parameters> in place of BED_MESH_CALIBRATE", where))
    else:
        out.append(chunk.rstrip("\n") + "\n")
    return "\n".join(out), _todo(env, manual)


def _mesh_copied(env, a):
    """hooks.cfg has the copy of Simple AF's _START_PRINT_BED_MESH."""
    return env.target == "k1" and bool(a.get("hooks")) and \
        _mesh_hook(env)[0] is not None


def main_cfg(names):
    out = [HEAD]
    out += ["[include %s]" % (n,) for n in names]
    return "\n".join(out) + "\n"


def user_cfg():
    return ("# FreeTheBeam: your own changes. sh install.sh never writes this"
            " file again.\n"
            "# Included last: a section here overrides single options of the"
            " generated\n# ones, e.g.\n#\n# [lidar]\n# mesh_max: 260, 255\n")


def moonraker_conf(env, a, repo):
    # Moonraker takes only klipper (it maps that to its own instance's
    # unit, klipper-<n> too), moonraker and the entry's own name here: on a
    # host freethebeam.service (sh install.sh writes it) restarts the
    # driver and the helper after an update
    svc = "klipper"
    if env.target == "host":
        svc += " freethebeam"
    return "\n".join([
        HEAD.replace(
            "put your own changes in user.cfg (a later\n# [lidar] there"
            " overrides single options).", "put your own [update_manager]"
            " changes in moonraker.conf."),
        "[update_manager freethebeam]",
        "type: git_repo",
        "path: " + repo,
        "origin: " + ORIGIN,
        "primary_branch: main",
        "managed_services: " + svc,
        ""])


def _users_lidar(env, a):
    """Lines about the user's own [lidar] (a manual install), [] without
    one."""
    mine = user_files(env, "lidar")
    if not mine:
        return []
    theirs = list(detect.user_config(env).section("lidar"))
    gen = _lidar_options(a)
    both = [k for k in theirs if k in gen]
    # the installer's options it leaves out for these answers (helper none:
    # no service): yours still count, but copying them would undo the
    # answer
    left = [k for k in theirs if k in LIDAR_OPTIONS and k not in gen]
    only = [k for k in theirs if k not in LIDAR_OPTIONS]
    out = ["   your [lidar] in %s is still read before freethebeam/lidar.cfg"
           " (whose values win):" % (_files(env, mine),),
           "   options set in both: %s; remove your section when you're"
           " happy" % (", ".join(both) or "none",)]
    if left:
        out.append("   your answers leave out: %s (yours still count until"
                   " you remove your section)" % (", ".join(left),))
    if only:
        out.append("   only in yours (copy them into freethebeam/user.cfg"
                   " before you remove it): " + ", ".join(only))
    return out


def _soak_note(env, a):
    """K1: Simple AF homes Z before the bed heats, and nothing homes it
    again after _LIDAR_SOAK."""
    if env.target != "k1":
        return []
    macro = "_SAF_START_PRINT_BEFORE_BED_MESH"
    mine = user_files(env, "gcode_macro " + macro)
    head = ("   LiDAR_Soak: Simple AF homes Z before the bed heats: to home"
            " again after the soak, ")
    if a.get("hooks") and not mine:
        return [head + "copy [gcode_macro %s] from hooks.cfg into user.cfg"
                " and add your hot Z home (e.g. G28 Z) after _LIDAR_SOAK"
                " (user.cfg is included last, so its macro wins)" % (macro,)]
    return [head + "add your hot Z home (e.g. G28 Z) after _LIDAR_SOAK in"
            " your [gcode_macro %s]%s" % (
                macro, " (%s)" % (_files(env, mine),) if mine else "")]


def next_steps(env, a, manual, skipped):
    out = ["FreeTheBeam: what is left to do (written by sh install.sh)", ""]
    n = 1
    theirs = _users_lidar(env, a)
    if theirs:
        out.append("%d. Your own [lidar] (a manual install):" % (n,))
        out += theirs + [""]
        n += 1
    if manual:
        # a host: each line says where it goes in your macro; Simple AF:
        # the lines of a hook go together, the header names its file
        host = env.target != "k1"
        out.append("%d. Add these lines to your macros:" % (n,))
        last = None
        for macro, line, where in manual:
            if macro != last:
                if host:
                    mine = user_files(env, "gcode_macro " + macro)
                    out.append("   [gcode_macro %s]%s:" % (
                        macro, " (%s)" % (_files(env, mine),) if mine
                        else ""))
                else:
                    out.append("   [gcode_macro %s] (%s):" % (macro, where))
                last = macro
            if host:
                out.append("       %s    # %s" % (line, where))
            elif line == PURGE:
                out.append("       %s    # %s" % (line, PURGE_HINT))
            else:
                out.append("       " + line)
        out.append("")
        n += 1
    out += [
        "%d. Slicer (OrcaSlicer names):" % (n,),
        "   - object labels on (exclude_object)",
        "   - add to the START_PRINT line of the machine start G-code:",
        "       FIRST_LAYER_HEIGHT=[initial_layer_print_height]"
        " FILAMENT_TYPE={filament_type[initial_extruder]}"
        ' FILAMENT_NAME="{filament_settings_id[initial_extruder]}"'
        " NOZZLE=[nozzle_diameter]"
        " PRINT_MIN={first_layer_print_min[0]},{first_layer_print_min[1]}"
        " PRINT_MAX={first_layer_print_max[0]},{first_layer_print_max[1]}",
        "   - layer change G-code, each on its own line:",
        "       {if layer_num == 1}_FIRST_LAYER_AFTER{endif}",
        "       _LIDAR_LAYER_CHECK LAYER={layer_num + 1}",
        ""]
    n += 1
    out.append("%d. First calibrations (printer homed, plate clear):" % (n,))
    steps = ["LIDAR_STATUS  (the driver answers)"]
    if a["helper"] != "none":
        # (it runs on the helper service)
        steps.append("G28, then LIDAR_TIMING  (the frame timing, saved)")
    steps += ["LIDAR_OFFSET_CALIBRATION EXTRUDER_TEMP=<t> BED_TEMP=<t>  (where"
              " the laser looks; again after any change of mount or plate)",
              "LIDAR_SETUP_CHECK  (what is still missing)"]
    if a["helper"] != "none":
        steps.append("LIDAR_PLATE NAME=<plate>, e.g. textured_pei")
        if a["touch"] != "none":
            steps.append("LIDAR_MESH_CALIBRATION  (bed at print"
                         " temperature)")
        steps.append("LIDAR_MESH, then MESH_COMPARE A=lidar B=<your probe"
                     " mesh profile>")
    out += ["   %s. %s" % (chr(ord("a") + i), s) for i, s in enumerate(steps)]
    out.append("")
    n += 1
    out.append("%d. Then switch on what you trust:" % (n,))
    if env.virtual_pins:
        out.append("   Fluidd/Mainsail, Outputs: LiDAR_Mesh,"
                   " First_Layer_Check, First_Layer_Learn, LiDAR_Soak,"
                   " Plate_Check, Purge_Check")
    else:
        out += ["   no virtual pins here: the switches are saved variables,"
                " e.g.",
                "     SAVE_VARIABLE VARIABLE=sw_lidar_mesh VALUE=1",
                "   (sw_first_layer_check, sw_first_layer_learn,"
                " sw_lidar_soak, sw_plate_check, sw_purge_check)"]
    out += _soak_note(env, a)
    out.append("")
    if skipped:
        n += 1
        out.append("%d. Not in macros.cfg:" % (n,))
        out += ["   [%s]: %s" % (s, why) for s, why in skipped]
        out.append("")
    notes = list(a.get("warnings") or [])
    if _mesh_copied(env, a):
        notes.append("after a Simple AF update run sh install.sh upgrade"
                     " (hooks.cfg copies Simple AF's %s)" % (MESH_MACRO,))
    if notes:
        n += 1
        out.append("%d. Notes:" % (n,))
        out += ["   - " + w for w in notes]
        out.append("")
    out.append("Guide: docs/install.md, commands: docs/commands.md")
    return "\n".join(out) + "\n"


def files(env, a, repo):
    """({name in freethebeam/: text}, notes): notes["manual"] the hook lines
    still to add by hand [(macro, line, where)], notes["skipped"] the
    sections left out of macros.cfg [(section, why)], notes["saf_mesh_sha"]
    mesh_hook_sha() when hooks.cfg copies Simple AF's _START_PRINT_BED_MESH
    (else None)."""
    with open(os.path.join(repo, "klipper", "lidar.example.cfg")) as f:
        example = f.read()
    texts = {"lidar.cfg": lidar_cfg(env, a, repo)}
    texts["macros.cfg"], skipped = macros_cfg(env, example)
    names = ["lidar.cfg", "macros.cfg"]
    manual = []
    if env.target == "k1" and a.get("hooks"):
        texts["hooks.cfg"], manual = hooks_cfg(env)
        names.append("hooks.cfg")
    elif env.target == "k1":
        manual = [(m, line, "Simple AF hook") for m, lines, why in SAF_HOOKS
                  for line in lines]
        manual.append((MESH_MACRO, "_LIDAR_START_PRINT_MESH <its parameters>"
                       " in place of BED_MESH_CALIBRATE", SAF_FILE))
        manual = _todo(env, manual)
    else:
        manual = hooks_cfg(env)[1]
    names.append("user.cfg")
    texts["freethebeam.cfg"] = main_cfg(names)
    # (.git is a file in a git worktree or submodule)
    if a.get("update_manager") and os.path.exists(os.path.join(repo, ".git")):
        texts["moonraker.conf"] = moonraker_conf(env, a, repo)
    texts["next-steps.txt"] = next_steps(env, a, manual, skipped)
    sha = mesh_hook_sha(env) if _mesh_copied(env, a) else None
    return texts, {"manual": manual, "skipped": skipped,
                   "saf_mesh_sha": sha}
