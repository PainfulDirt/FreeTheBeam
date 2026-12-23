"""The files the installer writes into <config>/freethebeam/, as text: pure
functions of the machine (Env) and the answers (ask.collect()).

printer.cfg gets one line, INCLUDE; freethebeam.cfg includes the others in
order and user.cfg last, so a [lidar] option there overrides the generated
one. Sections the user's own config already has are never generated again
(their macros win); only files outside freethebeam/ count as the user's."""
import hashlib
import os
import re
import time

from . import klipcfg

INCLUDE = "[include freethebeam/freethebeam.cfg]"
MR_INCLUDE = "[include freethebeam/moonraker.conf]"
ORIGIN = "https://github.com/PainfulDirt/FreeTheBeam.git"

HEAD = ("# FreeTheBeam: written by sh install.sh (%s). `sh install.sh upgrade`\n"
        "# writes it again; put your own changes in user.cfg (a later\n"
        "# [lidar] there overrides single options).\n")

FILAMENT_APPLY = ('FILAMENT_APPLY NAME="{params.FILAMENT_NAME|default(\'\')}"'
                  ' TYPE="{params.FILAMENT_TYPE|default(\'\')}"'
                  ' NOZZLE="{params.NOZZLE|default(\'\')}"')
PURGE = ("_LIDAR_PURGE PRINT_MIN={params.PRINT_MIN|default('')}"
         " PRINT_MAX={params.PRINT_MAX|default('')}")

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
    ("START_PRINT", PURGE, "in place of your purge (set _LIDAR_PURGE's"
     " variable_line_purge to your purge macro)"),
    ("END_PRINT", "_LIDAR_PRINT_END", "first thing, before moving away"),
    ("CANCEL_PRINT", "_LIDAR_PRINT_CANCEL", "first thing"),
]


def _g(v):
    return "%g" % (v,)


def _pair(p):
    return "%g, %g" % tuple(p)


def _own(env, path):
    """path (a real path, as Config has it) is one of the installer's own
    files."""
    d = env.path(env.ftb_dir)
    return d is not None and os.path.abspath(path).startswith(
        os.path.abspath(d) + os.sep)


def user_files(env, section):
    """The files outside freethebeam/ that have [section]."""
    if env.config is None:
        return []
    return [f for f in env.config.defined_in(section) if not _own(env, f)]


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


def lidar_cfg(env, a, repo):
    out = [HEAD % (time.strftime("%Y-%m-%d"),), "",
           "# where the laser looks and how it is mounted (%s; measured"
           " offsets from" % (a["printer"],),
           "# LIDAR_OFFSET_CALIBRATION, saved in variables.cfg, override"
           " these)",
           "[lidar]",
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
            " frame window)", "dwell_settle: 0.03", "dwell_margin: 0.01", ""]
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
    out = [HEAD % (time.strftime("%Y-%m-%d"),),
           "# The macros of klipper/lidar.example.cfg (commands, switches,"
           " print hooks).", ""]
    skipped = []
    for name, chunk in klipcfg.split_sections(example_text):
        if name is None:
            continue
        mine = user_files(env, name)
        if mine:
            skipped.append((name, "you have it in %s" % (
                ", ".join(_rel(env, f) for f in mine),)))
            continue
        if name.lower().startswith("output_pin ") and \
                "virtual_pin:" in chunk and not env.virtual_pins:
            skipped.append((name, "no virtual pins in this Klipper: the"
                            " switch is the saved variable instead"))
            continue
        out.append(chunk)
    return "".join(s if s.endswith("\n") else s + "\n" for s in out), skipped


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
    sha = hashlib.sha256(chunk.encode()).hexdigest()[:16]
    head = ("# Simple AF's %s (%s, sha256 %s) with the LiDAR mesh in place\n"
            "# of the probe's: _LIDAR_START_PRINT_MESH meshes with the"
            " LiDAR while\n# LiDAR_Mesh is on, else runs the probe mesh"
            " with the same parameters.\n" % (MESH_MACRO, SAF_FILE, sha))
    return head + "".join(lines), None


def hooks_cfg(env):
    """(text, [(macro, line, where)]): on Simple AF the hook macros the
    user hasn't defined; everything else is listed to add by hand."""
    manual = []
    if env.target != "k1":
        return "", [(m, line, where) for m, line, where in HOST_HOOKS]
    out = [HEAD % (time.strftime("%Y-%m-%d"),),
           "# Simple AF's print hooks, calling the LiDAR's. Only the hooks"
           " your config", "# didn't have; the others are in"
           " next-steps.txt.", ""]
    for macro, lines, why in SAF_HOOKS:
        mine = user_files(env, "gcode_macro " + macro)
        if mine:
            where = ", ".join(_rel(env, f) for f in mine)
            manual += [(macro, line, where) for line in lines]
            continue
        out += ["# " + why, "[gcode_macro %s]" % (macro,), "gcode:"]
        out += ["    " + line for line in lines]
        out.append("")
        if macro == "_SAF_LINE_PURGE":
            out += ["# with Purge_Check off: Simple AF's line purge",
                    "[gcode_macro _LIDAR_PURGE]",
                    'variable_line_purge: "_LINE_PURGE"', ""]
    chunk, why = _mesh_hook(env)
    if chunk is None:
        where = ", ".join(_rel(env, f) for f in user_files(
            env, "gcode_macro " + MESH_MACRO)) or "Simple AF's start_end.cfg"
        manual.append((MESH_MACRO, "_LIDAR_START_PRINT_MESH <its"
                       " parameters> in place of BED_MESH_CALIBRATE", where))
    else:
        out.append(chunk.rstrip("\n") + "\n")
    return "\n".join(out), manual


def main_cfg(names):
    out = [HEAD % (time.strftime("%Y-%m-%d"),)]
    out += ["[include %s]" % (n,) for n in names]
    return "\n".join(out) + "\n"


def user_cfg():
    return ("# FreeTheBeam: your own changes. sh install.sh never writes this"
            " file again.\n"
            "# Included last: a section here overrides single options of the"
            " generated\n# ones, e.g.\n#\n# [lidar]\n# mesh_max: 260, 255\n")


def moonraker_conf(env, a, repo):
    svc = "klipper"
    if env.target == "host":
        svc += " lidar-direct" + (" lidar-helper" if a["helper"] ==
                                  "same_host" else "")
    return "\n".join([
        (HEAD % (time.strftime("%Y-%m-%d"),)).replace(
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


def next_steps(env, a, manual, skipped):
    out = ["FreeTheBeam: what is left to do (sh install.sh, %s)" % (
        time.strftime("%Y-%m-%d %H:%M"),), ""]
    n = 1
    if manual:
        out.append("%d. Add these lines to your macros:" % (n,))
        last = None
        for macro, line, where in manual:
            if macro != last:
                out.append("   [gcode_macro %s] (%s):" % (macro, where))
                last = macro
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
    steps = ["LIDAR_STATUS  (the driver answers)",
             "G28, then LIDAR_TIMING  (the frame timing, saved)",
             "LIDAR_OFFSET_CALIBRATION EXTRUDER_TEMP=<t> BED_TEMP=<t>  (where"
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
    out.append("")
    if skipped:
        n += 1
        out.append("%d. Not in macros.cfg:" % (n,))
        out += ["   [%s]: %s" % (s, why) for s, why in skipped]
        out.append("")
    if a.get("warnings"):
        n += 1
        out.append("%d. Notes:" % (n,))
        out += ["   - " + w for w in a["warnings"]]
        out.append("")
    out.append("Guide: docs/install.md, commands: docs/commands.md")
    return "\n".join(out) + "\n"


def files(env, a, repo):
    """({name in freethebeam/: text}, {"manual": [...], "skipped": [...]})."""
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
    else:
        manual = hooks_cfg(env)[1]
    names.append("user.cfg")
    texts["freethebeam.cfg"] = main_cfg(names)
    if a.get("update_manager") and os.path.isdir(os.path.join(repo, ".git")):
        texts["moonraker.conf"] = moonraker_conf(env, a, repo)
    texts["next-steps.txt"] = next_steps(env, a, manual, skipped)
    return texts, {"manual": manual, "skipped": skipped}
