# Pure checks shared by the LiDAR plugin (lidar.py, in Klipper or Kalico)
# and the helper service (helper/lidar_service.py, which imports lidar.py as
# "lidar").
#
# Standard library only, Python 3.7 compatible, never imports lidar.py.
# Functions that work through rows or strips take tick=None and call it once
# per row or strip (the service passes lidar._tick to share the CPU).
#
# Link or copy it next to lidar.py (klippy/plugins or klippy/extras); the
# helper installers copy it with lidar.py.
# Part of FreeTheBeam, https://github.com/PainfulDirt/FreeTheBeam
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import math
import re

# a JSON number (bool is refused even though it is an int in Python)
NUMBER = (int, float)


class BadReply(ValueError):
    """A service reply without a key the caller reads, or with a value of
    the wrong type."""


def _type_names(types):
    return " or ".join(t.__name__ for t in types)


def check_reply(res, spec):
    """res, unchanged, if every (path, type) or (path, type, min_len) of
    spec holds; else BadReply naming the first one that doesn't.

    path is dotted ("drift.plane": res["drift"]["plane"]); type is a type
    or a tuple of types (NUMBER for int/float; include type(None) for a
    value that may be null); min_len is the least len() of a value that has
    one."""
    if not isinstance(res, dict):
        raise BadReply("reply is not an object (%s)" % (type(res).__name__,))
    for item in spec:
        path, want = item[0], item[1]
        min_len = item[2] if len(item) > 2 else None
        v = res
        done = []
        for k in path.split("."):
            if not isinstance(v, dict):
                raise BadReply("%s: expected dict at %s, got %s" % (
                    path, ".".join(done), type(v).__name__))
            if k not in v:
                raise BadReply("missing %s" % (path,))
            v = v[k]
            done.append(k)
        wants = want if isinstance(want, tuple) else (want,)
        if not isinstance(v, wants) or (isinstance(v, bool)
                                        and bool not in wants
                                        and object not in wants):
            raise BadReply("%s: expected %s, got %s" % (
                path, _type_names(wants), type(v).__name__))
        if min_len is not None and hasattr(v, "__len__") \
                and len(v) < min_len:
            raise BadReply("%s: expected at least %d items, got %d" % (
                path, min_len, len(v)))
    return res


def check_each(items, spec, what):
    """check_reply on every item of a list of objects; BadReply names the
    item as what[i]. Returns items."""
    if not isinstance(items, list):
        raise BadReply("%s: expected list, got %s" % (
            what, type(items).__name__))
    for i, it in enumerate(items):
        try:
            check_reply(it, spec)
        except BadReply as e:
            raise BadReply("%s[%d]: %s" % (what, i, e))
    return items


def nozzle_wait_script(current, target):
    """G-code that brings the nozzle to target and waits for it, cooling
    included (M109 does not wait while the nozzle cools). Mirrors
    nozzle_wipe._temp: target 0 turns the heater off without a wait (a wait
    for MAXIMUM=5 never ends); the floor of 40 keeps a low target's wait
    reachable."""
    if target <= 0:
        return "M104 S0"
    if current > target + 5:
        return ("M104 S%.0f\nTEMPERATURE_WAIT SENSOR=extruder MAXIMUM=%.0f"
                % (target, max(target + 5, 40)))
    return "M109 S%.0f" % (target,)


# file names (moved from helper/lidar_service.py, which imports them back)
_NAME_OK = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,127}\Z")


class BadName(ValueError):
    pass


def safe_name(v, what="name"):
    """A request value used as a file name under --data: only
    [A-Za-z0-9_.-], no leading dot, no '/' (raises BadName)."""
    v = str(v)
    if not _NAME_OK.match(v) or ".." in v:
        raise BadName("bad %s %r (allowed: A-Z a-z 0-9 _ . -, no leading"
                      " dot)" % (what, v))
    return v


def valid_timing(t):
    """True if t, a saved lidar_timing entry [period, latency, window
    start, window end], is plausible: a period between 0.05 and 1 s and a
    window that starts before it ends."""
    try:
        return (len(t) >= 4 and 0.05 < float(t[0]) < 1.0
                and float(t[2]) < float(t[3]))
    except (TypeError, ValueError):
        return False


# --- learned first-layer correction map ------------------------------------
# corrmap.json v2: {"version": 2, "cell": 10.0, "plates": {plate: {"i,j":
# [mean_mm, n]}}}; cell (i, j) covers X i*cell..(i+1)*cell, Y likewise, n =
# the prints that saw it, mean_mm = thickness - median there (positive: too
# thick, the nozzle is too high, the mesh goes down). v1 (one map, keys the
# cell centres in mm) becomes plate "unknown".
CORRMAP_CELL = 10.0


def _num(v):
    return isinstance(v, NUMBER) and not isinstance(v, bool) and \
        math.isfinite(v)


def corrmap_migrate(doc):
    """A corrmap.json document as v2 (v2 passes through unchanged; an
    unreadable one becomes an empty map)."""
    if isinstance(doc, dict) and doc.get("version") == 2 and \
            isinstance(doc.get("plates"), dict):
        return doc
    cell = CORRMAP_CELL
    if isinstance(doc, dict) and _num(doc.get("cell")) and doc["cell"] > 0:
        cell = float(doc["cell"])
    out = {"version": 2, "cell": cell, "plates": {}}
    cells = doc.get("cells") if isinstance(doc, dict) else None
    if not isinstance(cells, dict):
        return out
    old = {}
    for k, v in cells.items():
        try:
            x, y = [float(a) for a in str(k).split(",")]
        except ValueError:
            continue
        # v1 keys: the cell centre in mm ("%d,%d" of (i + 0.5) * cell)
        old["%d,%d" % (int(math.floor(x / cell)),
                       int(math.floor(y / cell)))] = v
    out["plates"]["unknown"] = old
    if doc.get("updated") is not None:
        out["updated"] = doc["updated"]
    return out


def corrmap_grid(cells, min_prints=3, clamp=0.05):
    """{(i, j): mm} from a plate's cells: only cells seen in >= min_prints
    prints, the mean of those taken out (the map moves no layer up or down
    as a whole, the Z offset does that), each clamped to +-clamp."""
    if not isinstance(cells, dict):
        return {}
    kept = {}
    for k, v in cells.items():
        try:
            i, j = [int(a) for a in str(k).split(",")]
        except ValueError:
            continue
        if not isinstance(v, (list, tuple)) or len(v) < 2:
            continue
        mean, n = v[0], v[1]
        if not (_num(mean) and _num(n)) or n < min_prints:
            continue
        kept[(i, j)] = float(mean)
    if not kept:
        return {}
    avg = sum(kept.values()) / len(kept)
    return dict((k, round(max(-clamp, min(clamp, v - avg)), 5))
                for k, v in kept.items())


def corrmap_at(grid, x, y, cell=CORRMAP_CELL):
    """The map at (x, y) mm: bilinear between the cell centres ((i + 0.5)
    * cell, (j + 0.5) * cell); a cell not in grid counts as 0."""
    fx = x / cell - 0.5
    fy = y / cell - 0.5
    i0, j0 = int(math.floor(fx)), int(math.floor(fy))
    tx, ty = fx - i0, fy - j0
    g = grid.get
    return ((1 - tx) * (1 - ty) * g((i0, j0), 0.0)
            + tx * (1 - ty) * g((i0 + 1, j0), 0.0)
            + (1 - tx) * ty * g((i0, j0 + 1), 0.0)
            + tx * ty * g((i0 + 1, j0 + 1), 0.0))
