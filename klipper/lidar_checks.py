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
