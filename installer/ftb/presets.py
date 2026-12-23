"""Printer presets and the mount geometry.

A preset fills in what is known about a printer: the stock K1 Max mount and
limits, or the touch method of a printer FreeTheBeam has an example for. The
bed size always comes from the printer's own config ([stepper_x] /
[stepper_y]). A preset with mount None asks where the module sits."""

# the module reads surfaces ~25-28 mm below its window
WORK_DISTANCE = 26.5

PRESETS = {
    "k1max": {
        "title": "Creality K1 Max, the LiDAR where Creality mounted it",
        "targets": ("k1",),
        "mount": {"x_offset": -36.0, "y_offset": -21.2, "x_dir": -1,
                  "scan_z": 3.0},
        # the toolhead hits the Z rod housings at the back: Y ends at 265
        "mesh_min": (5.0, 5.0),
        "mesh_max": (270.0, 265.0),
        "twist_y": 145.0,
        "ytwist_x": (100.0, 200.0),
        "touch": "load_cell",
    },
    "ender3v3se": {
        "title": "Creality Ender 3 V3 SE, a module you mounted, nozzle"
                 " touch through its strain gauge (a nozzle_touch plugin)",
        "targets": ("host",),
        "mount": None,
        "mesh_min": (5.0, 5.0),
        "mesh_max": (215.0, 215.0),
        "touch": "gcode",
        "touch_gcode": "NOZZLE_TOUCH",
        "touch_result": "nozzle_touch:last_touch_z",
    },
    "generic": {
        "title": "any other Cartesian or CoreXY printer, a module you"
                 " mounted",
        "targets": ("k1", "host"),
        "mount": None,
    },
}

ORDER = ("k1max", "generic", "ender3v3se")


def for_target(target):
    """Preset names for a target, the usual one first."""
    names = [n for n in ORDER if target in PRESETS[n]["targets"]]
    if target == "host":
        names.sort(key=lambda n: n != "generic")
    return names


def laser_area(travel, offset, mesh_min=None, mesh_max=None):
    """(x0, x1, y0, y1) where the laser can look: lidar.py's
    Lidar._laser_area with the travel as the axis limits."""
    lo, hi = (travel[0], travel[2]), (travel[1], travel[3])
    area = []
    for i in (0, 1):
        a = max(max(lo[i], lo[i] + offset[i]) + 0.5, 0.0)
        b = min(hi[i], hi[i] + offset[i]) - 0.5
        if mesh_min is not None:
            a = max(a, mesh_min[i])
        if mesh_max is not None:
            b = min(b, mesh_max[i])
        area += [round(a, 3), round(b, 3)]
    return tuple(area)


def coverage(area, region):
    """The share of region (x0, x1, y0, y1) inside area."""
    w = min(area[1], region[1]) - max(area[0], region[0])
    d = min(area[3], region[3]) - max(area[2], region[2])
    full = (region[1] - region[0]) * (region[3] - region[2])
    if w <= 0 or d <= 0 or full <= 0:
        return 0.0
    return round(w * d / full, 3)


def scan_z_for(h):
    """Nozzle height for scans with the module's window h mm above the
    nozzle tip: the plate then lies at the module's working distance."""
    if h <= 0:
        raise ValueError(
            "the module's window must be above the nozzle tip (it would hit"
            " the print otherwise)")
    z = round(WORK_DISTANCE - h, 1)
    if z < 1.0:
        raise ValueError(
            "the module sits too high: with its window %.1f mm above the"
            " nozzle tip the plate is out of its range (25-28 mm below it)"
            " even with the nozzle on the plate; mount it lower" % (h,))
    return z


def mount_warnings(scan_z, cov):
    out = []
    if scan_z < 2.0:
        out.append(
            "scans run with the nozzle only %.1f mm above the plate: a part"
            " sticking up would hit it; mount the module higher if you can"
            % (scan_z,))
    elif scan_z > 10.0:
        out.append(
            "scans run with the nozzle %.1f mm above the plate: that works,"
            " but the offsets change more with the height; mount the module"
            " lower if you can" % (scan_z,))
    if cov < 0.6:
        out.append(
            "the LiDAR reaches only %d %% of the mesh area: meshes and the"
            " first-layer check skip the rest; a module closer to the nozzle"
            " reaches more" % (round(cov * 100),))
    return out
