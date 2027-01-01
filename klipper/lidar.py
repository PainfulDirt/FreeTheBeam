# K1 Max LiDAR (Creality "AI LiDAR") for Kalico
#
# The LiDAR is a line-laser height sensor on the toolhead: one capture is a
# ~29mm wide height profile (~1500 points, in um) across X. lidar-direct.py
# (the open driver, started by lidar-start.sh; it replaced Creality's
# cx_ai_middleware, same API) drives it and answers JSON requests on a unix
# socket; this plugin moves the toolhead and collects the profiles, so scans
# can run inside a print.
#
# The K1 has ~200MB of RAM and a slow CPU, and a heavy job starves Klipper
# (MCU "Rescheduled timer in the past"). So everything is reduced while
# scanning: each stop becomes one profile of 580 bins (0.05mm, the median of
# the points per bin, so stray points don't pull it), and
# the analysis is plain Python done a few rows at a time.
#
#   [lidar]
#   x_offset: -36       # laser line centre relative to the nozzle,
#   y_offset: -21.2     #   with the nozzle offset_z above the surface
#   #x_per_z: 0         # how far the spot moves per mm of nozzle height
#   #y_per_z: 0         #   (the laser hits at an angle)
#   #offset_z: 3
#   x_dir: -1           # profile x runs towards printer -X
#   LIDAR_OFFSET_CALIBRATE saves its result as lidar_x_offset, lidar_y_offset,
#   lidar_x_per_z, lidar_y_per_z (variables.cfg); they override these
#   #service: HELPER_IP:7131   # optional: lidar_service.py on a helper
#                              # computer does the captures and the analysis
#   #mesh_min: 5, 5            # narrow where meshes and calibrations look
#   #mesh_max: 270, 265        #   (default: what the laser reaches)
#   #twist_y: 145              # LIDAR_TWIST_CALIBRATE lines (default: from
#   #ytwist_x: 100, 200        #   the laser area)
#   #touch: auto               # load_cell, probe, gcode or none (auto:
#                              #   load_cell, else probe, else none)
#   #touch_gcode: NOZZLE_TOUCH # touch: gcode, contact Z from the status
#   #touch_result: nozzle_touch:last_touch_z   #   value object:key
#   #touch_temp: 150           # nozzle temperature for touches
#   #touch_wipe_gcode:         # run before a series of touches
#   #camera: True              # camera calibrations with the helper
#                              #   (default: True when x_dir is -1, the
#                              #   K1 Max's mounting; docs/camera.md)
#
# Commands:
#   LIDAR_STATUS [SELFTEST=1] [AMBIENT=1]
#       driver, firmware, serial, module temperature; SELFTEST=1 the
#       module's laser/fill-light brightness test, AMBIENT=1 points found
#       with the laser off (room light read as a line)
#   LIDAR_STREAM_MODE [MODE=0|1]
#       1: the module captures continuously (~10.7 instead of ~5 frames/s,
#       frames ~0.1 s older); saved (lidar_stream_mode), own LIDAR_TIMING
#   LIDAR_SETUP_CHECK  what this printer's setup can do: driver, offsets,
#       timing, service, laser area, touch method; lists what is missing
#   LIDAR_SCAN NAME= X= Y0= Y1= [STEP=0.4] [Z=3] [MODE=dwell|stop]
#       [CAPTURES=3] [LEVEL=scan_level]
#       X/Y are where the laser looks (not the nozzle); one profile per Y.
#       dwell (default with a service): rows planned just ahead and locked
#       to the LiDAR's frames, one frame per row taken standing still (one
#       frame period per row); stop: stop at every row and average CAPTURES
#       frames (slower, ~1.3s per row)
#   LIDAR_TIMING [Z=3] [DZ=1.5] [SPEED=5] [CYCLES=15] [LEVELS=0,1] [APPLY=1]
#       measures the frame period and the time window a frame covers before
#       it arrives, for the current driver (slow Z moves over a flat plate
#       at the current X/Y), and saves them for dwell scans (lidar_timing).
#       Run again after LIDAR_DRIVER
#   LIDAR_PA_ANALYZE BASE= SCAN= [APPLY=1]
#       compares the scan of the printed PA test with the bare-plate scan
#   LIDAR_PA_CALIBRATE EXTRUDER_TEMP= BED_TEMP= [METHOD=IR|LIDAR|BOTH]
#       [PA_START=0] [PA_STEP=0.01] [LINES=9] [X=130] [Y=100]
#       with the helper (not in local mode): LIDAR_PA_FLOW_CALIBRATE
#       TESTS=PA PA_METHOD=METHOD (IR needs the camera). Otherwise writes
#       the LiDAR PA test as a print and starts it: START_PRINT (with the
#       bare-plate scan after the nozzle touch, before the purge), the test
#       lines, cool down, scan, analysis, END_PRINT
#   LIDAR_PA_FLOW_CALIBRATE TESTS=PA|FLOW|PA,FLOW PA_METHOD=IR|LIDAR|BOTH
#       FLOW_METHOD=IR|LIDAR|BOTH EXTRUDER_TEMP= [BED_TEMP=60]
#       [FILAMENT_NAME=] [FILAMENT_TYPE=] [X=100] [Y=35] [PA_START=0]
#       [PA_STEP=0.01] [FLOWS=0.92,...,1.12]   (helper, numpy/PIL)
#       PA lines and/or one-layer flow bands as a print, measured by the
#       camera (IR), LiDAR strips or both (benchmark: nothing saved,
#       LIDAR_PA_SAVE / LIDAR_FLOW_SAVE METHOD=IR|LIDAR pick). The flow is
#       EXPERIMENTAL: FLOW_METHOD defaults to BOTH (nothing saved).
#       X=/Y= default to the K1 Max spot if it fits, else centred in the
#       travel. Buttons: lidar.example.cfg LIDAR_PA_CALIBRATION /
#       LIDAR_FLOW_CALIBRATION METHOD=
#   LIDAR_PA_SAVE / LIDAR_FLOW_SAVE METHOD=IR|LIDAR [FORCE=1]
#       save the PA / the filament's flow from the last benchmark
#   LIDAR_PLATE [NAME=] [RESET_RUNS=1]
#       which build plate is on: grid calibration tables are kept per plate
#       (lidar_plate); without NAME= lists the plates and their tables
#   LIDAR_OFFSET_CALIBRATE EXTRUDER_TEMP= BED_TEMP= [X=150] [Y=150]
#       [Z1=3] [Z2=5] [APPLY=1]
#       prints a small cross (nozzle at X/Y = its centre), scans it at Z1
#       and Z2 and works out where the laser looks: X/Y offset and how far
#       it moves per mm of height. Run directly, nothing in the job list.
#       With the helper and the camera: a 1-layer cross, photographed at
#       both heights too, saved from the camera when camera and LiDAR agree
#       within 0.15 mm, or (the LiDAR can't see a thin white cross) when the
#       camera stays within 1 mm of the current offsets
#   LIDAR_PA_CREALITY EXTRUDER_TEMP= BED_TEMP= [X=170] [Y=60]
#       [PA_START=0.02] [PA_STEP=0.004]
#       Creality's own PA test pattern (frame, flow boxes, four zig-zags,
#       20 PA values), run directly: no file in gcodes, nothing in the job
#       list. X/Y = front-left corner of the 27 x 139mm frame. Not scanned
#       or analysed yet: read it by eye (sharpest corners)
#   LIDAR_GRID_CALIBRATE [COUNT=7,5] [X0= X1= Y0= Y1=] (default: the laser
#       area, _laser_area; K1 Max X10-269 Y6-264)
#       [PASSES=2] [TOLERANCE=0.010] [MAX_TAPS=7] [MAX_SPREAD=0.04] [APPLY=1]
#       the LiDAR against nozzle taps (3 agreeing) on a grid, the laser on
#       the same spot before moving on; X curve -> lidar_twist, Y curve ->
#       lidar_ytwist, the rest reported and kept as data (lidar_grid). After
#       Axis Twist Mesh (github.com/sterling5241/axis-mesh, with permission)
#   LIDAR_XY_CHECK [MOTOR=A|B|BOTH] [STEP=3] [REVERSE=12] [KEEP=0]
#       how evenly each X/Y motor moves the head: photos of the bare plate
#       every STEP mm along a row that turns one motor only (corexy: the
#       diagonals; cartesian: along X, along Y), matched on the helper: bad
#       spots of a belt, a pulley out of true, the difference to arriving
#       from the other side. A diagnosis, nothing is corrected. ~11 min per
#       motor on a 300 mm bed, needs an empty plate, an active bed mesh and
#       the helper with numpy/PIL. Wrapped by LIDAR_XY_CHECK_RUN
#   LIDAR_TWIST_CALIBRATE [AXIS=X] [Y=twist_y] [X0= X1=] [POINTS=7]
#       [PASSES=2] [SAMPLES=3] [MAX_SPREAD=0.04] [APPLY=1]
#       AXIS=Y [X=ytwist_x] [POINTS=9] [Y0= Y1=]: the same along Y,
#       saved as lidar_ytwist, a straight line (LiDAR meshes were tilted
#       ~8-15 um/100mm along Y against the nozzle and the probe; each
#       spot's texture scatters +-20 um, so only the slope is kept, with
#       its uncertainty); LIDAR_BED_MESH takes off both
#       the gantry tips the toolhead forward/back by an amount that changes
#       along X, which the LiDAR (21mm in front of the nozzle) reads as
#       height (~0.2mm across the bed, 2026-10-29). At spots along X the
#       nozzle touches the bed (load cells), then the laser looks at the same
#       spot: LiDAR - nozzle is saved as lidar_twist for LIDAR_BED_MESH.
#       Also logs the LiDAR distance with the nozzle on the bed
#       (lidar_zero_log, data only). Wrapped by LIDAR_MESH_CALIBRATION
#       AXIS=X|Y (lidar.example.cfg: nozzle temperature, wipe, bed heater off)
#   LIDAR_BED_MESH [LEVEL=1-5 | MODE=quick|fast|normal|fine|ultimate]
#       [MOTION=continuous|dwell] [X0= X1= Y0= Y1=] [ADAPTIVE=0]
#       [COUNT_X= COUNT_Y=] [PROFILE=lidar] [TWIST=1] [HALF_X=3]
#       1-3: frames along columns at the grid X, moving at constant speed
#       (SPEED=150/120/60, frames kept only at full speed or standing still,
#       placed with the trapq over their exposure window; BOTH_WAYS=1 scans
#       every column there and back and reports the timing shift as
#       moving_lag) or standing at the points (MOTION=dwell, [FRAMES=]
#       1mm apart, SPEED=300/200/200); 4 fine: strips side by side using
#       the whole laser line ([STEP=2] [STRIPS=] [HALF_Y=2]), 30x30 and the
#       full height map on the helper; 5 ultimate: fine + a grid of nozzle
#       touches ([TOUCHES=5] [SAMPLES=3] [WIPE=1] [BED_OFF=1] [MAX_ORDER=3])
#       whose difference to the LiDAR becomes a smooth correction (order
#       picked by leave-one-out, which is also the reported accuracy).
#       ADAPTIVE=1: only the printed objects (+5mm). The mesh is made
#       relative at zero_reference_position, loaded and saved as PROFILE for
#       the session (SAVE_CONFIG keeps it); every mesh is also kept on the
#       helper (meshes/, heightmap-*.json)
#   MESH_COMPARE A=<profile> [B=<profile>|active] [STEP=10]
#       A - B over their overlap: offset, plane, rms/max after each, worst
#       points, what made each profile, whether axis twist compensation is on
#   MESH_BENCHMARK [METHODS=probe,1,2,3,4,5,repeat2] [TRUTH=6] [X0= X1= Y0=
#       Y1=] every method on one area (also cont<speed>, dwell<level>,
#       repeat<level>), then a TRUTHxTRUTH nozzle-touch grid judges them;
#       JSON + HTML report on the helper (benchmarks/). Wrapped by
#       MESH_BENCHMARK_RUN (lidar.example.cfg: soak first)
#   FIRST_LAYER_SCAN PHASE=before|after|cancel  first-layer check: before
#       scans the bare plate under the file's objects (exclude_object) +
#       [MARGIN=8], strips 26mm apart ([STRIP_SHIFT=0] moves them, a test),
#       rows [STEP=2] (coarser until one scan
#       fits [MAX_TIME=120]s), [HEIGHT=] sliced first layer, FILAMENT_TYPE=,
#       FILAMENT_NAME=, [PRINT_MIN=x,y PRINT_MAX=x,y] the slicer's first
#       layer incl. brim/skirt (the layer-2 prime keeps off it); after
#       (layer 2, or FINAL=1 from END_PRINT for one-layer prints; never
#       below the nozzle or on top of a finished part) retracts [RETRACT=1],
#       lets the nozzle cool by [COOL=30], scans the same strips and rows,
#       has the helper compute the thickness map (fl_analyze), heats up and
#       puts the print back. Bed mesh off during both scans. Per object a
#       verdict: failed (no plastic in its outline), borderline (coverage
#       < 80 % or median < 0.7 x the height: report only), ok; "raised"
#       (>= 8 cells above max(0.4mm, 2 x the height): report only). With the
#       First_Layer_Action switch on, failed objects are excluded
#       (EXCLUDE_OBJECT) and the print pauses when none would be left or
#       nothing stuck at all. First_Layer_Learn: half the error per print
#       (max 0.03mm per print, 0.15mm total; failed and excluded objects
#       left out) becomes the filament's Z offset (fl_zoffset), set by
#       FILAMENT_APPLY (filament_store.py) at the next start
#   FIRST_LAYER_BIAS [VALUE=] [CLEAR=1] [PLATE=] [FILAMENT=]
#       the first-layer check's LiDAR bias (LiDAR minus true height, mm) per
#       plate and filament (fl_bias), taken off before it reports or learns
#   LIDAR_TREND  the trend page on the helper (trend.html): saved values,
#       pre-flight and print-check records, the active mesh
#
# Print checks (hooks in lidar.example.cfg, each behind a switch, off by
# default; none of them raises, a LiDAR problem never stops the print except
# LIDAR_PLATE_CHECK ABORT=1 on debris):
#   LIDAR_PREFLIGHT [PLATE=] [FILAMENT_NAME=] [FILAMENT_TYPE=]
#       [FIRST_LAYER_HEIGHT=] [NOZZLE=]  service, module temperature, self
#       test and line coverage at the zero reference; preflight_ok for 3 h;
#       keeps the parameters as the print's job context
#   LIDAR_SOAK [BED_TEMP=] [SPOTS=] [INTERVAL=40] [THRESHOLD=0.012]
#       [SETTLED=2] [MAX_CHECKS=18] [FALLBACK=0]  waits until the heated bed
#       stops moving (home spot and mesh corners); soak_fallback_gcode when
#       the LiDAR can't
#   LIDAR_PLATE_CHECK [PLATE=] [THRESHOLD=0.10] [ABORT=1]  debris in this
#       job's scans, a different plate (exposure)
#   LIDAR_PURGE_CHECK PRINT_MIN= PRINT_MAX= [HEIGHT=] [APPLY=1]
#       [FALLBACK="..."]  purge patch (_LIDAR_PURGE_PATCH) beside the print,
#       its thickness against the first layer: how far the Z offset is off
#   LIDAR_LAYER_CHECK [LAYER=]  mid-print: one strip per object, tops more
#       than 0.8 mm low or 0.3 mm high reported (report only, at most 60 s)
#
# Copy or symlink into klippy/plugins (see docs/install-k1max.md).
# Part of FreeTheBeam, https://github.com/PainfulDirt/FreeTheBeam
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import array
import errno
import json
import logging
import math
import os
import re
import select
import socket
import sys
import time
import zlib

try:
    from . import lidar_checks
except ImportError:
    # imported as the top-level module "lidar" (the helper service, the
    # tests), or only lidar.py linked into klippy: the file next to the
    # real lidar.py
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    import lidar_checks

# FreeTheBeam release (also in driver/lidar_serial.py and CHANGELOG.md)
VERSION = "1.1.0"

ETX = b"\x03"
NAN = float("nan")

# profile bins: 0.05mm from -14.5 to +14.5mm of the laser line
BIN = 0.05
BIN_MIN = -14.5
NBINS = 580
# level 0 points of a fully seen laser line (as lidar_service.FULL_LINE)
FULL_LINE = 1520

# per-filament data keys (as filament_store.py's): "<name>|<nozzle %.1f>"; a key
# saved before the nozzle was part of it has no "|<nozzle>" and is the 0.4
# nozzle's: read when the new key has no value, never written
NOZZLE_SEP = "|"
NOZZLE_DEFAULT = 0.4
NOZZLE_MIN, NOZZLE_MAX = 0.1, 2.0


def filament_name_key(name, ftype=""):
    """The name part of a filament key (filament_store.filament_key): spaces
    as "_", quotes removed, else the type, else "unknown"."""
    for v in (name, ftype):
        k = str(v or "").replace(" ", "_").replace('"', "").replace("'", "")
        if k:
            return k
    return "unknown"


def split_filament_key(key):
    """(name, nozzle text "%.1f") of a key; (key, None) for an old key."""
    key = str(key)
    base, sep, tail = key.rpartition(NOZZLE_SEP)
    if sep and base:
        try:
            n = float(tail)
        except ValueError:
            n = None
        if n is not None and math.isfinite(n):
            return base, "%.1f" % n
    return key, None


def legacy_filament_key(key):
    """The old key (no nozzle) that also counts for key, or None: only a
    0.4 nozzle key has one."""
    base, n = split_filament_key(key)
    if n != "%.1f" % NOZZLE_DEFAULT or split_filament_key(base)[1]:
        return None
    return base


def filament_table_get(table, key):
    """table[key], else the 0.4 nozzle's old key's value; None = none."""
    if not isinstance(table, dict):
        return None
    v = table.get(key)
    if v is None:
        old = legacy_filament_key(key)
        if old is not None:
            v = table.get(old)
    return v


# pacing of the heavy pure-Python analysis (mesh_fine, fl_analyze, group_row):
# the helper service sets this to a callable where it shares the printer's
# CPU with Klipper (lidar_service.py --profile printer); called once per
# row/strip
_TICK = None


def _tick():
    if _TICK is not None:
        _TICK()


def bin_center(b):
    return BIN_MIN + (b + 0.5) * BIN


def reduce_caps(caps):
    """The captures of one stop in NBINS bins (mm, NaN = empty): the median
    per bin, so a stray point (ambient light, gloss on dark plates) doesn't
    pull it."""
    vals = [None] * NBINS
    for c in caps:
        for p in c:
            b = int((p[0] * 0.001 - BIN_MIN) / BIN)
            if 0 <= b < NBINS:
                if vals[b] is None:
                    vals[b] = [p[2]]
                else:
                    vals[b].append(p[2])
    out = array.array("f", [NAN]) * NBINS
    for i, v in enumerate(vals):
        if v:
            v.sort()
            m = len(v) // 2
            out[i] = 0.001 * (v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m]))
    return out


def median(v):
    v = sorted(x for x in v if x == x)
    if not v:
        return NAN
    m = len(v) // 2
    return v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m])


def linfit(xs, ys):
    n = len(xs)
    if n < 2:
        return 0.0, (ys[0] if ys else 0.0)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return 0.0, my
    k = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return k, my - k * mx


def line_areas(base, scan, x, x_dir, line_x, half=1.2):
    """Plastic cross-section (mm2) at each line X in one row.

    base/scan: binned distances of the same row without and with the print.
    """
    X = [x + x_dir * bin_center(b) for b in range(NBINS)]
    h = [b - s for b, s in zip(base, scan)]   # plastic is closer
    # drift between the two scans (tilt + offset) from the bare parts
    fx, fy = [], []
    for b in range(NBINS):
        if h[b] == h[b] and abs(h[b]) < 0.08 and all(
                abs(X[b] - lx) > 0.9 for lx in line_x):
            fx.append(X[b])
            fy.append(h[b])
    if len(fx) > 50:
        k, c = linfit(fx, fy)
        h = [v - (k * xx + c) for v, xx in zip(h, X)]
    out = []
    for lx in line_x:
        a, cnt = 0.0, 0
        for b in range(NBINS):
            if abs(X[b] - lx) < half:
                cnt += 1
                if h[b] == h[b]:
                    a += min(max(h[b], -0.05), 0.8) * BIN
        out.append(abs(a) if cnt else NAN)
    return out


W_ACC, W_DEC, EDGE = 8.0, 3.0, 2.0


def pa_fit(ys, A, test):
    """PA from the per-row line areas A[row][line] of the PA test.

    With PA too low a line thins after speeding up and bulges after slowing
    down; too high, the other way round. Per line
      score = extra area after decelerations - missing area after
              accelerations (in mm of line, against its steady sections)
    and a straight line through score vs PA crosses zero at the right PA.
    """
    n = len(test["pa"])
    step = median([abs(b - a) for a, b in zip(ys, ys[1:])])
    bounds, y = [], test["y0"]
    for seglen, v in test["segments"]:
        bounds.append((y, y + seglen, v))
        y += seglen
    nominal = test["height"] * test["width"]

    def med(i, lo, hi):
        lo, hi = min(lo, hi), max(lo, hi)
        v = [A[r][i] for r in range(len(ys)) if lo <= ys[r] <= hi]
        return median(v) if len(v) >= 3 else NAN

    def excess(i, at, d, w, ref):
        lo, hi = sorted((at, at + d * w))
        return sum(A[r][i] - ref for r in range(len(ys))
                   if lo <= ys[r] <= hi and A[r][i] == A[r][i]) * step / ref

    report, scores, steady = [], [], []
    for i in range(n):
        d = test["dirs"][i]
        acc, dec = [], []
        for j in range(len(bounds) - 1):
            a0, a1, va = bounds[j]
            b0, b1, vb = bounds[j + 1]
            # +Y: from segment j into j+1 at a1; -Y: from j+1 into j
            cur, nxt = (va, vb) if d > 0 else (vb, va)
            w = W_ACC if nxt > cur else W_DEC
            if d > 0:
                ref = med(i, b0 + w, b1 - EDGE)
            else:
                ref = med(i, a0 + EDGE, a1 - w)
            if not ref > 0:
                continue
            (acc if nxt > cur else dec).append(excess(i, a1, d, w, ref))
        fast = median([med(i, b[0] + W_ACC, b[1] - W_ACC)
                       for b in bounds if b[2] == test["fast"]])
        steady.append(fast)
        ma = sum(acc) / len(acc) if acc else NAN
        md = sum(dec) / len(dec) if dec else NAN
        scores.append(md - ma)
        report.append(
            "  PA %.3f: line %.3f mm2 (%.0f%%), after accel %+.2f mm,"
            " after decel %+.2f mm, score %+.2f" % (
                test["pa"][i], fast, 100 * fast / nominal, ma, md, md - ma))
    res = {"ok": False, "pa_tested": test["pa"],
           "scores": [round(s, 4) if s == s else None for s in scores],
           "line_area": [round(s, 4) if s == s else None for s in steady]}
    good = [i for i in range(n)
            if scores[i] == scores[i] and steady[i] > 0.3 * nominal]
    if len(good) < 4:
        res["reason"] = "only %d of %d lines were found" % (len(good), n)
    else:
        px = [test["pa"][i] for i in good]
        sy = [scores[i] for i in good]
        k, c = linfit(px, sy)
        my = sum(sy) / len(sy)
        ss = sum((v - my) ** 2 for v in sy)
        r2 = (1 - sum((v - (k * p + c)) ** 2 for p, v in zip(px, sy)) / ss
              if ss > 0 else 0.0)
        res.update({"slope": round(k, 3), "r2": round(r2, 3)})
        if k >= 0:
            res["reason"] = "score doesn't fall with PA (r2 %.2f)" % (r2,)
        else:
            best = -c / k
            res["pa_fit"] = round(best, 4)
            lo, hi = min(test["pa"]), max(test["pa"])
            if best < lo - 0.5 * (hi - lo) / (n - 1) or best > hi:
                res["reason"] = "PA %.3f is outside the tested range" % (best,)
            elif r2 < 0.5:
                res["reason"] = "measurement too noisy (r2 %.2f)" % (r2,)
            else:
                res["ok"] = True
                res["pa"] = round(max(best, 0.0), 4)
    report.append("LiDAR PA fit: %s" % (
        "PA %.4f (r2 %.2f)" % (res["pa"], res["r2"]) if res["ok"]
        else res.get("reason")))
    res["report"] = report
    return res


def quad_fit(pts):
    """Least squares d = c0 + c1 u + c2 v + c3 u^2 + c4 u v + c5 v^2 through
    (x, y, d) points, u = (x - 150) / 150, v = (y - 150) / 150."""
    rows = []
    for x, y, d in pts:
        u, v = (x - 150.0) / 150.0, (y - 150.0) / 150.0
        rows.append(([1.0, u, v, u * u, u * v, v * v], d))
    ata = [[sum(r[i] * r[k] for r, d in rows) for k in range(6)]
           for i in range(6)]
    atb = [sum(r[i] * d for r, d in rows) for i in range(6)]
    return solve(ata, atb)


def quad_eval(c, x, y):
    u, v = (x - 150.0) / 150.0, (y - 150.0) / 150.0
    return c[0] + c[1] * u + c[2] * v + c[3] * u * u + c[4] * u * v \
        + c[5] * v * v


def plane_fit(pts):
    """Least squares d = a + b*x + c*y through (x, y, d) points. None when
    the points don't span a plane (all on one line, e.g. one scan row)."""
    pts = list(pts)
    n = len(pts)
    if n < 3:
        return None
    # centred sums: the singularity check is relative to the spread
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    md = sum(p[2] for p in pts) / n
    sxx = sxy = syy = sxd = syd = 0.0
    for x, y, d in pts:
        u, v, w = x - mx, y - my, d - md
        sxx += u * u
        sxy += u * v
        syy += v * v
        sxd += u * w
        syd += v * w
    # a spread of rounding errors only (all x or all y the same) is none
    if sxx <= 1e-12 * n * (mx * mx + 1.0) or \
            syy <= 1e-12 * n * (my * my + 1.0):
        return None
    dm = sxx * syy - sxy * sxy
    if dm <= 1e-9 * sxx * syy:
        return None
    b = (sxd * syy - syd * sxy) / dm
    c = (syd * sxx - sxd * sxy) / dm
    return [md - b * mx - c * my, b, c]


def cross_fit(scan, test, tick=None):
    """Find the printed cross in a scan.

    test: {"cx", "cy", "arm", "height"}, the cross as commanded (nozzle
    coordinates). Returns where the scan sees the arm along Y (its X) and
    the arm along X (its Y), in the scan's own coordinates, and the line
    height: {"ok", "x", "y", "h", ...}.
    """
    ys, rows = scan["ys"], scan["rows"]
    X = [scan["x"] + scan["x_dir"] * bin_center(b) for b in range(NBINS)]
    res = {"ok": False}
    # bare plate: plane fit, leaving out what is closer (plastic)
    pts = [(X[b], y, row[b]) for y, row in zip(ys, rows)
           for b in range(0, NBINS, 4) if row[b] == row[b]]
    if len(pts) < 1000:
        res["reason"] = "scan is empty (%d points)" % (len(pts),)
        return res
    coef = None
    for it in range(4):
        use = pts if coef is None else [
            p for p in pts
            if coef[0] + coef[1] * p[0] + coef[2] * p[1] - p[2] < 0.08]
        coef = plane_fit(use)
        if coef is None:
            res["reason"] = "no plate found"
            return res
        if tick:
            tick()
    # thin white lines read low (the laser light spreads inside them): a
    # 1-layer cross shows ~0.1 of its 0.2 mm
    thr = 0.25 * test["height"]
    # plastic weight per point: its height where it stands out, else 0
    P = []
    for y, row in zip(ys, rows):
        base = coef[0] + coef[2] * y
        P.append([max(0.0, base + coef[1] * X[b] - row[b])
                  if row[b] == row[b] and
                  base + coef[1] * X[b] - row[b] > thr else 0.0
                  for b in range(NBINS)])
        if tick:
            tick()

    def peak(w, k):
        sm = [sum(w[max(0, i - k):i + k + 1]) for i in range(len(w))]
        return max(range(len(sm)), key=lambda i: sm[i])

    # first guess: the arm along Y is the column with the most plastic,
    # the arm along X the row with the most
    xp = X[peak([sum(r[b] for r in P) for b in range(NBINS)], 5)]
    yp = ys[peak([sum(r) for r in P], 2)]
    win, gap = 1.5, 3.0
    # arm along Y: plastic centroid in X, row by row (away from the other arm)
    xs, rows_y = [], []
    for r, y in enumerate(ys):
        if abs(y - yp) < gap:
            continue
        w = [(P[r][b], X[b]) for b in range(NBINS)
             if abs(X[b] - xp) < win and P[r][b] > 0]
        if len(w) >= 3:
            xs.append(sum(a * x for a, x in w) / sum(a for a, x in w))
            rows_y.append(y)
    # arm along X: plastic centroid in Y, column by column
    yc, cols_x = [], []
    xm = median(xs) if xs else xp
    for b in range(NBINS):
        if abs(X[b] - xm) < gap:
            continue
        w = [(P[r][b], ys[r]) for r in range(len(ys))
             if abs(ys[r] - yp) < win and P[r][b] > 0]
        if len(w) >= 2:
            yc.append(sum(a * y for a, y in w) / sum(a for a, y in w))
            cols_x.append(X[b])
    tops = [max(P[r][b] for b in range(NBINS) if abs(X[b] - xm) < win)
            for r, y in enumerate(ys) if y in rows_y]
    res.update({"rows": len(xs), "cols": len(yc),
                "plane": [round(c, 5) for c in coef]})
    if len(xs) < 20 or len(yc) < 50:
        res["reason"] = ("cross not found (arm along Y in %d rows, arm along"
                         " X in %d columns)" % (len(xs), len(yc)))
        return res
    res.update({"ok": True, "x": round(xm, 4), "y": round(median(yc), 4),
                "h": round(median(tops), 4),
                "x_spread": round(median([abs(v - xm) for v in xs]), 4),
                "y_len": round(max(rows_y) - min(rows_y), 2),
                "x_len": round(max(cols_x) - min(cols_x), 2)})
    return res


def offset_solve(fits, test, ref_z):
    """Laser offset from cross fits at two nozzle heights.

    fits: [(z, x_offset used, y_offset used, cross_fit result)]. Where the
    scan sees the arm along Y (X) and along X (Y), against where it was
    printed, is the error of the offset used. The laser sees the top of the
    lines, (z - line height) below the nozzle, so the offsets belong to that
    height; a line through both gives the offset at ref_z and per mm.
    """
    report, pts = [], []
    for z, xo, yo, f in fits:
        if not f.get("ok"):
            return {"ok": False, "reason": "Z%.1f: %s" % (z, f.get("reason")),
                    "report": ["LiDAR offset: Z%.1f: %s" % (
                        z, f.get("reason"))], "fits": [x[3] for x in fits]}
        xt = xo + test["cx"] - f["x"]
        yt = yo + test["cy"] - f["y"]
        d = z - f["h"]
        pts.append((d, xt, yt))
        report.append(
            "  Z%.1f: cross seen at X%.2f Y%.2f (printed X%.2f Y%.2f), lines"
            " %.2fmm high, arms %.1f / %.1fmm -> offset X%.3f Y%.3f" % (
                z, f["x"], f["y"], test["cx"], test["cy"], f["h"],
                f["x_len"], f["y_len"], xt, yt))
    (d1, x1, y1), (d2, x2, y2) = pts
    kx, ky = (x2 - x1) / (d2 - d1), (y2 - y1) / (d2 - d1)
    res = {"ok": True, "fits": [x[3] for x in fits],
           "x_offset": round(x1 + kx * (ref_z - d1), 3),
           "y_offset": round(y1 + ky * (ref_z - d1), 3),
           "x_per_z": round(kx, 4), "y_per_z": round(ky, 4)}
    report.append(
        "LiDAR offset at Z%.1f: X%.3f Y%.3f, per mm of height X%+.3f"
        " Y%+.3f" % (ref_z, res["x_offset"], res["y_offset"], kx, ky))
    if abs(kx) > 1.0 or abs(ky) > 3.0:
        res.update(ok=False, reason="implausible change with height"
                   " (X%+.2f Y%+.2f per mm)" % (kx, ky))
    res["report"] = report
    return res


def strip_column(rows, half_x=3.0):
    """Heights along the middle of a strip scan: per row the median of the
    bins within half_x mm of the profile centre, as -distance (mm, NaN =
    nothing seen). This close to the centre the profile's own tilt (~0.04mm
    per mm of profile, the LiDAR's mounting) doesn't matter."""
    lo = max(0, int(round((-half_x - BIN_MIN) / BIN)))
    hi = min(NBINS, int(round((half_x - BIN_MIN) / BIN)))
    return [-median(r[lo:hi]) for r in rows]


def twist_at(twist, x):
    """LiDAR twist correction (mm) at laser X: linear between the
    LIDAR_TWIST_CALIBRATE spots, the end values outside them."""
    if not twist or "xs" not in twist:
        return 0.0
    return _table_at(twist["xs"], twist["comp"], x)


def line_slope(spots, comp, k):
    """Slope of comp along coordinate k of the spots [(x, y)], one slope
    for all the lines (spots sharing the other coordinate) with an offset of
    their own: along Y the lines at different X differ by the X twist.
    Returns (slope, its standard error, scatter)."""
    lines = {}
    for sp, c in zip(spots, comp):
        lines.setdefault(sp[1 - k], []).append((sp[k], c))
    pts = []
    for v in lines.values():
        ma = sum(a for a, c in v) / len(v)
        mc = sum(c for a, c in v) / len(v)
        pts += [(a - ma, c - mc) for a, c in v]
    sxx = sum(a * a for a, c in pts)
    if sxx <= 0:
        return 0.0, 0.0, 0.0
    slope = sum(a * c for a, c in pts) / sxx
    dof = max(1, len(pts) - 1 - len(lines))
    sd = math.sqrt(sum((c - slope * a) ** 2 for a, c in pts) / dof)
    return slope, sd / math.sqrt(sxx), sd


# --- Grid calibration against the nozzle (LIDAR_GRID_CALIBRATE). The method
# and this analysis follow Axis Twist Mesh by sterling5241
# (github.com/sterling5241/axis-mesh), used with the author's permission:
# agreeing nozzle taps, the sensor on the same spot before moving on, the
# difference split into an X curve, a Y curve and the rest.
MIN_AGREEING_TAPS = 3


def drift_fit_spots(meas):
    """meas: {spot: [(time, value), ...]} over passes in alternating order.
    Fits a value per spot + one linear drift in time (the sensor against
    the nozzle warms up on a hot bed: ~6 um/min seen on 2026-11-01).
    Returns ({spot: value at the mean time}, drift per s, spread), spread =
    the largest disagreement between the passes once the drift is out."""
    num = den = 0.0
    for v in meas.values():
        mt = sum(t for t, d in v) / len(v)
        md = sum(d for t, d in v) / len(v)
        num += sum((t - mt) * (d - md) for t, d in v)
        den += sum((t - mt) ** 2 for t, d in v)
    k = num / den if den > 0 else 0.0
    tm = sum(t for v in meas.values() for t, d in v) / sum(
        len(v) for v in meas.values())
    vals, spread = {}, 0.0
    for sp, v in meas.items():
        r = [d - k * (t - tm) for t, d in v]
        vals[sp] = sum(r) / len(r)
        spread = max(spread, max(r) - min(r))
    return vals, k, spread


def agreeing_value(taps, k, tolerance):
    """Mean of the k readings closest together if they lie within
    tolerance of each other, else None (tap again)."""
    if len(taps) < k:
        return None
    ordered = sorted(taps)
    best = None
    for i in range(len(ordered) - k + 1):
        group = ordered[i:i + k]
        spread = group[-1] - group[0]
        if spread <= tolerance and (best is None or spread < best[0]):
            best = (spread, group)
    return sum(best[1]) / k if best is not None else None


def grid_analyze(xs, ys, d, tolerance=0.010):
    """d[(i, j)] = sensor - nozzle (mm) at (xs[i], ys[j]), points may be
    missing. The mean is the constant offset; the rest is fitted as an X
    curve + a Y curve (backfitting: on a full grid the first pass is the
    row/column-mean least-squares fit), and what is left after both is the
    interaction. Also flags suspect points and edge rows/columns."""
    nx, ny = len(xs), len(ys)
    present = sorted(d, key=lambda k: (k[1], k[0]))
    mean = sum(d[k] for k in present) / len(present)
    res = [[d[(i, j)] - mean if (i, j) in d else None for i in range(nx)]
           for j in range(ny)]
    cols = dict((i, [j for j in range(ny) if res[j][i] is not None])
                for i in range(nx))
    rows = dict((j, [i for i in range(nx) if res[j][i] is not None])
                for j in range(ny))
    if any(not v for v in cols.values()) or any(not v for v in rows.values()):
        raise ValueError("a whole row or column of the grid is missing")
    full = len(present) == nx * ny
    x_eff, y_eff = [0.0] * nx, [0.0] * ny
    for _ in range(1 if full else 50):
        x_eff = [sum(res[j][i] - y_eff[j] for j in cols[i]) / len(cols[i])
                 for i in range(nx)]
        m = sum(len(cols[i]) * x_eff[i] for i in range(nx)) / len(present)
        x_eff = [v - m for v in x_eff]
        y_eff = [sum(res[j][i] - x_eff[i] for i in rows[j]) / len(rows[j])
                 for j in range(ny)]
    inter = [[None if res[j][i] is None else res[j][i] - x_eff[i] - y_eff[j]
              for i in range(nx)] for j in range(ny)]

    def rms(vals):
        vals = list(vals)
        return math.sqrt(sum(v * v for v in vals) / len(vals))
    iv = [inter[j][i] for i, j in present]
    return {"count": len(present), "mean_offset": mean,
            "rms_residual": rms(res[j][i] for i, j in present),
            "x_effect": x_eff, "y_effect": y_eff,
            "x_effect_range": max(x_eff) - min(x_eff),
            "y_effect_range": max(y_eff) - min(y_eff),
            "interaction": inter, "interaction_rms": rms(iv),
            "interaction_max": max(abs(v) for v in iv),
            "suspect_points": _grid_suspects(inter, xs, ys, tolerance),
            "edge_warnings": _grid_edges("X", xs, x_eff)
            + _grid_edges("Y", ys, y_eff)}


def _grid_suspects(inter, xs, ys, tolerance):
    """Points of the interaction far off the median of their neighbours
    (robust MAD threshold): likely one bad reading."""
    nx, ny = len(xs), len(ys)
    if nx < 3 or ny < 3:
        return []
    dev = {}
    for j in range(ny):
        for i in range(nx):
            if inter[j][i] is None:
                continue
            nb = [inter[jj][ii] for jj in range(max(0, j - 1), min(ny, j + 2))
                  for ii in range(max(0, i - 1), min(nx, i + 2))
                  if (ii, jj) != (i, j) and inter[jj][ii] is not None]
            if len(nb) >= 3:
                dev[(i, j)] = inter[j][i] - median(nb)
    if len(dev) < 5:
        return []
    sigma = 1.4826 * median([abs(v) for v in dev.values()])
    limit = max(4.0 * sigma, 2.0 * tolerance)
    return [(xs[i], ys[j], round(v, 4)) for (i, j), v in sorted(
        dev.items(), key=lambda kv: kv[0][::-1]) if abs(v) > limit]


def _grid_edges(axis, pos, eff):
    """An outer row/column whose effect breaks from the trend of the two
    next to it far more than the interior curve does."""
    n = len(eff)
    if n < 5:
        return []
    second = [eff[k - 1] - 2 * eff[k] + eff[k + 1] for k in range(1, n - 1)]
    limit = max(3.0 * median([abs(v) for v in second[1:-1]]), 0.02)
    out = []
    for edge, a, b in ((0, 1, 2), (n - 1, n - 2, n - 3)):
        jump = eff[edge] - (2 * eff[a] - eff[b])
        if abs(jump) > limit:
            out.append((axis, pos[edge], round(jump, 4)))
    return out


def ytwist_at(twist, y):
    """The same along laser Y (LIDAR_TWIST_CALIBRATE AXIS=Y, carried in
    the twist dict as ys/ycomp)."""
    if not twist or "ys" not in twist:
        return 0.0
    return _table_at(twist["ys"], twist["ycomp"], y)


CAL_HOT = 45.0    # C: calibrations at or above it form the hot group
CAL_RUNS = 5      # runs kept per bed temperature


def cal_runs(entry):
    """The runs of one lidar_cal_by_temp entry (an entry from before
    2026-11-02 is one run)."""
    if "runs" in entry:
        return list(entry["runs"])
    return [dict((k, entry[k]) for k in ("twist", "ytwist", "time")
                 if k in entry)]


def average_tables(tabs, key):
    """Weighted mean of tables [(table, weight)] at the union of their
    points (key "xs" or "ys", values "comp")."""
    pts = sorted(set(p for t, w in tabs for p in t[key]))
    tw = sum(w for t, w in tabs)
    return {key: pts, "comp": [round(sum(
        w * _table_at(t[key], t["comp"], p) for t, w in tabs) / tw, 5)
        for p in pts]}


def plate_of(run):
    """The plate (LIDAR_PLATE) a calibration run or table was made on; None
    for untagged ones (made before plates or with none set)."""
    return run.get("plate") if isinstance(run, dict) else None


def tables_for_temp(store, temp, plate=None):
    """The LiDAR tables for bed temperature temp from lidar_cal_by_temp
    ({"70": {"runs": [{"twist": ..., "ytwist": ...}, ...]}, ...}): the
    weighted mean of every run of its group (hot: bed >= CAL_HOT, else
    cold; per table, the other group's if its own has none). Between 60 and 100C the
    tables agreed within the scatter between runs (2026-11-01), so more
    runs beat picking the nearest temperature. With a plate: only its
    runs, untagged runs only where a group has none of it, other plates'
    never. Returns (twist, ytwist, note)."""
    runs = [(float(t), r) for t, e in (store or {}).items()
            for r in cal_runs(e)]
    hot = temp >= CAL_HOT
    out, notes = [], []
    for name, key in (("twist", "xs"), ("ytwist", "ys")):
        have = [x for x in runs if x[1].get(name)]
        untagged = False
        if plate is None:
            group = [x for x in have if (x[0] >= CAL_HOT) == hot] or have
        else:
            group = []
            for same in (True, False):
                g = [x for x in have if ((x[0] >= CAL_HOT) == hot) == same]
                mine = [x for x in g if plate_of(x[1]) == plate]
                group = mine or [x for x in g if plate_of(x[1]) is None]
                if group:
                    untagged = not mine
                    break
        tabs = [(r[name], float(r[name].get("w", 1))) for t, r in group]
        if not tabs:
            out.append(None)
            continue
        out.append(average_tables(tabs, key))
        temps = sorted(set(t for t, r in group))
        notes.append("%s %d %srun%s (%sC)" % (
            name, len(tabs), "untagged " if untagged else "",
            "" if len(tabs) == 1 else "s",
            "/".join("%.0f" % t for t in temps)))
    return out[0], out[1], ", ".join(notes)


PLATE_NAME = re.compile(r"[a-z0-9_]{1,32}\Z")


def plate_runs(store):
    """{plate (None: untagged): {temperature: [run times]}} of
    lidar_cal_by_temp."""
    out = {}
    for t, e in (store or {}).items():
        for r in cal_runs(e):
            out.setdefault(plate_of(r), {}).setdefault(t, []).append(
                r.get("time") or "")
    return out


def drop_plate_runs(store, plate):
    """lidar_cal_by_temp without the runs of plate and the untagged ones
    (everything when plate is None)."""
    out = {}
    if plate is None:
        return out
    for t, e in (store or {}).items():
        keep = [r for r in cal_runs(e) if plate_of(r) not in (None, plate)]
        if keep:
            out[t] = {"runs": keep}
    return out


RESCAN_SHARE = 0.3   # a column with fewer frames than this share of the
RESCAN_MAX = 2       # median column is scanned again (at most this many)


def poor_columns(xs, kept):
    """Columns of a moving scan to scan again: fewer kept frames
    ({x: n}) than RESCAN_SHARE of the median column (and at least the 2
    mesh_points needs); none if more than RESCAN_MAX are (not a hiccup
    then)."""
    if not xs:
        return []
    need = max(2.0, RESCAN_SHARE * median([kept[x] for x in xs]))
    poor = [x for x in xs if kept[x] < need]
    return poor if len(poor) <= RESCAN_MAX else []


def _table_at(xs, comp, x):
    if x <= xs[0]:
        return comp[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return comp[i - 1] + t * (comp[i] - comp[i - 1])
    return comp[-1]


def _fill_column(col):
    """Fill NaN entries of a mesh column from its neighbours (in place);
    returns how many, None if fewer than two values are there."""
    have = [j for j, v in enumerate(col) if v == v]
    if len(have) < 2:
        return None
    n = 0
    for j, v in enumerate(col):
        if v != v:
            lo = max([k for k in have if k < j], default=None)
            hi = min([k for k in have if k > j], default=None)
            if lo is None or hi is None:
                col[j] = col[hi if lo is None else lo]
            else:
                col[j] = col[lo] + (col[hi] - col[lo]) * (j - lo) / (hi - lo)
            n += 1
    return n


def _mesh_result(res, cols, xs, ys):
    # rows = Y, relative to the median: the heights are -distance, only
    # differences mean anything (Klipper's zero reference does the rest)
    flat = sorted(v for c in cols for v in c)
    mid = median(flat)
    res.update({"ok": True, "range": round(flat[-1] - flat[0], 4),
                "matrix": [[round(cols[i][j] - mid, 5)
                            for i in range(len(xs))] for j in range(len(ys))]})
    return res


def column_value(fr, y, half_y=1.5):
    """Height at y from a column's frames fr = sorted [(frame y, height)]:
    the median of the frames within half_y, else linear between the
    nearest frame on each side, else the nearest one (NaN if none)."""
    near = [h for fy, h in fr if abs(fy - y) <= half_y + 1e-6]
    if near:
        return median(near)
    lo = [f for f in fr if f[0] < y]
    hi = [f for f in fr if f[0] > y]
    if lo and hi:
        (y0, h0), (y1, h1) = lo[-1], hi[0]
        return h0 + (h1 - h0) * (y - y0) / (y1 - y0)
    if lo or hi:
        return (lo[-1] if lo else hi[0])[1]
    return NAN


def mesh_points(path, rows, xs, ys, half_x=3.0, twist=None, half_y=1.5):
    """Bed mesh from frames along columns (LIDAR_BED_MESH levels 1-3):
    path[k] = (x, y) where frame rows[k] was taken (standing still, or the
    middle of what it saw while moving along Y). Line centre +-half_x; per
    grid point (xs[i], ys[j]) the frames of column xs[i] within half_y, or
    the nearest frames around it; minus the twist correction at xs[i]."""
    res = {"ok": False, "xs": list(xs), "ys": list(ys)}
    hs = strip_column(rows, half_x)
    by_col = {}
    for (px, py), h in zip(path, hs):
        if h == h:
            by_col.setdefault(round(px, 2), []).append((py, h))
    cols, spread = [], []
    for x in xs:
        fr = sorted(by_col.get(round(x, 2), []))
        if len(fr) < 2:
            res["reason"] = "the LiDAR saw nothing along X%.1f" % (x,)
            return res
        col = []
        for y in ys:
            near = [h for fy, h in fr if abs(fy - y) <= half_y + 1e-6]
            if len(near) > 1:
                spread.append(max(near) - min(near))
            col.append(column_value(fr, y, half_y))
        tw = twist_at(twist, x)
        cols.append([v - tw - ytwist_at(twist, y) for v, y in zip(col, ys)])
    res.update({"filled": 0, "frames": len(path),
                "spread": round(median(spread), 4) if spread else None,
                "twist": [round(twist_at(twist, x), 4) for x in xs]})
    return _mesh_result(res, cols, xs, ys)


def direction_lag(path, rows, moves, half_x=3.0):
    """Moving scans: how far the frames' Y is off along the move (the frame
    timing, LIDAR_TIMING, measured standing still). Columns scanned both
    ways disagree by twice that: find the shift d (mm, + = the frame looked
    further along its move than assumed) that makes the two directions
    agree. moves[k] = (span, dir) per frame. Returns {"shift", "rms",
    "rms0", "n"} or None."""
    hs = strip_column(rows, half_x)
    cols = {}
    for (x, y), h, (span, d) in zip(path, hs, moves):
        if h == h and d:
            cols.setdefault(round(x, 2), {1: [], -1: []})[d].append((y, h))
    pairs = [(sorted(c[1]), sorted(c[-1])) for c in cols.values()
             if len(c[1]) > 3 and len(c[-1]) > 3]
    if not pairs:
        return None

    def mis(dd):
        e = []
        for up, dn in pairs:
            dn2 = [(y - dd, h) for y, h in dn]
            for y, h in up:
                yy = y + dd
                if dn2[0][0] <= yy <= dn2[-1][0]:
                    e.append(h - column_value(dn2, yy, 0.0))
        if len(e) < 4:
            return None
        mu = sum(e) / len(e)
        return math.sqrt(sum((v - mu) ** 2 for v in e) / len(e))
    best = None
    for i in range(-40, 41):
        r = mis(i * 0.25)
        if r is not None and (best is None or r < best[1]):
            best = (i * 0.25, r)
    if best is None:
        return None
    r0 = mis(0.0)
    return {"shift": best[0], "rms": round(best[1], 5),
            "rms0": None if r0 is None else round(r0, 5), "n": len(pairs)}


# --- surfaces: least squares polynomials in X/Y, order picked by
# leave-one-out (the nozzle-touch correction of the ultimate mesh)
def solve(a, b):
    """Solve a x = b (small dense system, Gauss-Jordan with pivoting)."""
    n = len(b)
    m = [list(row) + [v] for row, v in zip(a, b)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            raise ValueError("singular")
        m[c], m[p] = m[p], m[c]
        for r in range(n):
            if r != c:
                f = m[r][c] / m[c][c]
                m[r] = [x - f * y for x, y in zip(m[r], m[c])]
    return [m[i][n] / m[i][i] for i in range(n)]


def _poly_row(x, y, order):
    # scaled to about +-1 over the bed, for a well-conditioned fit
    u, v = (x - 150.0) / 150.0, (y - 150.0) / 150.0
    return [u ** i * v ** (d - i) for d in range(order + 1)
            for i in range(d + 1)]


def poly_fit(pts, order):
    """pts [(x, y, value)] -> coefficients of a polynomial of `order`."""
    rows = [_poly_row(x, y, order) for x, y, v in pts]
    n = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(n)]
           for i in range(n)]
    atb = [sum(r[i] * p[2] for r, p in zip(rows, pts)) for i in range(n)]
    return solve(ata, atb)


def poly_eval(coef, order, x, y):
    return sum(c * t for c, t in zip(coef, _poly_row(x, y, order)))


def ref_height(xs, ys, matrix, ref, radius=60.0):
    """Mesh height at the zero reference from a smooth fit over the points
    within `radius` (quadratic, plane with few points), None if too few.
    The mesh is pinned to this height (Z is homed or touched there): taken from
    the few nearest points, their texture noise would shift the whole mesh
    (~10-15 um between runs measured on 2026-10-29)."""
    pts = [(x, y, matrix[j][i]) for j, y in enumerate(ys)
           for i, x in enumerate(xs)
           if matrix[j][i] == matrix[j][i]
           and (x - ref[0]) ** 2 + (y - ref[1]) ** 2 <= radius ** 2]
    for order, need in ((2, 15), (1, 6)):
        if len(pts) >= need:
            try:
                return poly_eval(poly_fit(pts, order), order, ref[0], ref[1])
            except ValueError:
                pass
    return None


def fit_correction(pts, max_order=3):
    """Smooth correction surface through pts [(x, y, nozzle - LiDAR)].

    For each order up to max_order (with at least 2.5 points per
    coefficient) the leave-one-out residuals: every point predicted by the
    fit without it, i.e. how wrong the corrected mesh is where nothing was
    touched. The order with the lowest LOO rms wins (a higher one only if
    it is 10% better). Returns a dict with order, coef, loo (rms per
    order), residuals (LOO, at the chosen order)."""
    out = {"loo": {}, "fit_rms": {}}
    best = None
    for order in range(max_order + 1):
        nterm = (order + 1) * (order + 2) // 2
        if len(pts) < 2.5 * nterm:
            break
        try:
            coef = poly_fit(pts, order)
            loo = []
            for k in range(len(pts)):
                c = poly_fit(pts[:k] + pts[k + 1:], order)
                loo.append(pts[k][2] - poly_eval(c, order, pts[k][0],
                                                 pts[k][1]))
        except ValueError:
            continue
        rms = math.sqrt(sum(v * v for v in loo) / len(loo))
        fit = [p[2] - poly_eval(coef, order, p[0], p[1]) for p in pts]
        out["loo"][order] = round(rms, 5)
        out["fit_rms"][order] = round(math.sqrt(
            sum(v * v for v in fit) / len(fit)), 5)
        if best is None or rms < 0.9 * best[0]:
            best = (rms, order, coef, loo)
    if best is None:
        raise ValueError("not enough points for a correction")
    out.update({"order": best[1], "coef": best[2], "loo_rms": best[0],
                "residuals": [round(v, 5) for v in best[3]]})
    return out


def drift_fit(refs):
    """refs [(time, z)] of repeated touches on one spot: (z0, slope per
    second) of a straight line, to take a slow drift (bed or hotend
    settling) out of the touches between them."""
    if len(refs) < 2:
        return (refs[0][1] if refs else 0.0), 0.0
    k, c = linfit([t for t, z in refs], [z for t, z in refs])
    return c, k


def mesh_stats(pts):
    """pts [(x, y, a - b)] on a common grid: offset, plane and what is left
    (MESH_COMPARE, the benchmark)."""
    d = [p[2] for p in pts]
    mu = sum(d) / len(d)
    d0 = [v - mu for v in d]
    coef = poly_fit(pts, 1)
    d1 = [p[2] - poly_eval(coef, 1, p[0], p[1]) for p in pts]

    def rms(v):
        return math.sqrt(sum(a * a for a in v) / len(v))
    worst = sorted(range(len(pts)), key=lambda i: -abs(d0[i]))[:3]
    return {"n": len(pts), "offset": round(mu, 4),
            # order 1 terms are 1, v, u, per 150mm (_poly_row) -> per 100mm
            "plane_x": round(coef[2] / 1.5, 4),
            "plane_y": round(coef[1] / 1.5, 4),
            "rms": round(rms(d0), 4), "max": round(max(map(abs, d0)), 4),
            "rms_plane": round(rms(d1), 4),
            "max_plane": round(max(map(abs, d1)), 4),
            "worst": [[pts[i][0], pts[i][1], round(d0[i], 4)]
                      for i in worst]}


# fine meshes keep a strip as groups of GROUP bins (0.5mm of profile)
GROUP = 10
NGROUPS = NBINS // GROUP


def group_row(row, spike=0.1, reach=4):
    """A row of binned distances as NGROUPS medians (NaN if less than half
    of a group was seen). A group further than `spike` mm from the median
    of the `reach` groups on each side is dropped, and so is one with fewer
    than 3 seen groups among them: the line throws a few spurious readings
    (0.4 % of a fine scan on 2026-10-29, -1 to -4.5 mm, mostly at the
    line's +X end and at the front of the bed). spike=None skips only the
    spike comparison (the plate check: a bump is what it looks for)."""
    _tick()
    out = []
    for g in range(NGROUPS):
        v = [d for d in row[g * GROUP:(g + 1) * GROUP] if d == d]
        out.append(median(v) if 2 * len(v) >= GROUP else NAN)
    clean = []
    for g, d in enumerate(out):
        nb = [e for e in out[max(0, g - reach):g] + out[g + 1:g + 1 + reach]
              if e == e]
        # a lone reading among no-data can't be judged and is the usual
        # spurious one (the line's +X end at the front-right: -1..-4 mm
        # readings between empty groups on 2026-10-29), so it goes too
        clean.append(NAN if d != d or len(nb) < 3 or
                     (spike is not None and abs(d - median(nb)) > spike)
                     else d)
    return clean


def mesh_fine(strips, xs, ys, x_dir=-1.0, half_x=3.0, half_y=2.0,
              twist=None, cell=0.5, touches=None, max_order=3):
    """Dense bed mesh (LIDAR_BED_MESH MODE=fine) from strips that use the
    whole width of the laser line.

    strips: [(laser x, row ys, rows of NGROUPS distances)]. The profile has
    its own tilt (the LiDAR's mounting, the same in every strip): the
    median over all rows of each group against the line centre, minus what
    the bed's own slope across X adds to that. Every strip also gets the
    twist correction at its X. The corrected heights go into a map of
    `cell` mm columns x the scanned rows; each mesh point (xs[i], ys[j]) is
    the median of the map within +-half_x / +-half_y. Returns (result,
    height map).

    touches [(x, y, nozzle z, time, is_ref)] (MODE=ultimate): nozzle
    touches with the load cells. The repeated touches on one spot (is_ref)
    give a straight-line drift in time that comes off all of them; then
    nozzle - LiDAR at the touched spots becomes a smooth correction surface
    (fit_correction) added to the mesh: the mesh then follows the nozzle,
    not the LiDAR. The map keeps the LiDAR heights, with the correction
    alongside."""
    res = {"ok": False, "xs": list(xs), "ys": list(ys)}
    gx = [BIN_MIN + (g + 0.5) * GROUP * BIN for g in range(NGROUPS)]
    use = [g for g in range(NGROUPS) if abs(gx[g]) <= 14.0]
    mid = [g for g in range(NGROUPS) if abs(gx[g]) <= 1.0]
    hs = []      # per strip: rows of heights (-distance) and centre values
    for x, sy, rows in strips:
        _tick()
        rr = [[-d for d in r] for r in rows]
        hs.append((rr, [median([r[g] for g in mid]) for r in rr]))
    # profile tilt against the line centre
    rel = [[] for g in range(NGROUPS)]
    for rr, cen in hs:
        for r, c in zip(rr, cen):
            _tick()
            if c == c:
                for g in use:
                    if r[g] == r[g]:
                        rel[g].append(r[g] - c)
    tilt = [median(v) for v in rel]
    # the bed's slope across X shows up in it too: take it out
    sx = [x for x, sy, rows in strips]
    sc = [median(cen) - twist_at(twist, x)
          for x, (rr, cen) in zip(sx, hs)]
    slope = linfit(sx, sc)[0] if len(sx) > 1 else 0.0
    tilt = [t - slope * x_dir * gx[g] for g, t in enumerate(tilt)]
    # height map: cell columns (cell c from x0 + c * cell) x row ys (all
    # strips scan the same ys)
    wx = [x + x_dir * gx[g] for x in sx for g in use]
    x0 = math.floor(min(wx) / cell) * cell
    ncell = int(math.floor((max(wx) - x0) / cell)) + 1
    ykeys = sorted(set(round(y, 3) for x, sy, rows in strips for y in sy))
    yi = dict((y, i) for i, y in enumerate(ykeys))
    acc = [[[0.0, 0] for c in range(ncell)] for y in ykeys]
    edges = []   # per strip: (first, last) cell
    for (x, sy, rows), (rr, cen) in zip(strips, hs):
        tw = twist_at(twist, x)
        cells = [int(math.floor((x + x_dir * gx[g] - x0) / cell))
                 for g in use]
        edges.append((min(cells), max(cells)))
        for y, r in zip(sy, rr):
            _tick()
            row = acc[yi[round(y, 3)]]
            ytw = ytwist_at(twist, y)
            for g, c in zip(use, cells):
                if r[g] == r[g]:
                    a = row[c]
                    a[0] += r[g] - tilt[g] - tw - ytw
                    a[1] += 1
    hmap = [[a[0] / a[1] if a[1] else NAN for a in row] for row in acc]
    # seams: where two strips meet, the step between their last cells
    # (per +-2 rows), a check of the tilt and twist corrections: median step
    # and a robust spread (1.4826 x the median deviation, = the rms for
    # clean data), so a stray reading at a line's end can't dominate it
    seams = []
    order = sorted(range(len(sx)), key=lambda i: sx[i])
    for i, j in zip(order, order[1:]):
        ca, cb = sorted((edges[i][0], edges[i][1], edges[j][0],
                         edges[j][1]))[1:3]
        d = []
        for k in range(2, len(hmap) - 2, 5):
            va = median([hmap[m][ca] for m in range(k - 2, k + 3)])
            vb = median([hmap[m][cb] for m in range(k - 2, k + 3)])
            if va == va and vb == vb:
                d.append(va - vb)
        if d:
            m = median(d)
            seams.append([round(x0 + (ca + cb + 1) * cell / 2, 2),
                          round(m * 1000.0),
                          round(1.4826 * median([abs(v - m) for v in d])
                                * 1000.0)])
    # mesh points
    cols, filled = [], 0
    for x in xs:
        # cells whose centre is within half_x
        c0 = max(0, int(math.ceil((x - half_x - x0) / cell - 0.5 - 1e-6)))
        c1 = min(ncell - 1,
                 int(math.floor((x + half_x - x0) / cell - 0.5 + 1e-6)))
        col = []
        for y in ys:
            _tick()
            v = [hmap[yi[k]][c] for k in ykeys if abs(k - y) <= half_y + 1e-6
                 for c in range(c0, c1 + 1)]
            col.append(median(v))
        n = _fill_column(col)
        if n is None:
            res["reason"] = "nothing seen along X%.1f" % (x,)
            return res, None
        filled += n
        cols.append(col)
    corr = None
    if touches:
        def at(x, y, hw=1.5):
            c0 = max(0, int(math.ceil((x - hw - x0) / cell - 0.5 - 1e-6)))
            c1 = min(ncell - 1,
                     int(math.floor((x + hw - x0) / cell - 0.5 + 1e-6)))
            return median([hmap[yi[k]][c] for k in ykeys
                           if abs(k - y) <= hw + 1e-6
                           for c in range(c0, c1 + 1)])
        refs = [(t[3], t[2]) for t in touches if t[4]]
        z0, k = drift_fit(refs)
        t0 = refs[0][0] if refs else 0.0
        pts = []
        for x, y, z, t, is_ref in touches:
            h = at(x, y)
            if not is_ref and h == h:
                pts.append((x, y, z - k * (t - t0) - h))
        try:
            corr = fit_correction(pts, max_order)
        except ValueError as e:
            res["reason"] = "touch correction: %s" % (e,)
            return res, None
        for i, x in enumerate(xs):
            cols[i] = [v + poly_eval(corr["coef"], corr["order"], x, y)
                       for v, y in zip(cols[i], ys)]
        corr.update({"drift_per_min": round(k * 60.0, 5),
                     "touches": [[p[0], p[1], round(p[2], 5), r]
                                 for p, r in zip(pts, corr["residuals"])],
                     "refs": [[round(t - t0, 1), round(z, 5)]
                              for t, z in refs],
                     "poly": "sum coef * u^i * v^(d-i), d = 0..order,"
                             " i = 0..d, u = (x-150)/150, v = (y-150)/150"})
        res["correction"] = corr
    k = linfit(gx[use[0]:use[-1] + 1], tilt[use[0]:use[-1] + 1])[0]
    res.update({"filled": filled, "tilt": round(k, 5),
                "bed_slope": round(slope, 6), "seams": seams,
                "twist": [round(twist_at(twist, x), 4) for x in sx]})
    _mesh_result(res, cols, xs, ys)
    m = median([v for row in hmap for v in row])
    out = {"x0": x0 + cell / 2, "dx": cell, "ys": ykeys, "unit": "um",
           "strips": sx, "tilt_um": [round(t * 1000.0) if t == t else None
                                     for t in tilt],
           "h": [[int(round((v - m) * 1000.0)) if v == v else None
                  for v in row] for row in hmap]}
    if corr is not None:
        # nozzle-referenced height = h + correction (um), the first-layer
        # check can use either
        out["correction"] = dict((k, corr[k]) for k in (
            "order", "coef", "poly", "loo_rms", "touches", "drift_per_min"))
    return res, out


# --- first-layer check: bare plate before the print, the first layer after
# it, the same strips and rows both times (FIRST_LAYER_SCAN)
def fl_plan(objects, margin, lo, hi, step, row_s=0.25, strip_s=2.5,
            max_time=120.0, width=28.0, spacing=26.0):
    """Strips and rows over the printed objects + margin.

    objects: [[(x, y), ...] polygon per object]; lo/hi: the laser's reach
    (x0, y0) / (x1, y1). Strips are `spacing` apart (the line covers
    `width`, +-14 mm used), rows `step` apart; the step grows (1, 1.5, 2,
    3 mm) until one scan fits max_time (s, at row_s per row + strip_s per
    strip). Returns dict(strips, y0, y1, step, est) or None (nothing in
    reach)."""
    xs = [p[0] for o in objects for p in o]
    ys = [p[1] for o in objects for p in o]
    if not xs:
        return None
    ax0, ax1 = max(min(xs) - margin, lo[0] - width / 2), \
        min(max(xs) + margin, hi[0] + width / 2)
    ay0, ay1 = max(min(ys) - margin, lo[1]), min(max(ys) + margin, hi[1])
    if ax1 <= ax0 or ay1 <= ay0:
        return None
    n = max(1, int(math.ceil((ax1 - ax0 - width) / spacing)) + 1)
    # strips centred on the area, inside the reach
    span = (n - 1) * spacing
    c = (ax0 + ax1) / 2.0
    strips = [min(max(c - span / 2.0 + i * spacing, lo[0]), hi[0])
              for i in range(n)]
    steps = [s for s in (1.0, 1.5, 2.0, 3.0) if s >= step] or [step]
    for s in steps:
        rows = int(math.ceil((ay1 - ay0) / s)) + 1
        est = n * (rows * row_s + strip_s)
        if est <= max_time:
            break
    y0, rows = _rows_in(ay0, rows, s, lo[1], hi[1])
    return {"strips": [round(x, 2) for x in strips], "y0": y0,
            "y1": round(y0 + (rows - 1) * s, 2), "step": s,
            "est": round(n * (rows * row_s + strip_s), 1)}


def _rows_in(y0, rows, s, lo, hi):
    """(first row, rows): rows every s from y0, the last one not past hi
    (rounded up it can overshoot by a step): moved back towards lo, else
    one row less."""
    y0 = round(y0, 2)
    if y0 + (rows - 1) * s > hi + 1e-6:
        y0 = round(max(lo, hi - (rows - 1) * s), 2)
        while rows > 1 and round(y0 + (rows - 1) * s, 2) > hi + 1e-6:
            rows -= 1
    return y0, rows


def print_area(pmin, pmax):
    """START_PRINT's PRINT_MIN / PRINT_MAX ("x,y", Orca's
    first_layer_print_min / _max: the whole first layer incl. brim and
    skirt, which the exclude_object outlines leave out) -> (x0, y0, x1, y1),
    or None when missing or not a box."""
    try:
        a = [float(v) for v in (pmin or "").split(",")]
        b = [float(v) for v in (pmax or "").split(",")]
    except ValueError:
        return None
    if len(a) != 2 or len(b) != 2 or not all(
            math.isfinite(v) for v in a + b) or a[0] > b[0] or a[1] > b[1]:
        return None
    return (a[0], a[1], b[0], b[1])


def fl_prime_plan(objects, tip, purge, height, flow, fits, margin=8.0,
                  flick=10.0, min_len=10.0, edge=5.0, area=None):
    """Where to prime before layer 2 of the first-layer check: a purge line
    like KAMP's start purge (1 mm of line per mm of filament, at its height
    and speed: flow / 5 mm/s), `margin` mm in front of the objects, else
    left of, right of or behind them; the first side whose line and string
    flick fits(segments) accepts. area (x0, y0, x1, y1): the slicer's first
    layer (brim, skirt), kept clear too. None: no objects, nothing to purge
    or no side fits."""
    pts = [p for o in objects or [] for p in o["polygon"]]
    if not pts or tip + purge <= 0:
        return None
    if area:
        pts = pts + [(area[0], area[1]), (area[2], area[3])]
    x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
    cx, cy, h = (x0 + x1) / 2.0, (y0 + y1) / 2.0, max(purge, min_len) / 2.0
    sides = [("front", (cx - h, y0 - margin, cx + h, y0 - margin), (1, 0)),
             ("left", (x0 - margin, cy - h, x0 - margin, cy + h), (0, 1)),
             ("right", (x1 + margin, cy - h, x1 + margin, cy + h), (0, 1)),
             ("back", (cx - h, y1 + margin, cx + h, y1 + margin), (1, 0))]
    for side, (a, b, c, d), (dx, dy) in sides:
        if min(a, b, c, d) < edge:
            continue
        line = tuple(round(v, 3) for v in (a, b, c, d))
        fl = (line[2], line[3], round(c + flick * dx, 3),
              round(d + flick * dy, 3))
        if fits([line, fl]):
            return {"side": side, "x0": line[0], "y0": line[1],
                    "x1": line[2], "y1": line[3], "fx": fl[2], "fy": fl[3],
                    "tip": tip, "purge": purge, "z": height,
                    "feed": flow / 5.0 * 60.0}
    return None


def _in_poly(x, y, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and \
                x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _poly_dist(x, y, poly):
    """Distance from (x, y) to the polygon's outline."""
    best = 1e9
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i - 1], poly[i]
        dx, dy = x2 - x1, y2 - y1
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((x - x1) * dx
                                                  + (y - y1) * dy) / L))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return best


FL_PRINTED = 0.3                 # a cell counts as printed above this x h
FL_PRINTED_MIN = 0.15            # ... and above this x h, whatever the bias
FL_NOISE_K = 3.0                 # ... and above this x the bare plate's rms
FL_MIN_CELLS = 100               # fewer cells in an object: no verdict
FL_WARN_COVER, FL_WARN_MED = 0.8, 0.7        # borderline below either
# raised: plastic far above the layer in an object's outline (a blob, a
# curled corner, plastic dragged by the nozzle). Creality's own check (the
# 1.3.5.19 middleware) pauses at >= 60 points of a scan row >= 0.4mm off the
# bare plate; on our clean 0.2mm prints the map tops out at 0.34-0.40mm,
# single cells. Report only.
FL_RAISED_MIN, FL_RAISED_K = 0.4, 2.0         # above max(these, K x h)
FL_RAISED_CELLS = 8                           # ... in at least 8 cells


def _fl_noplastic(o):
    """No plastic at all in the object's outline: fewer than
    max(10, min(2 % of its scanned cells, half its scan rows)) cells above
    the threshold. Holes, recesses and thin walls leave the outline mostly
    empty without being failed; a single wall puts at least one cell in
    every row it crosses (its plastic grows with the perimeter, the 2 %
    with the area)."""
    return o["any_in"] < max(10, min(0.02 * o["cells_all"],
                                     0.5 * o["rows_in"]))


def fl_verdict(obj, h0, bias, clean):
    """One object's first-layer verdict: "failed" (no plastic in the whole
    outline), "borderline" (coverage < 0.8 or median < 0.7 h: a report),
    "ok", or None (the measurement is not clean, or the outline has < 100
    scanned cells). obj: the per-object result (cells_all, any_in, coverage,
    median); the median is the raw LiDAR reading, so the plate's bias
    (LiDAR minus truth) comes off here."""
    if not clean or obj["cells_all"] < FL_MIN_CELLS:
        return None
    if _fl_noplastic(obj):
        return "failed"
    med = obj["median"]
    if obj["coverage"] < FL_WARN_COVER or (
            med is not None and med - bias < FL_WARN_MED * h0):
        return "borderline"
    return "ok"


def _fl_stuck(objs, bare_rms):
    """Nothing stuck: the bare-plate fit is good and there are measurable
    objects (>= 100 scanned cells), every one of them without plastic."""
    big = [o for o in objs if o["cells_all"] >= FL_MIN_CELLS]
    return bare_rms <= 0.03 and bool(big) and all(
        _fl_noplastic(o) for o in big)


def _fl_set_stuck(objs):
    for o in objs:
        if o["cells_all"] >= FL_MIN_CELLS:
            o["verdict"] = "failed"


def _fl_objects(plan, where, tc, lp, ramp, h0, bias, erode, bare_rms):
    """Per object: cells inside it (>= erode mm from the outline, thickness
    known), those printed (above max(0.3 h0 + bias, min(3 x bare_rms, 0.5 h0 +
    bias), 0.15 h0): the floors keep plate noise from counting when the bias
    pulls the first term to zero, the cap keeps a noisy plate from lifting
    it above a good thin layer), coverage and the median of the printed ones (None
    without any); cells_all / any_in the same without the erode margin (the
    outline may hold holes), rows_in the scan rows holding such a cell;
    raised / raised_max the cells of the whole outline above
    max(FL_RAISED_MIN, FL_RAISED_K x h0) + bias and the highest of them
    (bias off; None without any). One pass over the cells. `ramp` x the
    position along the line comes off (callers that already took it off
    pass 0)."""
    n = len(plan["objects"])
    cin, call, many = [0] * n, [0] * n, [0] * n
    hin, hmax = [0] * n, [None] * n
    thr_hi = max(FL_RAISED_MIN, FL_RAISED_K * h0) + bias
    vals = [[] for i in range(n)]
    # (3 x rms is capped at half the layer: a noisy plate must not lift
    # the threshold above what a good thin layer reads)
    thr = max(FL_PRINTED * h0 + bias,
              min(FL_NOISE_K * bare_rms, 0.5 * h0 + bias),
              FL_PRINTED_MIN * h0)
    rows = [0] * n
    for wrow, trow, lrow in zip(where, tc, lp):
        _tick()
        seen = set()
        for (k, d), v, q in zip(wrow, trow, lrow):
            if k >= 0 and v == v:
                if ramp:
                    v -= ramp * q
                call[k] += 1
                seen.add(k)
                if v > thr:
                    many[k] += 1
                    if v > thr_hi:
                        hin[k] += 1
                        if hmax[k] is None or v > hmax[k]:
                            hmax[k] = v
                if d >= erode:
                    cin[k] += 1
                    if v > thr:
                        vals[k].append(v)
        for k in seen:
            rows[k] += 1
    objs = []
    for i, o in enumerate(plan["objects"]):
        w = vals[i]
        objs.append({"name": o.get("name", str(i)), "cells": len(w),
                     "cells_in": cin[i], "printed_in": len(w),
                     "cells_all": call[i], "any_in": many[i],
                     "rows_in": rows[i],
                     "coverage": round(len(w) / float(cin[i]), 4)
                     if cin[i] else 0.0,
                     "median": round(median(w), 4) if w else None,
                     "raised": hin[i],
                     "raised_max": round(hmax[i] - bias, 3)
                     if hmax[i] is not None else None,
                     "verdict": None})
    return objs


def fl_raised(objs):
    """Names of the objects with a raised area (>= FL_RAISED_CELLS cells far
    above the layer, see _fl_objects)."""
    return [o["name"] for o in objs
            if (o.get("raised") or 0) >= FL_RAISED_CELLS]


def fl_analyze(plan, before, after, cell=0.5, erode=2.0, bare_gap=3.0,
               coarse=10.0):
    """Thickness of the first layer from the two scans.

    plan: strips, ys, x_dir, z_before / z_after (toolhead Z of each scan:
    commanded + gcode offset, bed mesh off), height (sliced first layer),
    objects [{name, polygon}]. before/after: {strip x: rows of NGROUPS
    distances (mm)}, the same rows. Surface height = z - distance, so the
    thickness per cell = (z_a - d_a) - (z_b - d_b). The plate itself moves
    a little between the scans (glass settling, minutes apart): a plane
    through the bare-plate cells (further than bare_gap from every object)
    comes off. Printed cells: inside an object, at least `erode` mm from
    its outline (the laser sheet blends ~1.8 mm along Y at edges) and
    clearly above the plate (> 40 % of the height).

    Per object (res["objects"]): cells_in, printed_in (above 0.3 h + the
    plan's bias, what the LiDAR reads minus the truth in mm; not below
    min(3 x the bare plate's rms, 0.5 h + bias) or 0.15 h), coverage, median (None when nothing
    printed), cells_all / any_in / rows_in (the same over the whole outline,
    which may hold holes; rows_in = scan rows holding such a cell) and
    verdict (fl_verdict; res["clean"]; "failed" = no plastic in the outline:
    any_in < max(10, min(2 % of cells_all, 0.5 x rows_in))). When the result is
    not clean only for lack of printed cells, with a good bare-plate fit and
    every measurable object without any plastic, nothing stuck:
    res["nothing_stuck"], those verdicts "failed" (res["ok"] is False below
    50 cells). res["raised"]: the objects with plastic far above the layer
    (fl_raised; also when not ok), a report. Returns (result, map)."""
    h0 = plan["height"]
    bias = plan.get("bias") or 0.0
    res = {"ok": False, "height": h0}
    gx = [BIN_MIN + (g + 0.5) * GROUP * BIN for g in range(NGROUPS)]
    use = [g for g in range(NGROUPS) if abs(gx[g]) <= 14.0]
    x_dir = plan.get("x_dir", -1.0)
    ys = plan["ys"]
    dz = plan["z_after"] - plan["z_before"]
    wx = [x + x_dir * gx[g] for x in plan["strips"] for g in use]
    x0 = math.floor(min(wx) / cell) * cell
    ncell = int(math.floor((max(wx) - x0) / cell)) + 1
    acc = [[[0.0, 0, 0.0] for c in range(ncell)] for y in ys]
    for x in plan["strips"]:
        rb, ra = before.get(x), after.get(x)
        if rb is None or ra is None:
            continue
        cells = [int(math.floor((x + x_dir * gx[g] - x0) / cell))
                 for g in use]
        for j, (b, a) in enumerate(zip(rb, ra)):
            _tick()
            row = acc[j]
            for g, c in zip(use, cells):
                if b[g] == b[g] and a[g] == a[g]:
                    row[c][0] += dz - (a[g] - b[g])
                    row[c][1] += 1
                    row[c][2] += gx[g]
    t = [[a[0] / a[1] if a[1] else NAN for a in row] for row in acc]
    # position along the laser line (mm) each cell was seen at
    lp = [[a[2] / a[1] if a[1] else 0.0 for a in row] for row in acc]
    cx = [x0 + (c + 0.5) * cell for c in range(ncell)]
    polys = [o["polygon"] for o in plan["objects"]]
    # where each cell is: (object index or -1, distance to that outline);
    # bare = outside every object by more than bare_gap
    # (only cells near an outline's box get the exact distance: further
    # than `far` the box distance is enough, a full plate of round parts
    # took ~15 s without this)
    far = max(bare_gap, erode) + 1.0
    boxes = [(min(q[0] for q in p), min(q[1] for q in p),
              max(q[0] for q in p), max(q[1] for q in p)) for p in polys]
    where = []
    for y in ys:
        _tick()
        near_y = [(i, p, b) for i, (p, b) in enumerate(zip(polys, boxes))
                  if b[1] - far <= y <= b[3] + far]
        wrow = []
        for x in cx:
            k, d = -1, 1e9
            for i, p, b in near_y:
                if x < b[0] - far or x > b[2] + far:
                    continue
                di = _poly_dist(x, y, p)
                if _in_poly(x, y, p):
                    k, d = i, di
                    break
                d = min(d, di)
            wrow.append((k, d))
        where.append(wrow)
    bare = [(x, y, t[j][c]) for j, y in enumerate(ys)
            for c, x in enumerate(cx)
            if t[j][c] == t[j][c] and where[j][c][0] < 0
            and where[j][c][1] > bare_gap]
    if len(bare) < 30:
        res["reason"] = "too little bare plate around the print (%d cells)"\
            % (len(bare),)
        return res, None
    # robust plane: twice, dropping what is far off (strings, blobs)
    pl = plane_fit(bare)
    for it in range(2):
        if pl is None:
            break
        r = [p[2] - (pl[0] + pl[1] * p[0] + pl[2] * p[1]) for p in bare]
        mad = median([abs(v) for v in r]) or 1e-3
        bare = [p for p, v in zip(bare, r) if abs(v) <= 4.0 * mad + 0.005]
        pl = plane_fit(bare)
    if pl is None:
        res["reason"] = "the bare plate around the print is a single line" \
            " of cells (no plane to take off)"
        return res, None
    # The plate's change between the scans can be curved: a bowl of ~30 um
    # across X and Y, the middle lower, on every 9-pad test print
    # (2026-11-01/02; the bare plate between the pads showed it as well as
    # the pads, a contact probe found the pads even). With bare plate inside
    # the objects' area in all four quarters, a quadratic surface comes off
    # instead of the plane; a single big part keeps the plane (nothing to
    # fit it on in its middle).
    drift = lambda x, y: pl[0] + pl[1] * x + pl[2] * y
    quad, bowl = None, 0.0
    # bare plate inside an outline too (gaps between the islands of one
    # object): cells far below the layer, no printed cell within ~3 mm
    tp = [[v - drift(x, y) if v == v else NAN for x, v in zip(cx, row)]
          for y, row in zip(ys, t)]
    hi = [[v == v and v > 0.4 * h0 for v in row] for row in tp]
    reach = int(round(3.0 / cell))
    near = []
    for j in range(len(ys)):
        _tick()
        rows = [hi[k] for k in range(max(0, j - 1), min(len(ys), j + 2))]
        acc = [0] * (ncell + 1)
        for c in range(ncell):
            acc[c + 1] = acc[c] + any(r[c] for r in rows)
        near.append([acc[min(ncell, c + reach + 1)] - acc[max(0, c - reach)]
                     > 0 for c in range(ncell)])
    gaps = [(x, ys[j], t[j][c]) for j in range(len(ys))
            for c, x in enumerate(cx)
            if where[j][c][0] >= 0 and tp[j][c] == tp[j][c]
            and tp[j][c] < 0.25 * h0 and not near[j][c]]
    if gaps:
        bare = bare + gaps
    allp = [q for pg in polys for q in pg]
    bx0, bx1 = min(q[0] for q in allp), max(q[0] for q in allp)
    by0, by1 = min(q[1] for q in allp), max(q[1] for q in allp)
    mx, my = (bx0 + bx1) / 2.0, (by0 + by1) / 2.0
    quarters = [0, 0, 0, 0]
    for p in bare:
        if bx0 <= p[0] <= bx1 and by0 <= p[1] <= by1:
            quarters[(p[0] >= mx) + 2 * (p[1] >= my)] += 1
    if min(quarters) >= 100:
        quad = quad_fit(bare)
        for it in range(2):
            r = [p[2] - quad_eval(quad, p[0], p[1]) for p in bare]
            mad = median([abs(v) for v in r]) or 1e-3
            bare = [p for p, v in zip(bare, r)
                    if abs(v) <= 4.0 * mad + 0.005]
            quad = quad_fit(bare)
        drift = lambda x, y: quad_eval(quad, x, y)
        # how far the curve is from a plane over the area
        grid = [(bx0 + (bx1 - bx0) * i / 4.0, by0 + (by1 - by0) * j / 4.0)
                for i in range(5) for j in range(5)]
        lin = plane_fit([(x, y, drift(x, y)) for x, y in grid])
        dev = [drift(x, y) - (lin[0] + lin[1] * x + lin[2] * y)
               for x, y in grid]
        bowl = max(dev) - min(dev)
    r = [p[2] - drift(p[0], p[1]) for p in bare]
    bare_rms = math.sqrt(sum(v * v for v in r) / len(r))
    tc = [[v - drift(x, y) if v == v else NAN
           for x, v in zip(cx, row)] for y, row in zip(ys, t)]
    # printed cells, then their neighbours along X and Y must be printed too
    pr = [[where[j][c][0] >= 0 and where[j][c][1] >= erode
           and tc[j][c] == tc[j][c] and tc[j][c] > 0.4 * h0
           for c in range(ncell)] for j in range(len(ys))]
    printed = []
    for j in range(1, len(ys) - 1):
        _tick()
        for c in range(1, ncell - 1):
            if pr[j][c] and pr[j - 1][c] and pr[j + 1][c] and \
                    pr[j][c - 1] and pr[j][c + 1]:
                printed.append((cx[c], ys[j], tc[j][c], where[j][c][0],
                                lp[j][c]))
    if len(printed) < 50:
        res["reason"] = "too few solid first-layer cells (%d): narrow" \
            " lines can't be measured" % (len(printed),)
        objs = _fl_objects(plan, where, tc, lp, plan.get("line_ramp") or 0.0,
                           h0, bias, erode, bare_rms)
        stuck = _fl_stuck(objs, bare_rms)
        if stuck:
            _fl_set_stuck(objs)
        res.update({"objects": objs, "clean": False, "nothing_stuck": stuck,
                    "raised": fl_raised(objs)})
        return res, None
    # The line reads plastic with a slope along the line that it doesn't
    # have on PEI (PLA: -0.9 um/mm against PEI, measured on 2026-10-29 by
    # overlapping strips; ~30 um across a strip, bands every strip). The
    # strips sit at different X, so it can be fitted together with the
    # layer's own tilt and taken off; over less than ~1.5 strips the two
    # can't be told apart and the plan's value (the filament's last fit)
    # is used instead.
    ramp, fitted = plan.get("line_ramp") or 0.0, False
    if max(p[0] for p in printed) - min(p[0] for p in printed) > 40.0:
        rows4 = [(1.0, p[0] - 150.0, p[1] - 150.0, p[4]) for p in printed]
        ata = [[sum(r[i] * r[k] for r in rows4) for k in range(4)]
               for i in range(4)]
        atb = [sum(r[i] * p[2] for r, p in zip(rows4, printed))
               for i in range(4)]
        try:
            ramp, fitted = solve(ata, atb)[3], True
        except ValueError:
            pass
    if ramp:
        printed = [(p[0], p[1], p[2] - ramp * p[4], p[3], p[4])
                   for p in printed]
        tc = [[v - ramp * lp[j][c] if v == v else NAN
               for c, v in enumerate(row)] for j, row in enumerate(tc)]
    v = sorted(p[2] for p in printed)

    def pct(q):
        return v[min(len(v) - 1, int(q * len(v)))]
    med = median(v)
    objs = _fl_objects(plan, where, tc, lp, 0.0, h0, bias, erode, bare_rms)
    spread = pct(0.95) - pct(0.05) <= 0.15
    clean = len(printed) >= FL_MIN_CELLS and spread and bare_rms <= 0.03
    stuck = False
    if clean:
        for o in objs:
            o["verdict"] = fl_verdict(o, h0, bias, clean)
    elif len(printed) < FL_MIN_CELLS and spread:
        # only the cell count keeps it from being clean
        stuck = _fl_stuck(objs, bare_rms)
        if stuck:
            _fl_set_stuck(objs)
    # the layer's tilt needs cells in 2+ rows and columns (a narrow part
    # can sit in one scan row: no Y tilt to fit, None)
    tilt = None
    if len(set(p[0] for p in printed)) >= 2 and \
            len(set(p[1] for p in printed)) >= 2:
        tilt = plane_fit([(p[0], p[1], p[2]) for p in printed])
    # coarse residual map (thickness - median) for the learned mesh
    # correction: thicker = nozzle too high there
    cm = {}
    for x, y, d, k, q in printed:
        key = (int(math.floor(x / coarse)), int(math.floor(y / coarse)))
        cm.setdefault(key, []).append(d - med)
    coarse_map = [[(k[0] + 0.5) * coarse, (k[1] + 0.5) * coarse,
                   round(median(w), 4), len(w)]
                  for k, w in sorted(cm.items()) if len(w) >= 20]
    res.update({
        "ok": True, "median": round(med, 4), "p05": round(pct(0.05), 4),
        "p95": round(pct(0.95), 4), "error": round(med - h0, 4),
        "cells": len(printed), "area_mm2": round(len(printed) * cell
                                                 * plan.get("step", 2.0), 1),
        "objects": objs, "clean": clean, "nothing_stuck": stuck,
        "raised": fl_raised(objs),
        "tilt_um_per_100mm": [round(tilt[1] * 1e5, 1),
                              round(tilt[2] * 1e5, 1)] if tilt else None,
        # slope along the laser line taken off (um/mm), fitted or not
        "line_ramp": round(ramp * 1000.0, 2), "line_ramp_fitted": fitted,
        # plate drift between the scans: at the middle of the area (mm) and
        # its slope (um/100mm in X, Y)
        "drift": {"plane": [round(pl[0] + pl[1] * (cx[0] + cx[-1]) / 2
                                  + pl[2] * (ys[0] + ys[-1]) / 2, 4),
                            round(pl[1] * 1e5, 2), round(pl[2] * 1e5, 2)],
                  "bare_cells": len(bare), "bare_rms": round(bare_rms, 4),
                  # quadratic: the curved part taken off as well (mm)
                  "surface": "quadratic" if quad else "plane",
                  "bowl": round(bowl, 4)},
        "coarse": coarse_map})
    out = {"x0": cx[0], "dx": cell, "ys": ys, "unit": "um",
           "t": [[int(round(d * 1000.0)) if d == d else None for d in row]
                 for row in tc]}
    return res, out


# --- XY skew from a printed square, without calipers (SKEW_SCAN,
# SKEW_CALIBRATE). A square printed and scanned through the same skewed
# axes scans square. Turning the part ~90 degrees on the plate breaks that:
# any linear error of the measurement (gantry skew, the laser line's angle
# and scale) shifts the angle measured at the front-left corner by the same
# D in both scans, while the physical corner sitting there changes from A to
# its neighbour, 180 - A. So A = (alpha_0 - alpha_90 + 180) / 2.
def skew_plan(box, margin, lo, hi, step, width=28.0, spacing=26.0):
    """Strips and rows over the part's box (x0, y0, x1, y1) + margin."""
    ax0, ay0 = max(box[0] - margin, lo[0] - width / 2), max(box[1] - margin,
                                                         lo[1])
    ax1, ay1 = min(box[2] + margin, hi[0] + width / 2), min(box[3] + margin,
                                                         hi[1])
    if ax1 <= ax0 or ay1 <= ay0:
        return None
    n = max(1, int(math.ceil((ax1 - ax0 - width) / spacing)) + 1)
    c, span = (ax0 + ax1) / 2.0, (n - 1) * spacing
    strips = [round(min(max(c - span / 2.0 + i * spacing, lo[0]), hi[0]), 2)
              for i in range(n)]
    rows = int(math.ceil((ay1 - ay0) / step)) + 1
    y0, rows = _rows_in(ay0, rows, step, lo[1], hi[1])
    return {"strips": strips, "y0": y0,
            "y1": round(y0 + (rows - 1) * step, 2), "step": step,
            "est": round(n * (rows * 0.23 + 2.5), 1)}


def _levels(vals):
    """Plate and top height of a scan with one raised part: two clusters."""
    v = sorted(vals)
    if len(v) < 100:
        return None
    lo, hi = v[len(v) // 10], v[len(v) * 9 // 10]
    for i in range(10):
        thr = (lo + hi) / 2.0
        a = [x for x in v if x < thr]
        b = [x for x in v if x >= thr]
        if not a or not b:
            return None
        lo, hi = a[len(a) // 2], b[len(b) // 2]
    return lo, hi


def _crossings(pts, thr, max_gap, step=None, near=(0.3, 1.0), ramp=None):
    """pts [(t, h)] sorted by t: where h crosses thr (linear across gaps up
    to max_gap), as [(t, +1 rising / -1 falling)]. With `step`, a crossing
    counts only if the mean heights `near` (from, to) on both sides differ
    by 0.6 step the same way: texture on the plate doesn't. With `ramp`
    (mm), the crossing comes from a line through all points within +-ramp
    that lie on the slope (15-85 % of the step), when there are 3: an edge
    that drifts by less than a row along its length then moves smoothly
    instead of sticking to one pair of rows."""
    out = []
    for i, ((t0, h0), (t1, h1)) in enumerate(zip(pts, pts[1:])):
        if t1 - t0 > max_gap or (h0 - thr) * (h1 - thr) > 0 or h0 == h1:
            continue
        t = t0 + (thr - h0) / (h1 - h0) * (t1 - t0)
        s = 1 if h1 > h0 else -1
        if step is not None:
            a = [h for tt, h in pts[max(0, i - 80):i + 1]
                 if near[0] <= t - tt <= near[1]]
            b = [h for tt, h in pts[i + 1:i + 82]
                 if near[0] <= tt - t <= near[1]]
            if not a or not b or s * (sum(b) / len(b) - sum(a) / len(a)) \
                    < 0.6 * step:
                continue
            if ramp:
                lo, hi = thr - 0.35 * step, thr + 0.35 * step
                sl = [(tt, h) for tt, h in pts[max(0, i - 40):i + 42]
                      if abs(tt - t) <= ramp and lo < h < hi]
                if len(sl) >= 3 and sl[-1][0] - sl[0][0] >= 0.6:
                    k, c = linfit([q[0] for q in sl], [q[1] for q in sl])
                    if k * s > 0:
                        tf = (thr - c) / k
                        if abs(tf - t) <= ramp:
                            t = tf
        out.append((t, s))
    return out


def _robust_lsq(rows, vals, keep_sigma=3.5, rounds=4):
    """Least squares with outliers (> keep_sigma x 1.48 MAD) dropped.
    Returns (coef, residual rms, n used, covariance diagonal)."""
    if not rows:
        return None
    use = list(range(len(rows)))
    for r in range(rounds):
        n = len(rows[0])
        if len(use) <= n + 2:
            return None
        ata = [[sum(rows[k][i] * rows[k][j] for k in use) for j in range(n)]
               for i in range(n)]
        atb = [sum(rows[k][i] * vals[k] for k in use) for i in range(n)]
        try:
            coef = solve(ata, atb)
        except ValueError:
            return None
        res = [vals[k] - sum(c * x for c, x in zip(coef, rows[k]))
               for k in range(len(rows))]
        mad = median([abs(res[k]) for k in use]) * 1.4826
        new = [k for k in range(len(rows))
               if abs(res[k]) <= max(keep_sigma * mad, 1e-4)]
        if new == use:
            break
        use = new
    rms = math.sqrt(sum(res[k] ** 2 for k in use) / max(1, len(use) - n))
    # covariance diagonal: rms^2 * inv(A^T A), one column at a time
    cov = []
    for i in range(n):
        e = [1.0 if j == i else 0.0 for j in range(n)]
        cov.append(solve(ata, e)[i] * rms * rms)
    return coef, rms, len(use), cov


def _rm_line(ts, vs, n_max=150):
    """Repeated-median line v = a + b t (robust to ~50 % outliers)."""
    k = max(1, len(ts) // n_max)
    ts, vs = ts[::k], vs[::k]
    sl = []
    for i in range(len(ts)):
        s = [(vs[j] - vs[i]) / (ts[j] - ts[i]) for j in range(len(ts))
             if abs(ts[j] - ts[i]) > 1.0]
        if s:
            sl.append(median(s))
    if not sl:
        return None
    b = median(sl)
    return median([v - b * t for t, v in zip(ts, vs)]), b


def profile_tilt(strips, base=40):
    """The laser line's own tilt (mm of height per mm of profile x, the
    LiDAR's mounting: ~-0.04, 1.2mm across the line): per row the median
    slope over bin pairs `base` bins apart (pairs across a step are few),
    then the median over all rows."""
    sl = []
    for sx, ys, rows in strips:
        for r in rows:
            v = [(-r[b + base] + r[b]) / (base * BIN)
                 for b in range(0, NBINS - base, 4)
                 if r[b] == r[b] and r[b + base] == r[b + base]]
            if len(v) > 20:
                sl.append(median(v))
    return median(sl) if sl else 0.0


def _skew_diamond(ys_pts, corner, min_pts=20):
    """The part lying at ~45 degrees: all 4 sides are crossed along the
    laser line (sharp, every row), none along the rows. ys_pts: profile
    crossings {+1 rising (left boundary), -1 falling (right boundary)}.
    Returns the result or None if the part isn't lying diagonally."""
    sides = {}
    for s, (lo_key, hi_key) in ((1, ("fl", "bl")), (-1, ("fr", "br"))):
        pts = sorted(ys_pts[s], key=lambda p: p[1])
        if len(pts) < 4 * min_pts:
            return None
        h = len(pts) // 2
        a = _rm_line([p[1] for p in pts[:h]], [p[0] for p in pts[:h]])
        b = _rm_line([p[1] for p in pts[h:]], [p[0] for p in pts[h:]])
        if a is None or b is None or abs(a[1]) < 0.4 or abs(b[1]) < 0.4 \
                or a[1] * b[1] > 0:
            return None
        sides[lo_key], sides[hi_key] = a, b

    def meet(l1, l2):
        # x = a1 + b1 y = a2 + b2 y
        y = (l2[0] - l1[0]) / (l1[1] - l2[1])
        return (l1[0] + l1[1] * y, y)

    fits = {}
    for it in range(2):
        cs = {"left": meet(sides["fl"], sides["bl"]),
              "right": meet(sides["fr"], sides["br"]),
              "front": meet(sides["fl"], sides["fr"]),
              "back": meet(sides["bl"], sides["br"])}
        for key, s in (("fl", 1), ("bl", 1), ("fr", -1), ("br", -1)):
            ln = sides[key]
            p = [(x, y) for x, y in ys_pts[s]
                 if abs(x - (ln[0] + ln[1] * y)) <= 1.0
                 and all(math.hypot(x - cx, y - cy) > corner + 1.0
                         for cx, cy in cs.values())]
            f = _robust_lsq([[1.0, y] for x, y in p], [x for x, y in p])
            if f is None or f[2] < min_pts:
                return None
            fits[key] = f
            sides[key] = (f[0][0], f[0][1])
    deg = math.degrees

    def theta(key):
        b = fits[key][0][1]
        return deg(math.atan2(1.0, b)), deg(math.sqrt(max(fits[key][3][1],
                                                           0.0))) / (1 + b * b)
    t = dict((k, theta(k)) for k in fits)
    # interior angle at the front corner: from the front-right side to the
    # front-left one; opposite sides averaged
    tp = (t["fl"][0] + t["br"][0]) / 2.0
    tq = (t["fr"][0] + t["bl"][0]) / 2.0
    alpha = tp - tq
    sigma = 0.5 * math.sqrt(sum(v[1] ** 2 for v in t.values()))

    def dist(l1, l2):
        return abs(l1[0] - l2[0]) / math.sqrt(1.0 + ((l1[1] + l2[1]) / 2.0)
                                              ** 2)
    cs = {"left": meet(sides["fl"], sides["bl"]),
          "right": meet(sides["fr"], sides["br"]),
          "front": meet(sides["fl"], sides["fr"]),
          "back": meet(sides["bl"], sides["br"])}
    return {"ok": True, "mode": "diamond", "alpha": round(alpha, 5),
            "sigma": round(sigma, 5), "phi": round(tq, 4),
            "sides_deg": dict((k, round(v[0], 4)) for k, v in t.items()),
            "parallel_deg": [round(t["fl"][0] - t["br"][0], 4),
                             round(t["fr"][0] - t["bl"][0], 4)],
            "size": [round(dist(sides["fr"], sides["bl"]), 3),
                     round(dist(sides["fl"], sides["br"]), 3)],
            "corners": dict((k, [round(v[0], 3), round(v[1], 3)])
                            for k, v in cs.items()),
            "points": dict((k, f[2]) for k, f in fits.items()),
            "rms": dict((k, round(f[1], 4)) for k, f in fits.items()),
            "in_strip_slope_deg": 0.0}


def skew_measure(strips, x_dir=-1.0, corner=3.0, max_gap=3.0, band=2.5):
    """Edges of one raised rectangle in a dwell scan -> its corner angles.

    strips: [(laser x, ys, rows of NBINS distances)], all at one nozzle Z
    (heights = -distance). Sides along Y come from the crossings along the
    profile (sharp, 0.05mm bins); sides along X from the crossings along
    the rows of 0.5mm column groups (the laser sheet blurs them over ~1.8mm
    and shadows one side: a constant shift, harmless for their direction).
    The line's mounting angle tilts X-sides inside each strip (a sawtooth
    across strips): fitted as a common in-strip slope. Angles in degrees;
    alpha = front-left corner (front side +X, left side +Y), the mean of it
    and the back-right one."""
    # heights with the line's tilt taken out
    k = profile_tilt(strips)
    strips = [(sx, ys, [[d + k * bin_center(b) if d == d else d
                         for b, d in enumerate(r)] for r in rows])
              for sx, ys, rows in strips]
    vals = [-d for x, ys, rows in strips for r in rows for d in r if d == d]
    lv = _levels(vals)
    if lv is None or lv[1] - lv[0] < 0.12:
        return {"ok": False, "reason": "no raised part found (plate and top"
                " less than 0.12mm apart)"}
    plate, top = lv
    thr = (plate + top) / 2.0
    ys_pts = {1: [], -1: []}     # sides along Y: (x, y) rising/falling in X
    xs_pts = {1: [], -1: []}     # sides along X: (x, y, strip x)
    for sx, ys, rows in strips:
        for y, r in zip(ys, rows):
            pts = [(sx + x_dir * bin_center(b), -d) for b, d in enumerate(r)
                   if d == d and abs(bin_center(b)) < 13.5]
            pts.sort()
            # running median over 7 bins: a spurious reading on the top or
            # the plate would make a false pair of crossings; a real step
            # stays where it is
            hs = [p[1] for p in pts]
            pts = [(pts[i][0], median(hs[max(0, i - 3):i + 4]))
                   for i in range(len(pts))]
            # (diagonal sides facing -Y have the laser's shadow next to the
            # step: look past it)
            for t, s in _crossings(pts, thr, 2.5, top - plate, (0.3, 2.5),
                                   ramp=2.0):
                ys_pts[s].append((t, y))
        grows = [group_row(r, spike=1e9) for r in rows]
        for g in range(NGROUPS):
            gx = sx + x_dir * (BIN_MIN + (g + 0.5) * GROUP * BIN)
            if abs(BIN_MIN + (g + 0.5) * GROUP * BIN) > 13.5:
                continue
            col = [(y, -gr[g]) for y, gr in zip(ys, grows) if gr[g] == gr[g]]
            for t, s in _crossings(col, thr, max_gap, top - plate,
                                   (1.0, 3.5), ramp=2.0):
                xs_pts[s].append((gx, t, sx))
    dm = _skew_diamond(ys_pts, corner)
    if dm is not None:
        dm.update({"plate": round(plate, 4), "top": round(top, 4),
                   "profile_tilt": round(k, 5)})
        return dm
    if min(len(v) for v in list(ys_pts.values()) + list(xs_pts.values())) \
            < 20:
        return {"ok": False, "reason": "not all 4 sides seen (%d/%d/%d/%d"
                " points); is the whole part inside the scan?" % (
                    len(xs_pts[1]), len(ys_pts[-1]), len(xs_pts[-1]),
                    len(ys_pts[1]))}

    # first guess of every side, robust: the rows on the X-sides sit in the
    # laser's blur and cross the threshold anywhere along them
    rough = {}
    for key, pts, tv in (("left", ys_pts[1], lambda p: (p[1], p[0])),
                         ("right", ys_pts[-1], lambda p: (p[1], p[0])),
                         ("front", xs_pts[1], lambda p: (p[0], p[1])),
                         ("back", xs_pts[-1], lambda p: (p[0], p[1]))):
        tvs = [tv(p) for p in pts]
        # around the densest 2mm band of positions (a part turned by up to
        # ~5 degrees still fits in +-6mm over its length)
        cnt = {}
        for t, v in tvs:
            cnt[int(v // 2.0)] = cnt.get(int(v // 2.0), 0) + 1
        if cnt:
            m = (max(cnt, key=lambda c: (cnt[c], -c)) + 0.5) * 2.0
            tvs = [(t, v) for t, v in tvs if abs(v - m) <= 6.0]
        ln = _rm_line([t for t, v in tvs], [v for t, v in tvs])
        if ln is None:
            return {"ok": False, "reason": "no %s side found" % (key,)}
        rough[key] = ln

    def near(ln, t, v, d):
        return abs(v - (ln[0] + ln[1] * t)) <= d

    def fit(corners):
        # left/right: x = a + b y; front/back: y = a + b x + g (x - strip x)
        out = {}
        for key, s in (("left", 1), ("right", -1)):
            p = [(x, y) for x, y in ys_pts[s] if _clear(x, y, corners)
                 and near(rough[key], y, x, 1.0)
                 and not near(rough["front"], x, y, band)
                 and not near(rough["back"], x, y, band)]
            f = _robust_lsq([[1.0, y] for x, y in p], [x for x, y in p])
            if f is None:
                return None
            out[key] = (f[0], f[1], f[2], f[3][1])
        p = [(x, y, sx, s) for s in (1, -1) for x, y, sx in xs_pts[s]
             if _clear(x, y, corners)
             and near(rough["front" if s == 1 else "back"], x, y, 1.0)
             and not near(rough["left"], y, x, band)
             and not near(rough["right"], y, x, band)]
        # (the line's mounting angle tilts these sides inside each strip,
        # a sawtooth across strips; fitting it as a common slope traded off
        # against the sides' own slopes once the part is turned a little,
        # and it is the same in both scans of a part lying in one place, so
        # it cancels in SKEW_CALIBRATE)
        for key, s in (("front", 1), ("back", -1)):
            q = [(x, y) for x, y, sx, ss in p if ss == s]
            f = _robust_lsq([[1.0, x] for x, y in q], [y for x, y in q])
            if f is None:
                return None
            out[key] = (f[0], f[1], f[2], f[3][1])
        # what is left of the in-strip slope, for the report
        res = [y - (out["front" if ss == 1 else "back"][0][0]
                    + out["front" if ss == 1 else "back"][0][1] * x)
               for x, y, sx, ss in p]
        dx = [x - sx for x, y, sx, ss in p]
        g = linfit(dx, res)
        out["in_strip_slope"] = g[0] if g else 0.0
        return out

    def corners_of(fl):
        def meet(v, h):
            # x = a + b y and y = c + d x
            a, b = v[0]
            c, d = h[0]
            y = (c + d * a) / (1.0 - d * b)
            return (a + b * y, y)
        return [meet(fl["left"], fl["front"]), meet(fl["right"], fl["front"]),
                meet(fl["right"], fl["back"]), meet(fl["left"], fl["back"])]

    def _clear(x, y, corners):
        return corners is None or all(
            math.hypot(x - cx, y - cy) > corner for cx, cy in corners)

    fl = fit(None)
    if fl is None:
        return {"ok": False, "reason": "edge fit failed"}
    cs = corners_of(fl)
    fl = fit(cs)
    if fl is None:
        return {"ok": False, "reason": "edge fit failed"}
    cs = corners_of(fl)
    deg = math.degrees
    tF = deg(math.atan(fl["front"][0][1]))
    tB = deg(math.atan(fl["back"][0][1]))
    tL = 90.0 - deg(math.atan(fl["left"][0][1]))
    tR = 90.0 - deg(math.atan(fl["right"][0][1]))
    # slope sigma (rad) -> direction sigma (deg)
    sd = dict((k, deg(math.sqrt(max(fl[k][3], 0.0))))
              for k in ("front", "back", "left", "right"))
    a_fl, a_br = tL - tF, tR - tB
    alpha = (a_fl + a_br) / 2.0
    sigma = 0.5 * math.sqrt(sum(v * v for v in sd.values()))
    mid_y = (cs[0][1] + cs[3][1] + cs[1][1] + cs[2][1]) / 4.0
    mid_x = (cs[0][0] + cs[1][0] + cs[2][0] + cs[3][0]) / 4.0
    lx = (fl["right"][0][0] + fl["right"][0][1] * mid_y) - \
        (fl["left"][0][0] + fl["left"][0][1] * mid_y)
    ly = (fl["back"][0][0] + fl["back"][0][1] * mid_x) - \
        (fl["front"][0][0] + fl["front"][0][1] * mid_x)
    return {"ok": True, "mode": "axis", "alpha": round(alpha, 5),
            "sigma": round(sigma, 5),
            "corners_deg": [round(a_fl, 4), round(180.0 - (tR - tF), 4),
                            round(a_br, 4), round(180.0 - (tL - tB), 4)],
            "phi": round((tF + tB) / 2.0, 4),
            "sides_deg": {"front": round(tF, 4), "back": round(tB, 4),
                          "left": round(tL, 4), "right": round(tR, 4)},
            "parallel_deg": [round(tF - tB, 4), round(tL - tR, 4)],
            "size": [round(lx, 3), round(ly, 3)],
            "corners": [[round(x, 3), round(y, 3)] for x, y in cs],
            "points": dict((k, fl[k][2]) for k in
                           ("front", "back", "left", "right")),
            "rms": dict((k, round(fl[k][1], 4)) for k in
                        ("front", "back", "left", "right")),
            "in_strip_slope_deg": round(deg(math.atan(fl["in_strip_slope"])),
                                        4),
            "plate": round(plate, 4), "top": round(top, 4),
            "profile_tilt": round(k, 5)}


def skew_solve(scans, printed_skew=0.0, length=100.0):
    """scans: [(rot_deg, skew_measure result)], the part turned by about
    rot (0, 90, 180, 270) between scans. Returns the true front-left angle
    A of the part as printed, the printer's XY skew (deg, = 90 - A plus
    printed_skew: the skew correction that was active when the part was
    printed) and Klipper's SET_SKEW lengths for a `length` square."""
    eq = []
    rot0, phi0 = scans[0][0], scans[0][1]["phi"]
    diamond = all(m.get("mode") == "diamond" for r, m in scans)
    for rot, m in scans:
        # the corner sitting at the tracked place changes from A to its
        # neighbour with every quarter turn (counted from the first scan)
        odd = int(round((rot - rot0) / 90.0)) % 2
        # alpha = (A or 180 - A) + D0 + D1 * (phi - phi_0)
        eq.append(([(-1.0 if odd else 1.0), 1.0, m["phi"] - phi0],
                   m["alpha"] - (180.0 if odd else 0.0), m["sigma"], odd))
    if len(set(e[3] for e in eq)) < 2:
        return {"ok": False, "reason": "needs scans with the part turned by"
                " about 90 degrees between them (ROT=0 and ROT=90)"}
    phis = [m["phi"] for r, m in scans]
    use_d1 = len(eq) >= 3 and max(phis) - min(phis) > 3.0
    nc = 3 if use_d1 else 2
    w = [1.0 / max(e[2], 0.003) ** 2 for e in eq]
    ata = [[sum(wi * e[0][i] * e[0][j] for wi, e in zip(w, eq))
            for j in range(nc)] for i in range(nc)]
    atb = [sum(wi * e[0][i] * e[1] for wi, e in zip(w, eq))
           for i in range(nc)]
    coef = solve(ata, atb)
    A = coef[0]
    inv0 = solve(ata, [1.0] + [0.0] * (nc - 1))[0]
    sig = math.sqrt(inv0)
    res = [e[1] - sum(c * x for c, x in zip(coef, e[0][:nc])) for e in eq]
    # a scale difference e between the measured X and Y also shifts alpha,
    # by e * sin(2 phi): it cancels only if both scans have the part at the
    # same phi. X positions come mostly from the strip spacing (the
    # gantry), the line's +-1 % scale only acts within +-14 mm of each
    # strip, so |e| <= ~0.4 %. (The sides' length ratio is reported, but
    # the constant edge shifts of the laser blur dominate it.)
    ev = [m["size"] for r, m in scans]
    aniso = (sum(math.log(s[1]) for s in ev) - sum(math.log(s[0])
                                                    for s in ev)) / len(ev)
    d_phi = max(phis) - min(phis)
    if diamond:
        # at 45 degrees the first-order term is the measurement's shear
        # (gantry skew + the line's mounting angle, <= ~0.01 rad) times the
        # turn's mismatch; no sides along the rows
        aniso_err = 0.01 * math.sin(math.radians(2.0 * d_phi)) / 2.0
        extra = 0.0
    else:
        aniso_err = 0.004 * math.sin(math.radians(2.0 * d_phi)) / 2.0
        # sides along the rows: what the simulation (test_skew.py) shows on
        # top of the fit, ~0.01 deg per degree the turn is off
        extra = 0.01 * d_phi
    sig = math.sqrt(sig * sig + math.degrees(aniso_err) ** 2 + extra ** 2)
    if nc == 2 and len(eq) > 2:
        chi = math.sqrt(sum(r * r for r in res) / (len(eq) - 2))
        sig = max(sig, chi / math.sqrt(len(eq)))
    skew = 90.0 - A + printed_skew
    t = math.radians(90.0 - skew)
    ac = length * math.sqrt(2.0 * (1.0 + math.cos(t)))
    bd = length * math.sqrt(2.0 * (1.0 - math.cos(t)))
    return {"ok": True, "angle": round(A, 4), "skew_deg": round(skew, 4),
            "sigma_deg": round(sig, 4),
            "mm_per_100": round(100.0 * math.tan(math.radians(skew)), 3),
            "factor": math.tan(math.radians(skew)),
            "set_skew": [round(ac, 4), round(bd, 4), round(length, 4)],
            "residuals": [round(r, 4) for r in res],
            "measurement_d": round(coef[1], 4), "aniso": round(aniso, 5),
            "turn_spread_deg": round(d_phi, 3),
            "mode": "diamond" if diamond else "axis"}


def _default_dirs(config):
    """(data_dir, gcode_dir): next to Klipper's virtual_sdcard path
    (printer_data/gcodes -> printer_data/lidar), else the K1 Max ones."""
    if config.has_section("virtual_sdcard"):
        path = config.getsection("virtual_sdcard").get("path", None)
        if path:
            gcodes = os.path.normpath(os.path.expanduser(path))
            return os.path.join(os.path.dirname(gcodes), "lidar"), gcodes
    return "/usr/data/printer_data/lidar", "/usr/data/printer_data/gcodes"


def module_fingerprint(info):
    """"serial/crc32" of the module's serial number and its calibration
    (get_module_info: sn as the driver sends it, cal), None without them.
    Another module, or the same one recalibrated, gives another value."""
    if not isinstance(info, dict):
        return None
    sn, cal = info.get("sn"), info.get("cal")
    if not sn or not isinstance(cal, dict) or not cal:
        return None
    blob = json.dumps(cal, sort_keys=True).encode()
    return "%s/%08x" % (sn, zlib.crc32(blob) & 0xffffffff)


class Lidar:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.sock_path = config.get("socket", "/tmp/ai_server_uds")
        self.x_offset = config.getfloat("x_offset", -36.0)
        self.y_offset = config.getfloat("y_offset", -21.2)
        self.x_per_z = config.getfloat("x_per_z", 0.0)
        self.y_per_z = config.getfloat("y_per_z", 0.0)
        self.offset_z = config.getfloat("offset_z", 3.0)
        self.offset_source = "config"
        self.printer.register_event_handler("klippy:connect",
                                            self._load_offsets)
        self.x_dir = config.getfloat("x_dir", -1.0)
        # camera calibrations (helper): the photo analysis assumes the K1
        # Max's mounting (picture columns along printer -X, rows along +Y)
        self.camera = config.getboolean("camera", self.x_dir < 0)
        self.scan_z = config.getfloat("scan_z", 3.0)
        self.captures = config.getint("captures", 3, minval=1)
        self.settle = config.getfloat("settle_time", 0.15, minval=0.0)
        self.speed = config.getfloat("speed", 50.0, above=0.0)
        # dwell scans (needs the service): frames requested back-to-back
        # come every frame_period. A frame is not a snapshot: it covers
        # about 0.1s, ending ~0.15s before it arrives (direct driver, level
        # 0, measured 2026-10-12). frame_latency +- frame_spread is that
        # window. Defaults: cx_ai_middleware, level 0 (2026-10-07: a 0.33mm
        # lag at 1.7mm/s); LIDAR_TIMING measures it per driver and level and
        # saves it (lidar_timing), which wins
        self.frame_period = config.getfloat("frame_period", 0.235,
                                            above=0.05)
        self.frame_latency = config.getfloat("frame_latency", 0.194,
                                             minval=0.0)
        self.frame_spread = config.getfloat("frame_spread", 0.05,
                                            minval=0.0)
        # standing still: settle time after a move, and extra time before
        # and after a frame's window (prediction error)
        self.dwell_settle = config.getfloat("dwell_settle", 0.05, minval=0.0)
        self.dwell_margin = config.getfloat("dwell_margin", 0.015, minval=0.0)
        # moving scans: added to the frame window (s); a frame that looked
        # later than LIDAR_TIMING says shows as a Y shift between the two
        # directions (LIDAR_BED_MESH ... BOTH_WAYS=1 measures it)
        self.moving_lag = config.getfloat("moving_lag", 0.0)
        # where meshes and calibrations look (laser coordinates): the
        # travel shifted by the laser offset (_laser_area), narrowed by
        # these if set (K1 Max: 5,5 / 270,265, its keep-out zones end Y)
        self.mesh_min = config.getfloatlist("mesh_min", None, count=2)
        self.mesh_max = config.getfloatlist("mesh_max", None, count=2)
        self.mesh_max_count = config.getint("mesh_max_count", 30, minval=4)
        # calibration lines: LIDAR_TWIST_CALIBRATE AXIS=X at laser Y
        # twist_y, AXIS=Y at laser X ytwist_x (defaults from the area)
        self.twist_y = config.getfloat("twist_y", None)
        self.ytwist_x = config.getfloatlist("ytwist_x", None)
        # nozzle touches (calibrations, level 5, benchmarks), see
        # _touch_mode; touch: auto picks load_cell, else probe, else none
        touch = config.getchoice("touch", dict((m, m) for m in (
            "auto",) + self.TOUCH_MODES), "auto")
        self.touch = None if touch == "auto" else touch
        self.touch_gcode = config.get("touch_gcode", "NOZZLE_TOUCH")
        self.touch_result = config.get("touch_result", None)
        self.touch_temp = config.getfloat("touch_temp", 150.0, minval=0.0)
        self.touch_wipe_gcode = config.get("touch_wipe_gcode", None)
        # what made each mesh profile this session (MESH_COMPARE)
        self.mesh_info = {}
        # point cloud level for dwell scans: 0 all points (~0.02mm apart),
        # 1 every 2nd (~0.04mm, frames ~15% faster)
        self.scan_level = config.getint("scan_level", 0, minval=0, maxval=2)
        self.printer.load_object(config, "motion_report")
        self.mode = config.getchoice("mode", {"dwell": "dwell",
                                              "stop": "stop"}, "dwell")
        data_dir, gcode_dir = _default_dirs(config)
        self.data_dir = config.get("data_dir", data_dir)
        self.gcode_dir = config.get("gcode_dir", gcode_dir)
        self.sock = None
        # (driver, level) of saved lidar_timing values logged as ignored
        self._timing_ignored = set()
        # optional helper computer running lidar_service.py ("host:port"):
        # the LiDAR captures and the analysis happen there, the K1 only
        # moves the toolhead and forwards bytes (lidar-bridge.py).
        # service_local: True = the service runs on the printer itself
        # (no helper computer, no numpy; the K1 Max's lidar-start.sh starts
        # it): camera and flow-band work refused, analysis timeouts scaled
        # (svc_local, _svc_timeout). A helper with numpy on the same host
        # (host/install.sh --helper) is not local in this sense.
        self.service = config.get("service", None)
        self.service_local = config.getboolean("service_local", False)
        self.svc_sock = None
        self.svc_buf = b""
        self.svc_down = None    # (until, why) after a failed connect
        self.drv_buf = b""      # driver bytes after the last reply's ETX
        # name -> {"x", "ys", "rows"}; only the last few scans are kept
        self.scans = {}
        self.pa_test = None
        self.pf = None          # running PA/flow calibration (its test json)
        self.last_result = {}
        # the module temperature (C) of the last reading, None when that
        # failed or none was made (status module_temp)
        self.module_temp = None
        # first-layer check of the running print (FIRST_LAYER_SCAN)
        self.fl = None
        # LIDAR_PREFLIGHT: the last result ({"ok", "reason", "time",
        # "temp", "coverage"}, time = reactor time) and the job it was run
        # for (START_PRINT's parameters)
        self.preflight = None
        self.job_ctx = {}
        self.job_ctx_time = None
        # LIDAR_PLATE_CHECK: None until it runs; the scans begun in this
        # job ({"key": job key, "names": [...]}, _note_scan)
        self.plate_clear = None
        self.plate_scans = None
        # LIDAR_SOAK: None until it runs, True when the LiDAR could not soak
        # (the caller's own soak can then run instead)
        self.soak_failed = None
        # (job key, plate) of the last mesh the learned map was taken off
        self.corrmap_applied = None
        # LIDAR_SOAK: G-code run when the LiDAR can't soak (your own soak,
        # e.g. probe touches); none: only lidar.soak_failed
        self.soak_fallback = (config.get("soak_fallback_gcode", "")
                              or "").strip()
        # optional notification macro (_notify): called as
        # <macro> MSG="..." LEVEL=info|warn|error when it exists; empty: off
        self.notify_macro = (config.get("notify_macro", "_NOTIFY")
                             or "").strip()
        for cmd in ("LIDAR_STATUS", "LIDAR_SCAN", "LIDAR_PA_ANALYZE",
                    "LIDAR_PA_CALIBRATE", "LIDAR_PA_CREALITY",
                    "LIDAR_OFFSET_CALIBRATE", "LIDAR_TIMING",
                    "LIDAR_BED_MESH", "LIDAR_TWIST_CALIBRATE",
                    "LIDAR_GRID_CALIBRATE", "MESH_COMPARE", "MESH_BENCHMARK",
                    "LIDAR_XY_CHECK", "FIRST_LAYER_SCAN", "SKEW_SCAN",
                    "SKEW_CALIBRATE", "LIDAR_SETUP_CHECK", "LIDAR_STREAM_MODE",
                    "LIDAR_PA_FLOW_CALIBRATE", "LIDAR_PA_FLOW_STEP",
                    "LIDAR_FLOW_SAVE", "LIDAR_PA_SAVE", "LIDAR_PLATE",
                    "FIRST_LAYER_BIAS", "LIDAR_PREFLIGHT", "LIDAR_SOAK",
                    "LIDAR_PURGE_CHECK", "LIDAR_LAYER_CHECK", "LIDAR_TREND"):
            fn = self._keyed(cmd, getattr(self, "cmd_" + cmd))
            if cmd in self.TEMP_LOGGED:
                fn = self._temp_logged(cmd, fn)
            self.gcode.register_command(
                cmd, fn, desc=getattr(self, "desc_" + cmd))
        # not a job of its own (_keyed): it looks at the job before it, the
        # print's or the last command's scans and exposure
        self.gcode.register_command(
            "LIDAR_PLATE_CHECK", self.cmd_LIDAR_PLATE_CHECK,
            desc=self.desc_LIDAR_PLATE_CHECK)

    def get_status(self, eventtime):
        pf = self._preflight_current(eventtime)
        return {"last_result": self.last_result,
                "first_layer_armed": bool(self.fl and self.fl.get("armed")),
                # None: not run in the last PREFLIGHT_MAX_AGE s (never
                # blocks anything); the macros test preflight_ok != False
                "preflight_ok": None if pf is None else bool(pf["ok"]),
                "preflight_reason": "" if pf is None or pf["ok"]
                else str(pf.get("reason") or ""),
                "plate_clear": self.plate_clear,
                "soak_failed": self.soak_failed,
                "module_temp": self.module_temp}

    OFFSET_VARS = (("x_offset", "lidar_x_offset"),
                   ("y_offset", "lidar_y_offset"),
                   ("x_per_z", "lidar_x_per_z"),
                   ("y_per_z", "lidar_y_per_z"))

    def _load_offsets(self):
        # the last LIDAR_OFFSET_CALIBRATE result wins over [lidar]
        sv = self.printer.lookup_object("save_variables", None)
        saved = getattr(sv, "allVariables", None) or {}
        if all(v in saved for a, v in self.OFFSET_VARS):
            for attr, var in self.OFFSET_VARS:
                setattr(self, attr, float(saved[var]))
            self.offset_source = "saved by LIDAR_OFFSET_CALIBRATE"

    def _module_check(self, info):
        """The module against the one the offsets were measured with
        (lidar_module, saved by LIDAR_OFFSET_CALIBRATE; the first module
        seen is saved): None when the same or unknown, else a warning."""
        fp = module_fingerprint(info)
        if fp is None:
            return None
        old = self._saved().get("lidar_module")
        if not old:
            self._module_save(fp)
            return None
        old = str(old)
        if old == fp:
            return None
        if old.split("/")[0] != fp.split("/")[0]:
            what = "another LiDAR module is connected"
        else:
            what = "the LiDAR module's own calibration has changed"
        return ("%s since the offsets were measured: run"
                " LIDAR_OFFSET_CALIBRATE, then LIDAR_TIMING and"
                " LIDAR_GRID_CALIBRATE (the warning stays until the offset"
                " calibration saves the new module)" % (what,))

    def _module_save(self, fp):
        if fp:
            self.gcode.run_script_from_command(
                'SAVE_VARIABLE VARIABLE=lidar_module VALUE="%r"' % (fp,))

    def _module_save_current(self):
        """After a saved offset calibration: this module is the one."""
        try:
            info = self._driver_msg({"control": "get_module_info"}, 5.0)
        except Exception as e:     # best effort: the offsets are saved
            logging.info("LiDAR: module not recorded (%s)", e)
            return
        if isinstance(info, dict) and info.get("code") == 0:
            self._module_save(module_fingerprint(info))

    def _keyed(self, cmd, fn):
        """Every command invocation is a job of its own outside prints (the
        exposure is measured once per job)."""
        def run(gcmd):
            self.cmd_key = "%s:%.3f" % (cmd, self.reactor.monotonic())
            return fn(gcmd)
        return run

    def _job_key(self):
        st = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())
        if st.get("state") in ("printing", "paused"):
            start = self.reactor.monotonic() - st.get("total_duration", 0.0)
            return "print:%s:%d" % (st.get("filename"), round(start / 30.0))
        return getattr(self, "cmd_key", None) or "none"

    def _job_exposure(self):
        """The module's exposure for this job (print or command): measured
        once by the helper (auto_exposure: dark / glossy plates need more
        light), set again for every later scan of the job. Without the
        helper service the module keeps its exposure. Call with the LiDAR
        over the plate at scan height."""
        if not self.service:
            return None
        key = self._job_key()
        job = getattr(self, "exposure_job", None)
        if job and job["key"] == key:
            self._driver_msg({"control": "set_laser_exposure",
                              "exposure": job["exposure"]})
            return job
        r = self._svc({"cmd": "auto_exposure", "min_cover": 0.95},
                      timeout=60.0)
        self.exposure_job = {"key": key, "exposure": r["exposure"],
                             "x_range": r.get("x_range"),
                             "points": r.get("points")}
        return self.exposure_job

    def _fl_width(self):
        """(width, spacing) of the first-layer check's strips: the usable
        part of the laser line measured for this job, else 28 / 26 mm."""
        job = getattr(self, "exposure_job", None)
        if not job or job["key"] != self._job_key() or not job.get("x_range"):
            return 28.0, 26.0
        lo, hi = job["x_range"]
        width = min(28.0, max(16.0, (hi - lo) - 2.0))
        return width, min(28.0, max(16.0, width - 2.0))

    def _xo(self, z):
        """Laser line centre relative to the nozzle at nozzle height z."""
        return self.x_offset + self.x_per_z * (z - self.offset_z)

    def _yo(self, z):
        return self.y_offset + self.y_per_z * (z - self.offset_z)

    def _yield(self):
        self.reactor.pause(self.reactor.monotonic() + 0.001)

    # ---------------------------------------------------- middleware socket
    def _close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.drv_buf = b""

    def _call(self, msg, timeout=10.0):
        raw, t = self._call_raw(msg, timeout)
        try:
            return json.loads(raw.decode(errors="replace"))
        except ValueError as e:
            # out of step with the driver: start over on a new connection
            self._close()
            raise self.printer.command_error("LiDAR: bad reply (%s)" % (e,))

    def _send(self, msg):
        """Send a request without waiting for its reply (OSError)."""
        # one persistent connection: cx_ai_middleware leaks a descriptor per
        # connection and stops accepting after a few thousand
        data = json.dumps(msg).encode() + ETX
        if self.sock is not None:
            try:
                self.sock.sendall(data)
                return
            except OSError:
                # the driver was restarted since the last request (broken
                # pipe): nothing was sent, connect again once
                self._close()
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(2.0)
        s.connect(self.sock_path)
        s.setblocking(False)
        self.sock = s
        s.sendall(data)

    def _recv(self, timeout=10.0):
        """One reply's bytes (without ETX) and the reactor time they
        arrived. Replies can come glued in one read: the rest waits in
        drv_buf for the next call."""
        buf = getattr(self, "drv_buf", b"")
        end = self.reactor.monotonic() + timeout
        while ETX not in buf:
            try:
                d = self.sock.recv(1 << 20)
                if not d:
                    raise OSError("connection closed")
                buf += d
                self.drv_buf = buf
                continue
            except (BlockingIOError, InterruptedError):
                pass
            now = self.reactor.monotonic()
            if now > end:
                # socket.timeout (an OSError): _call_raw never resends after
                # a timeout, the driver may still be working on it
                raise socket.timeout("timeout")
            # wait without blocking the reactor
            self.reactor.pause(now + 0.002)
        raw, self.drv_buf = buf.split(ETX, 1)
        return raw, self.reactor.monotonic()

    @staticmethod
    def _reply_control(raw):
        """The "control" a driver reply answers (lidar-direct.py puts it
        first), None if it doesn't say (the middleware)."""
        i = raw.find(b'"control": "', 0, 40)
        if i < 0:
            return None
        j = raw.find(b'"', i + 12)
        return raw[i + 12:j].decode(errors="replace") if j > 0 else None

    @staticmethod
    def _frame_ok(raw):
        """A get_point_cloud reply with result code 0, not an error (True
        when it carries no code at all)."""
        i = raw.find(b'"code":', 0, 120)
        if i < 0:
            return True
        v = raw[i + 7:i + 16].lstrip()
        return v[:1] == b"0" and not v[1:2].isdigit()

    def _driver_error(self, err):
        self._close()
        return self.printer.command_error(
            "LiDAR: no answer from the driver (%s, %s). Is it running?"
            " (k1max/lidar-start.sh)" % (self._driver(), err))

    # controls that act on the hardware: never sent twice
    NO_RESEND = ("self_test", "ir_photo")

    def _call_raw(self, msg, timeout=10.0):
        """Reply bytes (without ETX) and the reactor time they arrived.
        A broken connection is retried once on a new one, except for the
        NO_RESEND controls; a timeout never is (the driver may still be
        working on the request: a resend would run it twice)."""
        err = None
        want = msg.get("control")
        for attempt in range(1 if want in self.NO_RESEND else 2):
            try:
                self._send(msg)
                end = self.reactor.monotonic() + timeout
                while True:
                    raw, t = self._recv(max(0.0, end - self.reactor.monotonic()))
                    c = self._reply_control(raw)
                    if c is None or c == want:
                        return raw, t
                    # a reply left over from an aborted request: skip it
            except socket.timeout as e:
                raise self._driver_error(e)
            except OSError as e:
                err = e
                self._close()
        raise self._driver_error(err)

    def _frame_msg(self):
        """get_point_cloud for timed frames: with the direct driver the
        frames are streamed back-to-back by the driver and time-stamped."""
        if self._driver() in ("direct", "direct-m1"):
            return {"control": "get_point_cloud", "prefetch": 1}
        return {"control": "get_point_cloud"}

    def _frame_time(self, raw, t, ref="t"):
        """When a frame arrived from the LiDAR: the direct driver's own time
        stamp (the reactor's clock), else when its reply arrived here. ref
        "t0": when the reply's first bytes arrived (lidar-direct.py since
        0.7.0; the module starts sending when the frame is done and takes
        ~6 bytes per point, so the end of the reply depends on the point
        count), "t" when that is missing."""
        for key in (b'"t0": ', b'"t": ') if ref == "t0" else (b'"t": ',):
            i = raw.find(key, 0, 160)
            if i >= 0:
                try:
                    return float(raw[i + len(key):raw.index(b",", i)])
                except ValueError:
                    pass
        return t

    def _timing_ref(self, level):
        """The time stamp the saved LIDAR_TIMING window of this level counts
        from: "t0" (saved with a fifth element "t0") or "t"."""
        saved = self._saved()
        t = ((saved.get("lidar_timing") or {}).get(self._driver(), {})
             .get(str(level)))
        if t and lidar_checks.valid_timing(t) and len(t) > 4 and \
                t[4] == "t0":
            return "t0"
        return "t"

    def _driver(self):
        """Which driver serves the socket (variables.cfg lidar_driver):
        lidar-direct.py since the middleware was retired (2026-11-01)."""
        sv = self.printer.lookup_object("save_variables", None)
        saved = getattr(sv, "allVariables", None) or {}
        driver = str(saved.get("lidar_driver", "direct"))
        # stream mode 1 has its own frame timing (LIDAR_STREAM_MODE)
        if str(saved.get("lidar_stream_mode", 0)) == "1":
            driver += "-m1"
        return driver

    def _timing(self, level):
        """(frame period, window start, window end, source) for the driver
        and level: a frame covers arrival - end .. arrival - start."""
        sv = self.printer.lookup_object("save_variables", None)
        saved = getattr(sv, "allVariables", None) or {}
        t = (saved.get("lidar_timing") or {}).get(self._driver(), {})
        t = t.get(str(level))
        if t and lidar_checks.valid_timing(t):
            return float(t[0]), float(t[2]), float(t[3]), "LIDAR_TIMING"
        if t:
            # a zero or reversed window would break every scan
            key = (self._driver(), level)
            if key not in self._timing_ignored:
                self._timing_ignored.add(key)
                logging.warning("lidar_timing for %s level %s ignored: %r",
                                key[0], level, t)
        return (self.frame_period, self.frame_latency - self.frame_spread,
                self.frame_latency + self.frame_spread, "config")

    OVER_TEMP_EVERY = 600.0    # s between over-temperature warnings

    def _laser(self, on):
        if on:
            self._call({"control": "set_laser_open"})
            r = self._call({"control": "open_flow"})
            self._over_temp_warn((r or {}).get("result") or {})
            self._call({"control": "set_point_cloud_level", "level": 0})
        else:
            for c in ("close_flow", "set_laser_close"):
                try:
                    self._call({"control": c})
                except self.printer.command_error:
                    pass

    def _over_temp_warn(self, res):
        """open_flow answered over_temp (module firmware: stream on replies
        2 at >= 75 C and streams anyway): a console line, at most every
        OVER_TEMP_EVERY seconds."""
        if not isinstance(res, dict) or not res.get("over_temp"):
            return
        now = self.reactor.monotonic()
        last = getattr(self, "_over_temp_said", None)
        if last is not None and now - last < self.OVER_TEMP_EVERY:
            return
        self._over_temp_said = now
        msg = ("LiDAR: the module is at %s C, at or over its own 75 C limit"
               " (it still measures; let the chamber cool or keep the"
               " toolhead away from the hot bed between scans)" % (
                   res.get("temp", "?"),))
        logging.warning(msg)
        say = getattr(self.gcode, "respond_info", None)
        if say is not None:
            say(msg)

    # ------------------------------------------------------- helper service
    def _svc_close(self):
        if self.svc_sock is not None:
            try:
                self.svc_sock.close()
            except OSError:
                pass
        self.svc_sock = None
        self.svc_buf = b""

    def _svc_write(self, data, timeout=10.0):
        """Send all of data on the non-blocking socket, waiting in the
        reactor while the send buffer is full (OSError)."""
        end = self.reactor.monotonic() + timeout
        view = memoryview(data)
        while len(view):
            try:
                n = self.svc_sock.send(view)
                view = view[n:]
            except (BlockingIOError, InterruptedError):
                now = self.reactor.monotonic()
                if now > end:
                    raise OSError("timeout")
                self.reactor.pause(now + 0.002)

    def _svc_send(self, data, timeout=10.0):
        # non-blocking send of a request that gets no reply (frames)
        try:
            self._svc_write(data, timeout)
        except OSError as e:
            self._svc_close()
            raise self.printer.command_error(
                "LiDAR: lost the lidar service (%s)" % (e,))

    SVC_RETRY = 30.0     # s: after a failed connect, fail fast until then

    def _svc_connect(self, host, port, timeout=3.0):
        """Non-blocking connect, the reactor polled meanwhile (the helper off
        or out of Wi-Fi leaves the SYNs unanswered: a blocking connect froze
        Klipper for 3 s). A failure is remembered for SVC_RETRY s, so the
        next requests (several in one START_PRINT) fail at once."""
        now = self.reactor.monotonic()
        down = getattr(self, "svc_down", None)
        if down is not None and now < down[0]:
            raise OSError("%s, not retried for %.0fs" % (down[1],
                                                         down[0] - now))
        s = None
        try:
            ai = socket.getaddrinfo(host, int(port), 0, socket.SOCK_STREAM)
            af, kind, proto, cn, addr = ai[0]
            s = socket.socket(af, kind, proto)
            s.setblocking(False)
            err = s.connect_ex(addr)
            end = now + timeout
            poll = select.poll()
            poll.register(s.fileno(), select.POLLOUT)
            while err in (errno.EINPROGRESS, errno.EALREADY,
                          errno.EWOULDBLOCK, errno.EINTR):
                if poll.poll(0):
                    err = s.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                    break
                now = self.reactor.monotonic()
                if now > end:
                    err = errno.ETIMEDOUT
                    break
                self.reactor.pause(now + 0.01)
            if err:
                raise OSError(err, os.strerror(err))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError as e:
            if s is not None:
                s.close()
            self.svc_down = (self.reactor.monotonic() + self.SVC_RETRY,
                             "connect failed (%s)" % (e,))
            raise
        self.svc_down = None
        self.svc_sock = s
        self.svc_buf = b""

    def _svc_drain(self):
        """Drop whatever came in before a request went out: every reply is
        read by its request, so that is a stray one (it would shift every
        later reply by one)."""
        while True:
            try:
                d = self.svc_sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                break
            if not d:
                raise OSError("connection closed")
            self.svc_buf += d
        if self.svc_buf:
            logging.info("lidar: dropped %d stray bytes from the service",
                         len(self.svc_buf))
            self.svc_buf = b""

    service_local = False   # [lidar] service_local (objects built in tests)

    @property
    def svc_local(self):
        """The service runs on this printer without numpy ([lidar]
        service_local: True, e.g. the K1 Max without a helper computer)."""
        return bool(self.service) and bool(self.service_local)

    SVC_LOCAL_MAX = 300.0

    def _svc_timeout(self, timeout):
        """A printer's slow CPU (the K1 Max's MIPS) runs the service's
        analysis ~3x slower than a helper computer: longer requests wait
        x3 (at most 300 s) in local mode."""
        if self.svc_local and timeout > 10:
            return min(timeout * 3, self.SVC_LOCAL_MAX)
        return timeout

    def _svc(self, req, timeout=30.0):
        """One request to lidar_service.py, without blocking the reactor."""
        timeout = self._svc_timeout(timeout)
        host, port = self.service.rsplit(":", 1)
        try:
            if self.svc_sock is not None:
                try:
                    self._svc_drain()
                except OSError:
                    # closed by the other end (service restarted): again
                    self._svc_close()
            if self.svc_sock is None:
                self._svc_connect(host, port)
            self._svc_write(json.dumps(req).encode() + b"\n", timeout)
            end = self.reactor.monotonic() + timeout
            while b"\n" not in self.svc_buf:
                try:
                    d = self.svc_sock.recv(65536)
                    if not d:
                        raise OSError("connection closed")
                    self.svc_buf += d
                    continue
                except (BlockingIOError, InterruptedError):
                    pass
                now = self.reactor.monotonic()
                if now > end:
                    raise OSError("timeout")
                self.reactor.pause(now + 0.005)
            line, self.svc_buf = self.svc_buf.split(b"\n", 1)
            rep = json.loads(line.decode(errors="replace"))
            if not isinstance(rep, dict):
                raise ValueError("reply is not a JSON object")
        except (OSError, ValueError) as e:
            self._svc_close()
            raise self.printer.command_error(
                "LiDAR: no answer from the lidar service at %s (%s)" % (
                    self.service, e))
        if not rep.get("ok"):
            # a fresh connection for the next request: if this answered
            # something else (out of step), nothing stale is left
            self._svc_close()
            raise self.printer.command_error(
                "LiDAR service: %s" % (rep.get("error"),))
        return rep

    def _svc_checked(self, req, spec, timeout=30.0):
        """_svc, and the reply has every key of spec with the right type
        (lidar_checks.check_reply), else command_error: a partial reply
        (an older or broken service) never becomes an internal error."""
        return self._reply_checked(req.get("cmd"),
                                   self._svc(req, timeout), spec)

    def _reply_checked(self, cmd, res, spec):
        """res if it matches spec, else command_error naming cmd."""
        try:
            return lidar_checks.check_reply(res, spec)
        except lidar_checks.BadReply as e:
            raise self.printer.command_error(
                "LiDAR service: bad reply to %s: %s" % (cmd, e))

    # ------------------------------------------------------------- scanning
    desc_LIDAR_STREAM_MODE = (
        "Module stream mode: MODE=1 captures continuously (~10.7 instead of"
        " ~5 frames/s, frames ~0.1 s older), MODE=0 one capture per request"
        " (stock). Saved (lidar_stream_mode); each mode has its own"
        " LIDAR_TIMING. No MODE: report")

    def cmd_LIDAR_STREAM_MODE(self, gcmd):
        sv = self.printer.lookup_object("save_variables", None)
        saved = getattr(sv, "allVariables", None) or {}
        mode = gcmd.get_int("MODE", None, minval=0, maxval=1)
        if mode is not None:
            msg = {"control": "set_stream_mode", "mode": mode}
            if self.service:
                r = self._svc({"cmd": "middleware", "msg": msg})["reply"]
            else:
                r = self._call(msg)
            code = r.get("result", {}).get("code")
            if code != 0:
                raise gcmd.error("LIDAR_STREAM_MODE: driver answered %s"
                                 " (lidar-direct.py too old?)" % (code,))
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=lidar_stream_mode VALUE=%d" % (mode,))
            saved = dict(saved, lidar_stream_mode=mode)
        mode = int(saved.get("lidar_stream_mode", 0))
        timing = (saved.get("lidar_timing") or {}).get(self._driver(), {})
        gcmd.respond_info(
            "LiDAR stream mode %d (%s); frame timing for it: %s" % (
                mode, "continuous capture" if mode else "one capture per"
                " request", ", ".join(
                    "level %s %.0f ms" % (k, float(v[0]) * 1000)
                    for k, v in sorted(timing.items())) or
                "none yet, run LIDAR_TIMING"))

    # The module has a thermometer next to its image sensor that nothing
    # compensates for (found in the module firmware): these commands
    # record it before and after, and append one line per run to
    # lidar_runs.jsonl next to klippy.log, for modelling the warm-up drift.
    TEMP_LOGGED = ("LIDAR_BED_MESH", "LIDAR_TWIST_CALIBRATE",
                   "LIDAR_GRID_CALIBRATE", "LIDAR_TIMING",
                   "LIDAR_OFFSET_CALIBRATE", "MESH_BENCHMARK",
                   "SKEW_CALIBRATE")

    def _driver_msg(self, msg, timeout=10.0):
        """One request to the driver (through the service if there is one);
        returns the reply's "result"."""
        if self.service:
            r = self._svc({"cmd": "middleware", "msg": msg}, timeout)["reply"]
        else:
            r = self._call(msg, timeout)
        return r.get("result", {})

    def _module_temp(self):
        """Module temperature in C, or None (never raises); kept for the
        status (module_temp)."""
        try:
            r = self._driver_msg({"control": "get_sensor_temp"}, 3.0)
            t = r.get("temp") if r.get("code") == 0 else None
        except Exception:
            t = None
        self.module_temp = self._temp_or_none(t)
        return self.module_temp

    @staticmethod
    def _temp_or_none(t):
        """A finite float temperature, else None."""
        if isinstance(t, bool) or not isinstance(t, (int, float)):
            return None
        t = float(t)
        return t if math.isfinite(t) else None

    def _runs_log(self):
        log = self.printer.get_start_args().get("log_file")
        return os.path.join(os.path.dirname(log) if log else "/tmp",
                            "lidar_runs.jsonl")

    def _temp_logged(self, cmd, fn):
        def run(gcmd):
            t0, start, err = self._module_temp(), time.time(), None
            try:
                fn(gcmd)
            except Exception as e:
                err = str(e)
                raise
            finally:
                t1 = self._module_temp()
                now = self.reactor.monotonic()
                heat = {}
                for name in ("heater_bed", "extruder"):
                    obj = self.printer.lookup_object(name, None)
                    if obj is not None:
                        st = obj.get_status(now)
                        heat[name] = [round(st.get("temperature", 0), 1),
                                      st.get("target")]
                row = {"time": time.strftime("%Y-%m-%d %H:%M:%S",
                                             time.localtime(start)),
                       "cmd": gcmd.get_commandline(),
                       "secs": round(time.time() - start, 1),
                       "module_c": [t0, t1], "error": err}
                row.update(heat)
                job = getattr(self, "exposure_job", None)
                if job and job["key"] == self._job_key():
                    row.update(exposure=job["exposure"],
                               x_range=job.get("x_range"))
                try:
                    with open(self._runs_log(), "a") as f:
                        f.write(json.dumps(row) + "\n")
                except OSError:
                    pass
                if err is None and t0 is not None and t1 is not None:
                    gcmd.respond_info("LiDAR module %.1f -> %.1f C" % (t0, t1))
        return run

    # ------------------------------------------------ pre-flight, job, notify
    # a result counts for 3 h: an older one belongs to an earlier print
    PREFLIGHT_MAX_AGE = 3 * 3600      # s
    PREFLIGHT_COVERAGE = 0.8          # of FULL_LINE, at the job's exposure
    PREFLIGHT_TEMP = (5.0, 80.0)      # module temperature, C
    NOTIFY_LEVELS = ("info", "warn", "error")
    TREND_PAGE_TIMEOUT = 10.0

    def _preflight_current(self, now=None):
        """The pre-flight result if it is younger than PREFLIGHT_MAX_AGE,
        else None."""
        pf = self.preflight
        if not pf:
            return None
        if now is None:
            now = self.reactor.monotonic()
        if now - pf.get("time", 0.0) >= self.PREFLIGHT_MAX_AGE:
            return None
        return pf

    def _preflight_blocked(self):
        """True only for a failed pre-flight younger than 3 h: a never-run
        or stale one blocks nothing."""
        pf = self._preflight_current()
        return pf is not None and pf.get("ok") is False

    @staticmethod
    def _job_param(gcmd, name, parser=None):
        """A START_PRINT parameter: stripped of quotes, None when missing,
        empty or unparsable (never raises)."""
        try:
            v = gcmd.get(name, None)
        except Exception:
            return None
        if v is None:
            return None
        v = str(v).strip().strip('"').strip("'").strip()
        if not v:
            return None
        if parser is None:
            return v
        try:
            v = parser(v)
        except (TypeError, ValueError):
            return None
        if isinstance(v, float) and not math.isfinite(v):
            return None
        return v

    def _job_ctx_from(self, gcmd):
        p = self._job_param
        return {"height": p(gcmd, "FIRST_LAYER_HEIGHT", float),
                "filament_name": p(gcmd, "FILAMENT_NAME"),
                "filament_type": p(gcmd, "FILAMENT_TYPE"),
                "plate": p(gcmd, "PLATE"),
                "nozzle": p(gcmd, "NOZZLE", float)}

    def _job(self):
        """The current job's context (LIDAR_PREFLIGHT's), {} when none was
        stored in the last PREFLIGHT_MAX_AGE s (an older one belongs to an
        earlier print)."""
        t = self.job_ctx_time
        if not self.job_ctx or t is None or \
                self.reactor.monotonic() - t >= self.PREFLIGHT_MAX_AGE:
            return {}
        return self.job_ctx

    def _job_plate(self):
        """The plate key: the job's PLATE, else the saved lidar_plate
        (LIDAR_PLATE), else "unknown"."""
        plate = self._job().get("plate")
        if plate:
            return str(plate)
        try:
            plate = self._saved().get("lidar_plate")
        except Exception:
            plate = None
        return str(plate) if plate else "unknown"

    def _notify(self, msg, level="info"):
        """<notify_macro> MSG= LEVEL= (your own macro, e.g. one that sends
        a phone notification; [lidar] notify_macro, default _NOTIFY), only
        when that macro exists; never raises."""
        macro = self.notify_macro
        try:
            if not macro or self.printer.lookup_object(
                    "gcode_macro " + macro, None) is None:
                return
            if level not in self.NOTIFY_LEVELS:
                level = "info"
            # quotes, and what an older G-code parser cuts the line at
            # (; # *: the LEVEL= after it would be lost), a backslash
            # (would escape the closing quote)
            msg = str(msg).replace('"', "'").replace(";", ",").replace(
                "\\", "/")
            for c in "#*":
                msg = msg.replace(c, " ")
            msg = " ".join(msg.split())
            self.gcode.run_script_from_command(
                '%s MSG="%s" LEVEL=%s' % (macro, msg, level))
        except Exception:
            logging.exception("LiDAR: %s failed", macro)

    def _trend_log(self, kind, rec):
        """One record for the trend page (service trend_log); never
        raises, nothing without a service."""
        if not self.service:
            return
        try:
            self._svc({"cmd": "trend_log", "kind": kind, "rec": rec}, 5.0)
        except Exception as e:
            logging.warning("LiDAR: trend_log %s failed: %s", kind, e)

    desc_LIDAR_PREFLIGHT = (
        "LiDAR check before a print (service, module temperature, homed:"
        " self test and coverage at scan height); never fails: sets"
        " lidar.preflight_ok (False: the macros skip the print's LiDAR"
        " steps, the mesh uses the probe)")

    def cmd_LIDAR_PREFLIGHT(self, gcmd):
        # never raises (START_PRINT goes on, the macros read the status)
        try:
            self.job_ctx = self._job_ctx_from(gcmd)
        except Exception:
            logging.exception("LIDAR_PREFLIGHT: job parameters")
            self.job_ctx = {}
        self.job_ctx_time = self.reactor.monotonic()
        res = {"temp": None, "coverage": None, "skipped": None}
        try:
            reason = self._preflight_run(gcmd, res)
        except Exception as e:
            logging.exception("LIDAR_PREFLIGHT")
            reason = "error: %s" % (e,)
        ok = reason is None
        self.preflight = {"ok": ok, "reason": "" if ok else reason,
                          "time": self.reactor.monotonic(),
                          "temp": res["temp"], "coverage": res["coverage"]}
        if res["temp"] is not None:
            self.module_temp = self._temp_or_none(res["temp"])
        try:
            if ok:
                msg = "LiDAR pre-flight: OK (module %s, coverage %s)%s" % (
                    "n/a" if res["temp"] is None
                    else "%.1fC" % (res["temp"],),
                    "n/a" if res["coverage"] is None
                    else "%.2f" % (res["coverage"],),
                    "" if not res["skipped"]
                    else "; at scan height skipped: %s" % (res["skipped"],))
            else:
                msg = ("LiDAR pre-flight FAILED: %s - the print's LiDAR"
                       " steps are skipped, the mesh uses the probe"
                       % (reason,))
            gcmd.respond_info(msg)
        except Exception:
            logging.exception("LIDAR_PREFLIGHT: console")
        if not ok:
            self._notify("LiDAR pre-flight FAILED: %s" % (reason,), "warn")
        if res.get("module_changed"):
            self._notify("LiDAR: module changed since the offset"
                         " calibration, run LIDAR_OFFSET_CALIBRATE", "warn")
        rec = {"date": time.strftime("%Y-%m-%d %H:%M:%S"), "ok": ok,
               "reason": "" if ok else reason, "temp": res["temp"],
               "coverage": None if res["coverage"] is None
               else round(res["coverage"], 3), "skipped": res["skipped"]}
        try:
            rec.update(plate=self._job_plate(), job=dict(self._job()))
        except Exception:
            logging.exception("LIDAR_PREFLIGHT: trend record")
        self._trend_log("preflight", rec)
        if self.service and not self.svc_local:
            # the trend page is made by a helper computer's service only
            # (numpy; not with service_local)
            try:
                self._svc(self._trend_payload()[0], self.TREND_PAGE_TIMEOUT)
            except Exception as e:
                logging.info("LiDAR: trend_page: %s", e)

    # the trend page: by a helper computer's service only, <data>/trend.html
    # (/var/lib/k1-lidar/trend.html with helper/install.sh)
    TREND_PREFIXES = ("lidar_", "fl_")
    TREND_MAX_PAYLOAD = 256 * 1024     # bytes of the trend_page request

    def _trend_mesh(self):
        """The active probed mesh as {"xs", "ys", "matrix"}, or None."""
        try:
            bm = self.printer.lookup_object("bed_mesh", None)
            zm = bm.get_mesh() if bm is not None else None
            if zm is None:
                return None
            p = zm.get_mesh_params()
            return {"xs": self._grid(p["min_x"], p["max_x"], p["x_count"]),
                    "ys": self._grid(p["min_y"], p["max_y"], p["y_count"]),
                    "matrix": [[round(float(v), 5) for v in row]
                               for row in zm.get_probed_matrix()]}
        except Exception:
            logging.exception("LiDAR: trend page mesh")
            return None

    def _trend_payload(self):
        """(the trend_page request, [dropped variables]): the saved lidar_*
        and fl_* variables and the active mesh, at most TREND_MAX_PAYLOAD
        bytes: over it, lidar_timing goes first, then the largest other
        variables, then the mesh."""
        vs, sizes = {}, {}
        for k, v in self._saved().items():
            if not isinstance(k, str) or not k.startswith(
                    self.TREND_PREFIXES):
                continue
            try:
                sizes[k] = len(json.dumps(v))
            except (TypeError, ValueError):
                continue
            vs[k] = v
        req = {"cmd": "trend_page", "vars": vs, "mesh": self._trend_mesh()}
        dropped = []
        order = sorted(vs, key=lambda k: (k != "lidar_timing", -sizes[k], k))
        while order and len(json.dumps(req)) > self.TREND_MAX_PAYLOAD:
            k = order.pop(0)
            del vs[k]
            dropped.append(k)
        if len(json.dumps(req)) > self.TREND_MAX_PAYLOAD:
            req["mesh"] = None
            dropped.append("the mesh")
        return req, dropped

    desc_LIDAR_TREND = (
        "Make the LiDAR trend page on the helper (trend.html in its data"
        " folder): the saved lidar_*/fl_* values over time, the pre-flight"
        " module temperature and coverage, the print checks, the active"
        " mesh")

    def cmd_LIDAR_TREND(self, gcmd):
        if not self.service:
            raise gcmd.error("LIDAR_TREND: no LiDAR service ([lidar]"
                             " service:)")
        req, dropped = self._trend_payload()
        r = self._svc(req, self.TREND_PAGE_TIMEOUT)
        gcmd.respond_info("LiDAR trend page: %s (%s snapshots)%s" % (
            r.get("path") or "written", r.get("snapshots", "?"),
            "" if not dropped else "; left out (over %d kB): %s" % (
                self.TREND_MAX_PAYLOAD // 1024, ", ".join(dropped))))

    def _preflight_run(self, gcmd, res):
        """The checks in order; the first failure's reason, None when all
        passed. Fills res["temp"], res["coverage"], res["skipped"]."""
        err = self.printer.command_error
        if self.service:
            try:
                self._svc({"cmd": "ping"}, 3.0)
            except err as e:
                return "service: %s" % (e,)
        try:
            info = self._driver_msg({"control": "get_module_info"}, 5.0)
        except err as e:
            return "module: %s" % (e,)
        if not isinstance(info, dict) or info.get("code") != 0:
            return "module: info code %s" % (
                info.get("code") if isinstance(info, dict) else None,)
        temp = info.get("temp", info.get("temperature"))
        if isinstance(temp, bool) or not isinstance(temp, (int, float)):
            return "module temperature unknown (%r)" % (temp,)
        res["temp"] = float(temp)
        lo, hi = self.PREFLIGHT_TEMP
        limit = info.get("over_temp_c")
        if isinstance(limit, (int, float)) and not isinstance(limit, bool):
            # the module's own limit (lidar-direct.py 0.7.0: 75 C)
            hi = min(hi, float(limit))
        if not lo <= temp <= hi:
            return "module temperature %.1fC outside %.0f-%.0fC" % (
                temp, lo, hi)
        warn = self._module_check(info)
        if warn:
            # a warning, not a failure: the scans still work
            res["module_changed"] = True
            gcmd.respond_info("LiDAR pre-flight: " + warn)
        toolhead = self.printer.lookup_object("toolhead")
        st = toolhead.get_status(self.reactor.monotonic())
        if "xyz" not in st.get("homed_axes", ""):
            return None
        return self._preflight_at_height(gcmd, res)

    def _preflight_at_height(self, gcmd, res):
        """Homed: the laser over the zero reference (without one: the
        centre of the laser's area) at scan_z, self test, coverage at the
        job's exposure."""
        err = self.printer.command_error
        toolhead = self.printer.lookup_object("toolhead")
        bm = self.printer.lookup_object("bed_mesh", None)
        ref = getattr(getattr(bm, "bmc", None), "zero_ref_pos", None)
        z = self.scan_z
        xo, yo = self._xo(z), self._yo(z)
        pos = self._gcode_position()
        try:
            if not ref:
                ref = self._area_centre(gcmd, z)
            # laser coordinates with the nozzle at z (_check_reach)
            self._check_reach(gcmd, [(pos[0] + xo, pos[1] + yo,
                                      ref[0], ref[1])], z)
        except err as e:
            # a refused move is skipped: not a fault of the LiDAR
            res["skipped"] = str(e)
            return None
        xy = "G0 X%.3f Y%.3f F%.0f" % (ref[0] - xo, ref[1] - yo,
                                        self.speed * 60.0)
        zm = "G0 Z%.3f F600" % (z,)
        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_lidar_preflight")
        try:
            # up first, down last: never low across the plate
            self.gcode.run_script_from_command(
                "G90\n%s\n%s" % ((zm, xy) if pos[2] < z else (xy, zm)))
            toolhead.wait_moves()
            try:
                t = self._driver_msg({"control": "self_test"}, 15.0)
            except err as e:
                return "self test: %s" % (e,)
            code = t.get("self_test") if isinstance(t, dict) else None
            if code != 0:
                return "self test code %s" % (code,)
            if not self.service:
                return None        # the exposure is measured by the service
            try:
                ae = self._job_exposure()
            except err as e:
                return "coverage: %s" % (e,)
            pts = (ae or {}).get("points")
            if isinstance(pts, bool) or not isinstance(pts, (int, float)):
                return "coverage unknown (points %r)" % (pts,)
            res["coverage"] = float(pts) / FULL_LINE
            if res["coverage"] < self.PREFLIGHT_COVERAGE:
                return "coverage %.2f below %.2f of the line" % (
                    res["coverage"], self.PREFLIGHT_COVERAGE)
            return None
        finally:
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_lidar_preflight")

    # ------------------------------------------------------- plate check
    PLATE_THRESHOLD = 0.10            # mm above the plate's line
    PLATE_THRESHOLD_RANGE = (0.03, 1.0)
    PLATE_REFL_KEEP = 0.7             # weight of the learned exposure (log)
    PLATE_MAX_NAMES = 64
    PLATE_SPEC = (("rows", lidar_checks.NUMBER), ("debris", list))

    def _note_scan(self, name):
        """Remember a scan the service began in this job (the plate check
        asks for this job's own scans). Never raises."""
        try:
            key = self._job_key()
            ps = getattr(self, "plate_scans", None)
            if not ps or ps.get("key") != key:
                ps = self.plate_scans = {"key": key, "names": []}
            if name not in ps["names"]:
                ps["names"].append(name)
                del ps["names"][:-self.PLATE_MAX_NAMES]
        except Exception:
            logging.exception("lidar: noting scan %s", name)

    def _in_print(self):
        st = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())
        return st.get("state") in ("printing", "paused")

    def _plate_scan_names(self):
        """The scans noted for this job: in a print only the print's own
        (an earlier print's would be another plate's state); outside one,
        the last command's."""
        ps = getattr(self, "plate_scans", None)
        if not ps or not ps.get("names"):
            return []
        if self._in_print() and ps.get("key") != self._job_key():
            return []
        return list(ps["names"])

    @staticmethod
    def _safe_job(key):
        """A job key as a service file-name value (lidar_checks.safe_name)."""
        s = re.sub(r"[^A-Za-z0-9_-]", "_", str(key))[:100]
        return s or "none"

    @staticmethod
    def _compact_repr(table):
        """A dict for SAVE_VARIABLE VALUE="...": repr without the spaces
        between items (keys keep theirs; shlex keeps the quoted value)."""
        return "{%s}" % (",".join("%r:%r" % (k, v) for k, v in
                                  sorted(table.items())),)

    def _plate_exposure(self):
        """The laser exposure measured for this job, or None."""
        job = getattr(self, "exposure_job", None)
        if not job or job.get("key") != self._job_key():
            return None
        e = job.get("exposure")
        return float(e) if lidar_checks._num(e) and e > 0 else None

    desc_LIDAR_PLATE_CHECK = (
        "Debris on the plate from this job's LiDAR mesh and bare-plate scans"
        " (THRESHOLD=0.10 mm): pauses a print when something lies there,"
        " says when the plate looks different (PLATE=); ABORT=1 (START_PRINT):"
        " debris stops with an error instead of a pause; otherwise never"
        " fails; sets lidar.plate_clear")

    def cmd_LIDAR_PLATE_CHECK(self, gcmd):
        # never raises (START_PRINT goes on; the status says what happened),
        # except ABORT=1 with debris found: a PAUSE from inside START_PRINT
        # only takes effect after the rest of START_PRINT (heating, purge)
        # has run, so START_PRINT is stopped with an error instead
        self.plate_clear = None
        abort = None
        try:
            abort = self._plate_check(gcmd)
        except Exception as e:
            logging.exception("LIDAR_PLATE_CHECK")
            self.plate_clear = None
            try:
                gcmd.respond_info("Plate check: failed (%s), skipped" % (e,))
            except Exception:
                logging.exception("LIDAR_PLATE_CHECK: console")
        if abort:
            raise self.printer.command_error(abort)

    def _plate_check(self, gcmd):
        """The check; with ABORT=1 and debris found, the error message that
        stops START_PRINT (no pause), else None."""
        abort = None
        thr = self._job_param(gcmd, "THRESHOLD", float)
        if thr is None:
            thr = self.PLATE_THRESHOLD
        lo, hi = self.PLATE_THRESHOLD_RANGE
        thr = round(min(hi, max(lo, thr)), 3)
        plate = (self._job_param(gcmd, "PLATE") or self._job_plate()).replace(
            '"', "")
        if not self.service:
            gcmd.respond_info("Plate check: no LiDAR service, skipped")
            return
        if self._preflight_blocked():
            msg = "Plate check: skipped, the LiDAR pre-flight failed (%s)" % (
                (self.preflight or {}).get("reason") or "?",)
            gcmd.respond_info(msg)
            self._report("plate", msg)
            return
        names = self._plate_scan_names()
        nodata = "Plate check: no LiDAR scans in this job"
        if not names:
            gcmd.respond_info(nodata)
            self._report("plate", nodata)
            return
        try:
            rep = self._svc_checked(
                {"cmd": "plate_check", "job": self._safe_job(self._job_key()),
                 "scans": names, "threshold": thr}, self.PLATE_SPEC, 60.0)
        except self.printer.command_error as e:
            msg = "Plate check: %s, skipped" % (e,)
            gcmd.respond_info(msg)
            self._report("plate", msg)
            return
        rows = rep["rows"]
        if rows <= 0:
            gcmd.respond_info(nodata)
            self._report("plate", nodata)
            return
        debris = [(float(d[0]), float(d[1]), float(d[2]))
                  for d in rep["debris"]
                  if isinstance(d, (list, tuple)) and len(d) >= 3
                  and all(lidar_checks._num(v) for v in d[:3])]
        worst = max(debris, key=lambda d: d[2]) if debris else None
        exposure = self._plate_exposure()
        table = self._saved().get("lidar_plate_refl")
        table = dict(table) if isinstance(table, dict) else {}
        learned = table.get(plate)
        if not (lidar_checks._num(learned) and learned > 0):
            learned = None
        mismatch = lidar_checks.plate_mismatch(exposure, learned)
        if worst is not None:
            self.plate_clear = False
            msg = ("Plate check: something on the plate at X%.0f Y%.0f"
                   " (+%.2fmm) - clear it and resume" % worst)
            if str(gcmd.get("ABORT", "0")).strip() == "1":
                abort = ("Plate check: something on the plate at X%.0f"
                         " Y%.0f (+%.2fmm) - START_PRINT stopped, heaters"
                         " off; clear the plate and start the print"
                         " again" % worst)
                msg = abort
                self._notify(msg, "warn")
            else:
                self._notify(msg, "warn")
                self._fl_pause(gcmd, msg)
        else:
            self.plate_clear = True
            msg = "Plate check: clear (%d rows, threshold %.2fmm)" % (
                rows, thr)
            gcmd.respond_info(msg)
        if mismatch:
            gcmd.respond_info(
                "Plate check: the laser needed exposure %.0f here, plate"
                " '%s' usually needs %.0f - a different plate on the bed?"
                " (the slicer's plate type / LIDAR_PLATE)" % (
                    exposure, plate, learned))
        elif self.plate_clear and exposure is not None:
            if learned is None:
                new = exposure
            else:
                k = self.PLATE_REFL_KEEP
                new = math.exp(k * math.log(learned)
                               + (1.0 - k) * math.log(exposure))
            table[plate] = round(new, 1)
            self.gcode.run_script_from_command(
                'SAVE_VARIABLE VARIABLE=lidar_plate_refl VALUE="%s"' % (
                    self._compact_repr(table),))
        rec = {"date": time.strftime("%Y-%m-%d %H:%M:%S"), "plate": plate,
               "clear": self.plate_clear, "rows": rows, "threshold": thr,
               "debris": len(debris),
               "worst": None if worst is None
               else [round(v, 3) for v in worst],
               "exposure": exposure, "learned": learned,
               "mismatch": mismatch}
        self._trend_log("plate", rec)
        self._report("plate", msg, clear=self.plate_clear,
                     debris=len(debris), mismatch=mismatch)
        return abort

    # ------------------------------------------------------------ LiDAR soak
    # parameters (and their defaults): s between checks, mm a check may
    # move, checks in a row under it, most checks
    SOAK_VARS = (("INTERVAL", "interval", 40.0),
                 ("THRESHOLD", "threshold", 0.012),
                 ("SETTLED", "settled_needed", 2),
                 ("MAX_CHECKS", "max_checks", 18))
    SOAK_FRAMES = 5                  # frames per spot and check
    SOAK_INSET = (15.0, 10.0)        # mesh-area corners, inset X / Y (mm)

    def _soak_settings(self, gcmd):
        out = {}
        for param, k, default in self.SOAK_VARS:
            v = self._job_param(gcmd, param, float)
            if v is None or not v > 0:
                v = default
            out[k] = type(default)(v)
            if not out[k] > 0:
                out[k] = default
        out["max_checks"] = min(out["max_checks"], 60)
        out["interval"] = min(out["interval"], 600.0)
        return out

    def _soak_spots(self, gcmd):
        """The laser spots (bed X, Y): SPOTS="x,y;x,y;..." (the first one
        the Z home spot), else [bed_mesh] zero_reference_position (where Z
        is homed and touched; without one the centre of the laser's area)
        and the corners of the mesh area ([bed_mesh] mesh_min/mesh_max, else
        the laser's area) inset SOAK_INSET (front-left, front-right,
        back-right, back-left). ValueError when there are none."""
        raw = self._job_param(gcmd, "SPOTS")
        if raw is not None:
            spots = []
            for part in raw.split(";"):
                if not part.strip():
                    continue
                xy = [float(v) for v in part.split(",")]
                if len(xy) != 2 or not all(math.isfinite(v) for v in xy):
                    raise ValueError("bad SPOTS entry %r" % (part,))
                spots.append((xy[0], xy[1]))
            if not spots:
                raise ValueError("SPOTS is empty")
            return spots
        err = self.printer.command_error
        bm = self.printer.lookup_object("bed_mesh", None)
        bmc = getattr(bm, "bmc", None)
        ref = getattr(bmc, "zero_ref_pos", None)
        cfg = getattr(bmc, "orig_config", None) or {}
        try:
            (x0, y0), (x1, y1) = [[float(v) for v in cfg[k]][:2]
                                  for k in ("mesh_min", "mesh_max")]
        except (KeyError, TypeError, ValueError):
            x0 = y0 = x1 = y1 = None
        if not ref or x0 is None:
            try:
                ax0, ax1, ay0, ay1 = self._area_or_error(gcmd, self.scan_z)
            except err as e:
                raise ValueError(str(e))
            if x0 is None:
                x0, x1, y0, y1 = ax0, ax1, ay0, ay1
            if not ref:
                ref = ((ax0 + ax1) / 2.0, (ay0 + ay1) / 2.0)
        home = (round(float(ref[0]), 3), round(float(ref[1]), 3))
        ix, iy = self.SOAK_INSET
        x0, x1, y0, y1 = x0 + ix, x1 - ix, y0 + iy, y1 - iy
        return [home, (x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def _soak_route(self, gcmd, spots, z):
        """The spots the laser can visit at nozzle height z, every move
        (from where the toolhead is, between the spots and back to the
        home spot for the next check) passed by _check_reach; a refused
        corner is left out. ValueError when the home spot is refused or no
        corner is left."""
        err = self.printer.command_error
        xo, yo = self._xo(z), self._yo(z)
        pos = self._gcode_position()
        home = spots[0]
        try:
            self._check_reach(gcmd, [(pos[0] + xo, pos[1] + yo,
                                      home[0], home[1])], z)
        except err as e:
            raise ValueError("home spot refused: %s" % (e,))
        route = [home]
        for s in spots[1:]:
            try:
                self._check_reach(gcmd, [(route[-1][0], route[-1][1],
                                          s[0], s[1])], z)
            except err as e:
                gcmd.respond_info("LiDAR soak: spot X%.0f Y%.0f skipped (%s)"
                                  % (s[0], s[1], e))
                continue
            route.append(s)
        # back to the home spot for the next check
        while len(route) > 1:
            try:
                self._check_reach(gcmd, [(route[-1][0], route[-1][1],
                                          home[0], home[1])], z)
                break
            except err as e:
                s = route.pop()
                gcmd.respond_info("LiDAR soak: spot X%.0f Y%.0f skipped (%s)"
                                  % (s[0], s[1], e))
        if len(route) < 2:
            raise ValueError("no corner the laser can reach")
        return route

    def _soak_frame(self):
        """Median distance (um) of one frame, or None (no points)."""
        return self._median_dist(
            self._call_raw({"control": "get_point_cloud"})[0])

    def _soak_check(self, route, z):
        """One check: the laser on, SOAK_FRAMES frames at each spot (only
        their medians are kept), the laser off. -> [mm or None]."""
        toolhead = self.printer.lookup_object("toolhead")
        xo, yo = self._xo(z), self._yo(z)
        f = self.speed * 60.0
        out = []
        try:
            self._laser(True)
            for x, y in route:
                self.gcode.run_script_from_command(
                    "G0 X%.3f Y%.3f F%.0f" % (x - xo, y - yo, f))
                toolhead.wait_moves()
                self.reactor.pause(self.reactor.monotonic() + self.settle)
                d = [self._soak_frame() for i in range(self.SOAK_FRAMES)]
                d = [v for v in d if v is not None]
                out.append(round(median(d) * 0.001, 5) if d else None)
        finally:
            self._laser(False)
        if out[0] is None:
            raise self.printer.command_error(
                "LiDAR: no points at the home spot")
        return out

    desc_LIDAR_SOAK = (
        "Bed soak with the LiDAR: the Z home spot and the mesh-area corners"
        " every 40 s until the bed stops moving (BED_TEMP= heats first,"
        " SPOTS=\"x,y;...\", INTERVAL= THRESHOLD= SETTLED= MAX_CHECKS=);"
        " when the LiDAR can't, soak_fallback_gcode runs (FALLBACK=0: only"
        " lidar.soak_failed is set); never fails")

    def cmd_LIDAR_SOAK(self, gcmd):
        # never raises: a LiDAR failure becomes [lidar] soak_fallback_gcode
        # (your own soak, e.g. with the probe), or only soak_failed with
        # FALLBACK=0 or without one. The fallback must not be the macro
        # that runs LIDAR_SOAK: Klipper refuses a macro calling itself
        self.soak_failed = None
        fallback = str(gcmd.get("FALLBACK", "1")).strip() != "0" \
            and self.soak_fallback
        try:
            reason = self._soak(gcmd)
        except Exception as e:
            logging.exception("LIDAR_SOAK")
            reason = "error: %s" % (e,)
        self.soak_failed = reason is not None
        if reason is None:
            return
        if self.printer.is_shutdown():
            logging.info("LIDAR_SOAK: %s (printer shut down)", reason)
            return
        try:
            gcmd.respond_info("LiDAR soak: %s - %s" % (
                reason, "%s runs instead" % (self.soak_fallback,) if fallback
                else "no soak (lidar.soak_failed)"))
            self._notify("LiDAR soak: %s%s" % (
                reason, " - fallback soak" if fallback else ""), "warn")
            self._trend_log("soak", {
                "date": time.strftime("%Y-%m-%d %H:%M:%S"),
                "method": "fallback" if fallback else "none",
                "reason": reason})
            if fallback:
                self.gcode.run_script_from_command(fallback)
        except Exception as e:
            logging.exception("LIDAR_SOAK: fallback soak")
            try:
                gcmd.respond_info("LiDAR soak: the fallback soak failed too"
                                  " (%s)" % (e,))
            except Exception:
                logging.exception("LIDAR_SOAK: console")

    def _soak(self, gcmd):
        """The soak; None when done (settled or not settled), else why the
        fallback soak has to run."""
        bed = self._job_param(gcmd, "BED_TEMP", float)
        if bed is not None and bed > 0:
            self.gcode.run_script_from_command("M190 S%.0f" % (bed,))
        if self._preflight_blocked():
            return "the LiDAR pre-flight failed (%s)" % (
                (self.preflight or {}).get("reason") or "?",)
        cfg = self._soak_settings(gcmd)
        try:
            spots = self._soak_spots(gcmd)
        except ValueError as e:
            return str(e)
        z = self.scan_z
        try:
            route = self._soak_route(gcmd, spots, z)
        except ValueError as e:
            return str(e)
        self._soak_last_spots = list(route)
        gcmd.respond_info(
            "LiDAR soak: watching %d spots (the Z home spot and %d corners),"
            " a check every %.0f s until it moved less than %.3f mm %d"
            " times in a row (at most %d checks)" % (
                len(route), len(route) - 1, cfg["interval"],
                cfg["threshold"], cfg["settled_needed"], cfg["max_checks"]))
        toolhead = self.printer.lookup_object("toolhead")
        xo, yo = self._xo(z), self._yo(z)
        home = route[0]
        zm = "G0 Z%.3f F600" % (z,)
        xy = "G0 X%.3f Y%.3f F%.0f" % (home[0] - xo, home[1] - yo,
                                        self.speed * 60.0)
        pos = toolhead.get_position()
        history, prev, n, settled, change = [], None, 0, False, None
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=_lidar_soak")
        try:
            # up first, down last: never low across the plate
            self.gcode.run_script_from_command(
                "G90\n%s\n%s" % ((zm, xy) if pos[2] < z else (xy, zm)))
            for n in range(1, cfg["max_checks"] + 1):
                if n > 1:
                    self.reactor.pause(self.reactor.monotonic()
                                       + cfg["interval"])
                    if self.printer.is_shutdown():
                        logging.info("LIDAR_SOAK: printer shut down")
                        return None
                cur = self._soak_check(route, z)
                temp = self._module_temp()
                change = lidar_checks.soak_change(prev, cur)
                if prev is not None:
                    history.append(change)
                prev = cur
                self._trend_log("soak", {
                    "date": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "method": "lidar", "check": n, "change": change,
                    "readings": cur, "module_c": temp,
                    "spots": [list(s) for s in route]})
                gcmd.respond_info(
                    "LiDAR soak: check %d: %s (module %s)" % (
                        n, "first readings" if change is None and n == 1
                        else "no spot to compare" if change is None
                        else "largest change %.4f mm" % (change,),
                        "n/a" if temp is None else "%.1fC" % (temp,)))
                if lidar_checks.soak_settled(history, cfg["threshold"],
                                             cfg["settled_needed"]):
                    settled = True
                    break
        finally:
            # (each check switches the laser off in its own finally; after
            # a shutdown no command runs)
            if not self.printer.is_shutdown():
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=_lidar_soak")
        # (the bed moved while it soaked: home Z after it, the caller's job)
        if settled:
            msg = "LiDAR soak: settled after %d checks (largest change" \
                " %.4f mm)" % (n, change)
        else:
            msg = "LiDAR soak: not settled after %d checks" % (n,)
            self._notify(msg, "warn")
        gcmd.respond_info(msg)
        self._report("soak", msg, method="lidar", checks=n, settled=settled)
        return None

    # ------------------------------------------------- purge patch check
    # the macro that prints the patch (lidar.example.cfg): X= Y= (front-left
    # corner) W= D= (mm) HEIGHT= (layer), its prime line PURGE_PRIME_GAP mm
    # in front of it
    PURGE_PATCH_MACRO = "_LIDAR_PURGE_PATCH"
    PURGE_W, PURGE_D = 20.0, 12.0      # mm, the patch
    PURGE_MARGIN = 8.0                 # mm from the print area
    PURGE_SCAN_PAD = 8.0               # mm of bare plate before/after it
    PURGE_STEP = 1.0                   # mm between scan rows
    PURGE_REACH_MARGIN = 1.0           # mm inside the travel limits
    PURGE_PRIME_GAP = 3.0              # mm: the patch's prime line in front
    PURGE_SPEC = (("median_raw", (int, float, type(None))),
                  ("coverage", (int, float, type(None))))

    desc_LIDAR_PURGE_CHECK = (
        "Print a 20x12 mm purge patch beside the print (PRINT_MIN=x,y"
        " PRINT_MAX=x,y) and measure its thickness with the LiDAR: says how"
        " far the Z offset is off (HEIGHT= sliced, else the job's first"
        " layer); APPLY=1 also corrects it (+-0.05 mm, this print only);"
        " FALLBACK=\"...\" (your line purge) runs when the patch can't;"
        " never fails")

    def cmd_LIDAR_PURGE_CHECK(self, gcmd):
        # never raises: before the patch is printed a problem becomes the
        # FALLBACK= G-code (the line purge); after it, only the check is lost
        state = {"patched": False}
        try:
            reason = self._purge_check(gcmd, state)
        except Exception as e:
            logging.exception("LIDAR_PURGE_CHECK")
            reason = "error: %s" % (e,)
        if reason is None:
            return
        if state["patched"]:
            msg = ("Purge patch printed; purge check failed (%s), Z offset"
                   " unchanged" % (reason,))
            try:
                gcmd.respond_info(msg)
            except Exception:
                logging.exception("LIDAR_PURGE_CHECK: console")
            self._trend_log("purge", {
                "date": time.strftime("%Y-%m-%d %H:%M:%S"),
                "method": "patch", "error": str(reason)[:200]})
            self._report("purge", msg, result="failed")
            return
        if self.printer.is_shutdown():
            logging.info("LIDAR_PURGE_CHECK: %s (printer shut down)", reason)
            return
        cmd = (gcmd.get("FALLBACK", "") or "").strip()
        try:
            if not cmd:
                gcmd.respond_info("Purge check: %s - no purge (no FALLBACK=)"
                                  % (reason,))
                self._report("purge", "no purge: %s" % (reason,),
                             result="none")
                return
            gcmd.respond_info("Purge check: %s - %s runs instead"
                              % (reason, cmd))
            self._report("purge", "line purge: %s" % (reason,),
                         result="line")
            self.gcode.run_script_from_command(cmd)
        except Exception as e:
            logging.exception("LIDAR_PURGE_CHECK: line purge")
            try:
                gcmd.respond_info("Purge check: the line purge failed too"
                                  " (%s)" % (e,))
            except Exception:
                logging.exception("LIDAR_PURGE_CHECK: console")

    def _purge_reach(self, z):
        """(xmin, xmax, ymin, ymax) of bed positions both the nozzle and the
        laser (at nozzle height z) reach, PURGE_REACH_MARGIN inside; the
        laser also PURGE_SCAN_PAD beyond the patch in Y, the nozzle also
        the patch macro's prime line PURGE_PRIME_GAP in front of it."""
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        xo, yo = self._xo(z), self._yo(z)
        m, pad = self.PURGE_REACH_MARGIN, self.PURGE_SCAN_PAD
        return (max(lo[0], lo[0] + xo) + m, min(hi[0], hi[0] + xo) - m,
                max(lo[1] + self.PURGE_PRIME_GAP, lo[1] + yo + pad) + m,
                min(hi[1], hi[1] + yo - pad) - m)

    def _purge_check(self, gcmd, state):
        """The check; None when done (whatever it found), else why it could
        not go on. state["patched"] turns True once the patch macro ran."""
        err = self.printer.command_error
        apply = self._job_param(gcmd, "APPLY", int) == 1
        height = self._job_param(gcmd, "HEIGHT", float)
        if height is None:
            height = self._job().get("height")
        if not self.service:
            return "no LiDAR service"
        if self.printer.lookup_object(
                "gcode_macro " + self.PURGE_PATCH_MACRO, None) is None:
            return "no %s macro" % (self.PURGE_PATCH_MACRO,)
        if self._preflight_blocked():
            return "the LiDAR pre-flight failed (%s)" % (
                (self.preflight or {}).get("reason") or "?",)
        if not lidar_checks._num(height) or not 0.04 < height <= 1.0:
            return "no first layer height (HEIGHT=)"
        area = print_area(self._job_param(gcmd, "PRINT_MIN") or "",
                          self._job_param(gcmd, "PRINT_MAX") or "")
        if area is None:
            return "no print area (PRINT_MIN= PRINT_MAX=)"
        z = self.scan_z + height
        w, d = self.PURGE_W, self.PURGE_D
        xy = lidar_checks.purge_patch_xy(area[:2], area[2:],
                                         self._purge_reach(z), w, d,
                                         self.PURGE_MARGIN)
        if xy is None:
            return "no room for the patch beside the print"
        px, py = xy
        sx = px + w / 2.0                          # the strip (laser X)
        sy0, sy1 = py - self.PURGE_SCAN_PAD, py + d + self.PURGE_SCAN_PAD
        xo, yo = self._xo(z), self._yo(z)
        pos = self._gcode_position()
        try:
            # the patch itself and its prime line in front (nozzle), then
            # the scan strip and the moves to it (laser coordinates at z)
            g = self.PURGE_PRIME_GAP
            self._check_reach(gcmd, [(px, py - g, px + w, py - g),
                                     (px + w, py - g, px + w, py),
                                     (px, py, px + w, py),
                                     (px + w, py, px + w, py + d),
                                     (px + w, py + d, px, py + d),
                                     (px, py + d, px, py)])
            self._check_reach(gcmd, [
                (pos[0] + xo, pos[1] + yo, sx, sy0), (sx, sy0, sx, sy1),
                (px + w / 2.0 + xo, py + d / 2.0 + yo, sx, sy0)], z)
        except err as e:
            return "patch refused (%s)" % (e,)
        gcmd.respond_info(
            "Purge check: patch %.0fx%.0f mm at X%.1f Y%.1f, %.3f mm" % (
                w, d, px, py, height))
        z_before = self._purge_scan("purge_b00", sx, sy0, sy1, z)
        state["patched"] = True
        self.gcode.run_script_from_command(
            "%s X=%.3f Y=%.3f W=%.0f D=%.0f HEIGHT=%.3f" % (
                self.PURGE_PATCH_MACRO, px, py, w, d, height))
        z_after = self._purge_scan("purge_a00", sx, sy0, sy1, z)
        job = self._job()
        key = self._fl_key({"filament_name": job.get("filament_name"),
                            "filament": job.get("filament_type")})
        plan = {"before": "purge_b00", "after": "purge_a00",
                "z_before": z_before, "z_after": z_after, "height": height}
        ramp = self._fl_ramp_for(key)
        if ramp is not None:
            plan["line_ramp"] = ramp
        rep = self._svc_checked(
            {"cmd": "purge_analyze", "job": self._safe_job(self._job_key()),
             "patch": [px, py, w, d], "plan": plan}, self.PURGE_SPEC, 60.0)
        plate = self._job_plate()
        # the bias table is kept under the LIDAR_PLATE name (FIRST_LAYER_BIAS,
        # as _fl_analyze reads it), not the slicer's plate type
        bias = self._fl_bias_for(self._saved().get("lidar_plate"), key) or 0.0
        cov = rep["coverage"]
        adj, t = lidar_checks.purge_offset(rep["median_raw"], height, bias)
        rec = {"date": time.strftime("%Y-%m-%d %H:%M:%S"), "method": "patch",
               "plate": plate, "filament": key, "height": height,
               "patch": [round(px, 2), round(py, 2), w, d],
               "measured": rep["median_raw"], "bias": bias,
               "thickness": t, "coverage": cov, "adjust": adj,
               "applied": False}
        if t is None:
            msg = "Purge check: no measurement (%s), Z offset unchanged" % (
                rep.get("reason") or "no printed cells",)
        elif adj is None:
            msg = ("Purge check: patch %.3fmm for %.3fmm sliced - too far"
                   " off to be the Z offset, unchanged" % (t, height))
            self._notify(msg, "warn")
        else:
            msg = "Purge check: patch %.3fmm for %.3fmm sliced%s, " % (
                t, height, "" if cov is None
                else " (%.0f %% covered)" % (cov * 100.0,))
            if apply:
                if abs(adj) >= 0.0005:
                    self.gcode.run_script_from_command(
                        "SET_GCODE_OFFSET Z_ADJUST=%.3f" % (adj,))
                rec["applied"] = True
                msg += "Z adjusted by %+.3f (this print)" % (adj,)
            else:
                msg += "would adjust Z by %+.3f (APPLY=1)" % (adj,)
        gcmd.respond_info(msg)
        self._trend_log("purge", rec)
        self._report("purge", msg, adjust=adj, applied=rec["applied"])
        return None

    def _purge_scan(self, name, x, y0, y1, z):
        """One strip of the purge check, bed mesh off (the toolhead frame,
        as the first-layer check); its toolhead Z (commanded + G-code
        offset). The scan switches the laser off on every path."""
        bm = self.printer.lookup_object("bed_mesh", None)
        mesh = bm.get_mesh() if bm is not None else None
        if bm is not None:
            bm.set_mesh(None)
        try:
            self._scan_dwell(name, x, y0, y1, self.PURGE_STEP, z)
        finally:
            if bm is not None:
                bm.set_mesh(mesh)
        return round(z + self._fl_z_offset(), 5)

    # ------------------------------------------------ mid-print layer check
    LAYER_EDGE = 2.0          # mm off each Y end of an object
    LAYER_STEP = 3.0          # mm between scan rows
    LAYER_MIN_ROWS = 5        # rows an object's strip needs
    LAYER_ROW_S = 0.4         # s a row costs
    LAYER_MAX_S = 60.0        # s the print may stand still for the check
    LAYER_SPEC = (("objects", list),)
    LAYER_OBJECT_SPEC = (("name", str), ("verdict", str),
                         ("median", (int, float, type(None))))

    desc_LIDAR_LAYER_CHECK = (
        "In a print: scan the printed top of every object with the LiDAR"
        " (one strip each, at most 60 s) and report objects more than"
        " 0.5 mm low or 0.3 mm high (LAYER= for the log); report only,"
        " never fails")

    def cmd_LIDAR_LAYER_CHECK(self, gcmd):
        # never raises and only reports: the print goes on whatever happens
        try:
            self._layer_check(gcmd)
        except Exception as e:
            logging.exception("LIDAR_LAYER_CHECK")
            try:
                gcmd.respond_info("Layer check: failed (%s)" % (e,))
            except Exception:
                logging.exception("LIDAR_LAYER_CHECK: console")

    def _layer_objects(self):
        """The objects to check: [(name, (xmin, ymin, xmax, ymax))] of the
        ones exclude_object has not excluded, with a polygon."""
        objs, excluded = self._fl_status()
        out = []
        for o in objs:
            if not isinstance(o, dict):
                continue
            name = o.get("name")
            if name is None or str(name).upper() in excluded:
                continue
            poly = o.get("polygon") or []
            try:
                pts = [(float(p[0]), float(p[1])) for p in poly]
            except (TypeError, ValueError, IndexError):
                continue
            if len(pts) < 3 or not all(lidar_checks._num(c) for p in pts
                                       for c in p):
                continue
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            out.append((str(name), (min(xs), min(ys), max(xs), max(ys))))
        return out

    def _layer_plan(self, gcmd, objs, z, start_xy):
        """The strips: ([(name, cx, y0, y1, rows)], skipped [(name, why)]).
        One strip along Y through each object's centre X, LAYER_EDGE in
        from its Y ends, rows LAYER_STEP apart, at most LAYER_MAX_S of rows
        in all; each strip and the move to it pass _check_reach."""
        err = self.printer.command_error
        budget = int(round(self.LAYER_MAX_S / self.LAYER_ROW_S))
        plan, skipped, prev = [], [], start_xy
        for name, (x0, ya, x1, yb) in objs:
            cx = (x0 + x1) / 2.0
            y0 = ya + self.LAYER_EDGE
            n = int((yb - self.LAYER_EDGE - y0) / self.LAYER_STEP) \
                if yb - self.LAYER_EDGE > y0 else 0
            rows = n + 1
            if rows < self.LAYER_MIN_ROWS:
                skipped.append((name, "too small"))
                continue
            if rows > budget:
                skipped.append((name, "over the %.0f s budget"
                                % (self.LAYER_MAX_S,)))
                continue
            y1 = round(y0 + n * self.LAYER_STEP, 4)
            try:
                self._check_reach(gcmd, [(prev[0], prev[1], cx, y0),
                                         (cx, y0, cx, y1)], z)
            except err as e:
                skipped.append((name, "refused (%s)" % (e,)))
                continue
            plan.append((name, cx, y0, y1, rows))
            budget -= rows
            prev = (cx, y1)
        return plan, skipped

    def _layer_check(self, gcmd):
        st = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())
        if st.get("state") != "printing":
            gcmd.respond_info("Layer check: only during a print")
            return
        if not self.service:
            gcmd.respond_info("Layer check: no LiDAR service, skipped")
            return
        if self._preflight_blocked():
            gcmd.respond_info(
                "Layer check: skipped, the LiDAR pre-flight failed (%s)" % (
                    (self.preflight or {}).get("reason") or "?",))
            return
        zero = lidar_checks.zero_dist(self._saved().get("lidar_zero_log"))
        if zero is None:
            gcmd.respond_info("Layer check: no lidar_zero_log (run"
                              " LIDAR_TWIST_CALIBRATE)")
            return
        layer = self._job_param(gcmd, "LAYER", int)
        if layer is None:
            cur = (st.get("info") or {}).get("current_layer")
            layer = cur if isinstance(cur, int) and \
                not isinstance(cur, bool) else None
        objs = self._layer_objects()
        if not objs:
            gcmd.respond_info("Layer check: no objects to check"
                              " (exclude_object)")
            return
        gm = self.printer.lookup_object("gcode_move").get_status(
            self.reactor.monotonic())
        gpos, off = gm["gcode_position"], gm["homing_origin"][2]
        # the expected top is where the nozzle is now
        top = self.printer.lookup_object("toolhead").get_position()[2] - off
        z = gpos[2] + self.scan_z
        nozzle_z = z + off
        plan, skipped = self._layer_plan(
            gcmd, objs, z, (gpos[0] + self._xo(z), gpos[1] + self._yo(z)))
        for name, why in skipped:
            gcmd.respond_info("Layer check: %s skipped, %s" % (name, why))
        if not plan:
            gcmd.respond_info("Layer check: nothing to scan")
            self._layer_log(layer, top, [], skipped)
            return
        gcmd.respond_info(
            "Layer check%s: %d object(s), top Z%.2f, %d rows" % (
                "" if layer is None else " (layer %d)" % (layer,),
                len(plan), top, sum(p[4] for p in plan)))
        results, error = self._layer_scan(gcmd, plan, gpos, z, nozzle_z,
                                          zero, top)
        self._layer_report(gcmd, layer, top, results, skipped, error)

    def _layer_scan(self, gcmd, plan, gpos, z, nozzle_z, zero, top):
        """The strips and their analysis, one at a time (the service keeps
        few scans), retracted and with the bed mesh off; the print's
        state, position, mesh and extrusion are restored on every path and
        the laser is off. -> (results [{name, verdict, median}], error)."""
        run = self.gcode.run_script_from_command
        results, error = [], None
        t0 = self.reactor.monotonic()
        run("SAVE_GCODE_STATE NAME=_lidar_layer")
        bm = self.printer.lookup_object("bed_mesh", None)
        mesh, mesh_off, retracted = None, False, False
        try:
            run("G91\nG1 E-1 F2400\nG90")
            retracted = True
            if bm is not None:
                mesh = bm.get_mesh()
                bm.set_mesh(None)
                mesh_off = True
            job = self._safe_job(self._job_key())
            for i, (name, cx, y0, y1, rows) in enumerate(plan):
                scan = "layer_s%02d" % (i,)
                self._scan_dwell(scan, cx, y0, y1, self.LAYER_STEP, z)
                rep = self._svc_checked(
                    {"cmd": "layer_analyze", "job": job,
                     "objects": [{"name": name, "scan": scan}],
                     "nozzle_z": round(nozzle_z, 5), "zero": zero,
                     "top": round(top, 5)}, self.LAYER_SPEC, 60.0)
                try:
                    lidar_checks.check_each(rep["objects"],
                                            self.LAYER_OBJECT_SPEC, "objects")
                except lidar_checks.BadReply as e:
                    raise self.printer.command_error(
                        "LiDAR service: bad reply to layer_analyze: %s"
                        % (e,))
                got = [o for o in rep["objects"] if o["name"] == name]
                if not got:
                    raise self.printer.command_error(
                        "LiDAR service: bad reply to layer_analyze: no %s"
                        % (name,))
                results.append({"name": name, "verdict": got[0]["verdict"],
                                "median": got[0]["median"]})
        except Exception as e:
            if not isinstance(e, self.printer.command_error):
                logging.exception("LIDAR_LAYER_CHECK: scan")
            error = str(e) or type(e).__name__
        finally:
            down = self.printer.is_shutdown()
            if mesh_off:
                try:
                    bm.set_mesh(mesh)
                except Exception:
                    logging.exception("LIDAR_LAYER_CHECK: mesh back")
            try:
                self._laser(False)
            except Exception:
                logging.exception("LIDAR_LAYER_CHECK: laser off")
            if not down:
                # back over where the print stopped, still lifted, then
                # unretracted and down (RESTORE ... MOVE=1)
                steps = ["G90\nG0 X%.3f Y%.3f F%.0f" % (
                    gpos[0], gpos[1], self.speed * 60.0)]
                if retracted:
                    steps.append("G91\nG1 E1 F2400")
                steps.append("RESTORE_GCODE_STATE NAME=_lidar_layer MOVE=1")
                for s in steps:
                    try:
                        run(s)
                    except Exception:
                        logging.exception("LIDAR_LAYER_CHECK: %s",
                                          s.split("\n")[-1])
        gcmd.respond_info("Layer check: print paused %.0fs for the scan"
                          % (self.reactor.monotonic() - t0,))
        return results, error

    def _layer_report(self, gcmd, layer, top, results, skipped, error):
        """Console lines, the notify macro (warn) for low/high objects,
        the start report event and the trend record. Report only: no PAUSE,
        no EXCLUDE_OBJECT."""
        flagged = []
        for r in results:
            v, med = r["verdict"], r["median"]
            seen = "" if med is None else " (top %.2f mm, expected %.2f)" % (
                med, top)
            if v in ("low", "high"):
                flagged.append("%s %s%s" % (r["name"], v, seen))
                gcmd.respond_info("Layer check: %s is %s%s" % (
                    r["name"], v.upper(), seen))
            elif v == "no_data":
                gcmd.respond_info("Layer check: %s: no data" % (r["name"],))
            else:
                gcmd.respond_info("Layer check: %s %s%s" % (r["name"], v,
                                                            seen))
        if error is not None:
            gcmd.respond_info("Layer check: stopped (%s), the print goes on"
                              % (error,))
        if flagged:
            self._notify("Layer check%s: %s" % (
                "" if layer is None else " layer %d" % (layer,),
                "; ".join(flagged)), "warn")
        if results:
            try:
                sr = self.printer.lookup_object("start_report", None)
                if sr is not None:
                    sr.add_event("layer_check", {
                        "layer": layer,
                        "verdicts": dict((r["name"], r["verdict"])
                                         for r in results),
                        "skipped": [n for n, why in skipped]})
            except Exception:
                logging.exception("LIDAR_LAYER_CHECK: start report")
        self._layer_log(layer, top, results, skipped, error)

    def _layer_log(self, layer, top, results, skipped, error=None):
        rec = {"date": time.strftime("%Y-%m-%d %H:%M:%S"), "layer": layer,
               "top": round(top, 4), "objects": list(results),
               "skipped": [n for n, why in skipped]}
        if error is not None:
            rec["error"] = str(error)[:200]
        self._trend_log("layer", rec)

    desc_LIDAR_STATUS = ("Check that the LiDAR answers (firmware, module"
                         " temperature); SELFTEST=1 laser/light brightness"
                         " test, AMBIENT=1 points found with the laser off")

    @staticmethod
    def _selftest_hint(z, scan_z):
        """The self test reads the laser line's brightness where it is: far
        above the plate it says "weak" (Z20 weak, Z3 ok on a K1 Max)."""
        if z > scan_z + 3.0:
            return (" - the toolhead is at Z%.0f: run it at scan height Z%.0f"
                    " over the plate (from far away the laser reads weak)"
                    % (z, scan_z))
        return ""

    def cmd_LIDAR_STATUS(self, gcmd):
        r = self._driver_msg({"control": "get_laser_exposure"})
        try:
            info = self._driver_msg({"control": "get_module_info"})
        except Exception:
            info = {}
        if info.get("code") == 0:
            warn = self._module_check(info)
            try:     # the driver sends the 12 serial bytes as hex
                sn = bytes.fromhex(info.get("sn", "")).rstrip(b"\0").decode()
            except (ValueError, UnicodeDecodeError):
                sn = info.get("sn")
            info["sn"] = sn
            gcmd.respond_info(
                "LiDAR module: firmware %s, serial %s, %.1f C, stream mode"
                " %s" % (info.get("version"), info.get("sn"),
                         info.get("temp"), info.get("stream_mode")))
            limit = info.get("over_temp_c")
            if "laser_on" in info:
                # lidar-direct.py 0.7.0: the module's own state (0x55 01)
                gcmd.respond_info(
                    "LiDAR module state: status %s, laser %s, fill light %s,"
                    " over-temperature limit %s C" % (
                        info.get("status"),
                        "on" if info.get("laser_on") else "off",
                        "on" if info.get("light_on") else "off", limit))
            temp = info.get("temp")
            if isinstance(limit, (int, float)) and \
                    isinstance(temp, (int, float)) and temp >= limit - 5.0:
                gcmd.respond_info(
                    "LiDAR: the module is at %.1f C, %s its own %.0f C limit"
                    " (it still measures above it)" % (
                        temp, "over" if temp >= limit else "near", limit))
            if warn:
                gcmd.respond_info("LiDAR: " + warn)
            t = info.get("timings")
            if t:
                gcmd.respond_info(
                    "LiDAR module timing (last frame): sensor %d frames/s,"
                    " line finding %d ms, copy + line finding %d ms, last"
                    " point-cloud request waited %d ms" % (
                        t["fps"], t["alg_op_ms"], t["alg_ms"], t["wait_ms"]))
        if gcmd.get_int("SELFTEST", 0):
            t = self._driver_msg({"control": "self_test"}, 15.0)
            z = self.printer.lookup_object("toolhead").get_position()[2]
            gcmd.respond_info(
                "LiDAR self test: %s (laser %s, light %s, code %s)%s" % (
                    "ok" if t.get("self_test") == 0 else "FAILED",
                    "ok" if t.get("laser_ok") else "weak",
                    "ok" if t.get("light_ok") else "weak", t.get("self_test"),
                    "" if t.get("self_test") == 0
                    else self._selftest_hint(z, self.scan_z)))
        if gcmd.get_int("AMBIENT", 0):
            a = self._driver_msg({"control": "ambient_points"}, 15.0)
            pts = a.get("points") or []
            gcmd.respond_info(
                "LiDAR with the laser off: %s points per frame%s" % (
                    pts, "" if not any(pts) else " (room light read as a"
                    " line: these can replace real points where the laser is"
                    " weak, e.g. on dark filament)"))
        gcmd.respond_info(
            "LiDAR ok (FreeTheBeam %s): exposure %s, offset X%.2f Y%.2f"
            " at Z%.1f, per mm Z"
            " X%+.3f Y%+.3f (%s), x_dir %+d, %s, scans: %s" % (
                VERSION, r.get("exposure"), self.x_offset,
                self.y_offset, self.offset_z, self.x_per_z, self.y_per_z,
                self.offset_source, self.x_dir,
                "work done by the service on this printer (local)"
                if self.svc_local else
                "work done by the service at " + self.service
                if self.service else "work done on this printer",
                ", ".join(sorted(self.scans)) or "none"))
        for line in self._plate_report(self._saved().get("lidar_plate"),
                                       runs=False):
            gcmd.respond_info(line)

    offset_source = "config"

    def setup_report(self):
        """[(item, ok, text)]: what this printer's setup can do."""
        err = (self.printer.command_error, OSError)
        out = []
        msg = {"control": "get_laser_exposure"}
        try:
            r = (self._svc({"cmd": "middleware", "msg": msg})["reply"]
                 if self.service else self._call(msg))
            out.append(("driver", True, "answers (exposure %s)" % (
                r.get("result", {}).get("exposure"),)))
        except err as e:
            out.append(("driver", False, "no answer (%s)" % (e,)))
        measured = self.offset_source != "config"
        out.append(("offsets", measured, "X%.2f Y%.2f, %s" % (
            self.x_offset, self.y_offset, self.offset_source if measured
            else "from [lidar], not measured: LIDAR_OFFSET_CALIBRATION")))
        timing = (self._saved().get("lidar_timing") or {}).get(
            self._driver())
        out.append(("timing", bool(timing), "saved for the %s driver"
                    % (self._driver(),) if timing else
                    "not measured: LIDAR_TIMING (dwell scans need it)"))
        if not self.service:
            out.append(("service", False, "not set: meshes, the first-layer"
                        " check and dwell scans need it"))
        else:
            try:
                self._svc({"cmd": "ping"})
                out.append(("service", True, "answers at %s%s" % (
                    self.service, " (local mode on this printer: no camera"
                    " or flow-band calibrations)" if self.svc_local else "")))
            except err as e:
                out.append(("service", False, "%s: no answer (%s)"
                            % (self.service, e)))
        x0, x1, y0, y1 = self._laser_area(self.scan_z)
        if x1 - x0 < 1.0 or y1 - y0 < 1.0:
            out.append(("area", False, "the LiDAR reaches no part of the bed"
                        " (X%.1f-%.1f Y%.1f-%.1f): check x_offset/y_offset,"
                        " mesh_min/mesh_max" % (x0, x1, y0, y1)))
        else:
            fx = self._fine_x(self.scan_z)
            out.append(("area", True, "levels 1-3 X%.1f-%.1f Y%.1f-%.1f,"
                        " levels 4-5 X%.1f-%.1f (at Z%.1f)" % (
                            x0, x1, y0, y1, fx[0], fx[1], self.scan_z)))
        bm = self.printer.lookup_object("bed_mesh", None)
        ref = bm.bmc.zero_ref_pos if bm is not None else None
        if ref is None:
            out.append(("zero_ref", False, "no [bed_mesh]"
                        " zero_reference_position: LiDAR meshes are then"
                        " made relative to their median, not to where Z"
                        " is homed; set it to your Z homing / touch spot"))
        else:
            out.append(("zero_ref", True, "X%.1f Y%.1f (meshes are 0 there)"
                        % (ref[0], ref[1])))
        mode = self._touch_mode()

        class _G:
            error = self.printer.command_error
        try:
            self._touch_ready(_G())
            out.append(("touch", True, mode + (
                ": reference is the probe, less accurate than a nozzle"
                " touch" if mode == "probe" else "")))
        except self.printer.command_error as e:
            out.append(("touch", False, "%s: %s (LIDAR_TWIST_CALIBRATE,"
                        " LIDAR_GRID_CALIBRATE, level 5 and MESH_BENCHMARK"
                        " need it)" % (mode, e)))
        if self._camera_ok():
            out.append(("camera", True, "camera calibrations on (PA/flow"
                        " print, offset cross; flow experimental: a"
                        " benchmark unless FLOW_METHOD=IR|LIDAR)"))
        else:
            out.append(("camera", False, "camera calibrations off (%s):"
                        " LIDAR_PA_CALIBRATE and LIDAR_OFFSET_CALIBRATE use"
                        " the LiDAR alone" % (
                            "no helper service" if not self.service else
                            "the service runs on the printer"
                            " (service_local)" if self.svc_local else
                            "[lidar] camera: False" if self.x_dir < 0 else
                            "x_dir is not -1, the photo analysis assumes"
                            " the K1 Max mounting")))
        ko = self.printer.lookup_object("keep_out", None)
        sk = self.printer.lookup_object("skew_correction", None)
        out.append(("limits", True, "skew correction %s, keep-out zones %s"
                    % ("on" if sk is not None else "off",
                       "on" if ko is not None else "off")))
        return out

    desc_LIDAR_SETUP_CHECK = "What this printer's LiDAR setup can do"

    def cmd_LIDAR_SETUP_CHECK(self, gcmd):
        rep = self.setup_report()
        lines = ["LiDAR setup (FreeTheBeam %s):" % (VERSION,)]
        lines += ["  [%s] %s: %s" % ("ok" if ok else "--", item, text)
                  for item, ok, text in rep]
        missing = [item for item, ok, text in rep if not ok]
        lines.append("missing: " + ", ".join(missing) if missing
                     else "all set")
        gcmd.respond_info("\n".join(lines))

    def _scan(self, name, x, y0, y1, step, z, captures):
        toolhead = self.printer.lookup_object("toolhead")
        n = int(round(abs(y1 - y0) / step))
        d = step if y1 >= y0 else -step
        ys = [round(y0 + i * d, 4) for i in range(n + 1)]
        xo, yo = self._xo(z), self._yo(z)
        nozzle_x = x - xo
        rows = []
        start = self.reactor.monotonic()
        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_lidar_scan")
        try:
            # inside the try: a failing setup still restores the G-code
            # state and switches the laser off
            self.gcode.run_script_from_command("G90\nG0 Z%.3f F600" % (z,))
            if self.service:
                self._job_exposure()
                self._svc({"cmd": "begin", "name": name, "x": x, "z": z,
                           "x_dir": self.x_dir, "x_offset": xo,
                           "y_offset": yo, "captures": captures})
                self._note_scan(name)
            else:
                self._laser(True)
            for y in ys:
                self.gcode.run_script_from_command(
                    "G0 X%.3f Y%.3f F%.0f" % (
                        nozzle_x, y - yo, self.speed * 60.0))
                toolhead.wait_moves()
                self.reactor.pause(self.reactor.monotonic() + self.settle)
                if self.service:
                    # the service captures and keeps the data
                    self._svc({"cmd": "capture", "name": name, "y": y})
                    continue
                caps = []
                for i in range(captures):
                    r = self._call({"control": "get_point_cloud"})
                    caps.append(r.get("result", {}).get("point_cloud", []))
                rows.append(reduce_caps(caps))
                del caps
        finally:
            if self.service:
                try:
                    self._svc({"cmd": "end", "name": name})
                except self.printer.command_error:
                    pass
            else:
                self._laser(False)
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_lidar_scan")
        scan = {"x": x, "z": z, "x_dir": self.x_dir, "ys": ys, "rows": rows}
        # keep memory bounded: base + scan of one test, plus one spare
        while len(self.scans) >= 3:
            self.scans.pop(next(iter(self.scans)))
        self.scans[name] = scan
        if not self.service:
            self._save(name, scan)
        return len(ys), self.reactor.monotonic() - start

    def _scan_dwell(self, name, x, y0, y1, step, z, level=None, debug=None,
                    path=None, speed=None, job=None):
        """Stop at every row, with the rows locked to the LiDAR's frames.

        Frames are requested back-to-back: the next request goes out the
        moment a reply arrives, so they keep coming every `period`, and each
        one covers the time from `hi` to `lo` before it arrives
        (LIDAR_TIMING). From the last arrival the next arrivals are
        predicted, and the rows are planned just ahead of the toolhead so it
        stands still at row i for the whole window of one of them (+-
        dwell_margin), moving to the next row in between: one frame per row
        when move + settle + window fit into a frame period (level 0 on the
        direct driver: ~0.2s per row). A frame is only used if its whole
        window is inside its row's still time, so a wrong prediction costs a
        row (filled in from the neighbours), never a wrong measurement.

        path: [(x, y)] laser positions instead of the strip at x from y0 to
        y1, one frame per point, moving in X and Y between them (sparse bed
        meshes); a missed point stays empty. speed: mm/s between rows.
        job: the PA/flow calibration job, sent with "begin" so the service
        ties the scan's raw file to it.
        """
        toolhead = self.printer.lookup_object("toolhead")
        mcu = self.printer.lookup_object("mcu")
        level = self.scan_level if level is None else level
        period, lo, hi, src = self._timing(level)
        ref = self._timing_ref(level)
        margin, settle = self.dwell_margin, self.dwell_settle
        if path is None and not step > 0:
            raise self.printer.command_error(
                "LiDAR: the scan STEP must be above 0")
        if path is None:
            n = int(round(abs(y1 - y0) / step))
            d = step if y1 >= y0 else -step
            pts = [(x, round(y0 + i * d, 4)) for i in range(n + 1)]
        else:
            pts = [(round(px, 4), round(py, 4)) for px, py in path]
        if not pts:
            raise self.printer.command_error("LiDAR: nothing to scan")
        ys = [p[1] for p in pts]
        xo, yo = self._xo(z), self._yo(z)
        f = (speed or self.speed) * 60.0
        start = self.reactor.monotonic()
        got = [0] * len(ys)
        windows = []     # per row: (still from, still until), print time
        # predicted next arrival, last used arrival, last move duration
        clock = {"next": None, "last": -1e9, "move": 0.02}
        head = '{"cmd": "frame", "name": %s, "row": %%d, "raw": ' % (
            json.dumps(name),)
        in_flight = False

        def plan_ahead(ahead=1.0):
            # planning costs the K1 noticeable time, so plan as we go
            now = mcu.estimated_print_time(self.reactor.monotonic())
            while len(windows) < len(ys) and (
                    not windows or windows[-1][1] - now < ahead):
                i = len(windows)
                if i:
                    self.gcode.run_script_from_command(
                        "G0 X%.3f Y%.3f F%.0f" % (pts[i][0] - xo,
                                                  ys[i] - yo, f))
                t_arrive = toolhead.get_last_move_time()
                if i:
                    clock["move"] = t_arrive - windows[-1][1]
                still = t_arrive + settle
                # the first predicted frame after the last row's whose whole
                # window we can stand still for
                a = clock["next"]
                while a - hi - margin < still or a < clock["last"] + period / 2:
                    a += period
                clock["last"] = a
                # stay as long as the next row can still catch the next
                # frame: frames that come late (the module's clock slips by
                # a sensor tick now and then) are still inside the window
                tail = max(margin, period - (hi - lo) - margin - settle
                           - clock["move"] - 0.005)
                self.gcode.run_script_from_command(
                    "G4 P%.0f" % ((a - lo + tail - t_arrive) * 1000.0,))
                windows.append((still, toolhead.get_last_move_time()))

        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_lidar_scan")
        try:
            # setup inside the try: RESTORE_GCODE_STATE also when it fails
            self.gcode.run_script_from_command(
                "G90\nG0 Z%.3f F600\nG0 X%.3f Y%.3f F%.0f" % (
                    z, pts[0][0] - xo, ys[0] - yo, self.speed * 60.0))
            toolhead.wait_moves()
            self._job_exposure()   # LiDAR over the plate at scan height now
            req = {"cmd": "begin", "name": name, "x": x, "z": z,
                   "x_dir": self.x_dir, "x_offset": xo, "y_offset": yo,
                   "captures": 1, "level": level}
            if job is not None:
                # the calibration job: the service ties the scan's raw file
                # to it
                req["job"] = job
            if path is None:
                req["grid"] = [y0, y1, step]
            else:
                req["path"] = pts
            self._svc(req)
            self._note_scan(name)
            frame_msg = self._frame_msg()
            try:
                self._send(frame_msg)
                in_flight = True
                i = 0
                while True:
                    raw, t = self._recv(5.0)
                    in_flight = False
                    arrival = mcu.estimated_print_time(
                        self._frame_time(raw, t, ref))
                    done = (len(windows) == len(ys) and
                            arrival - hi > windows[-1][1])
                    if not done:
                        # keep the frame clock running: ask for the next
                        # frame before anything else
                        self._send(frame_msg)
                        in_flight = True
                    w0, w1 = arrival - hi, arrival - lo   # what it covers
                    clock["next"] = arrival + period
                    plan_ahead()
                    if done:
                        break
                    while i < len(windows) - 1 and w1 > windows[i][1]:
                        i += 1
                    # an error reply (no points) leaves the row to the
                    # next frame
                    ok = (windows[i][0] <= w0 and w1 <= windows[i][1]
                          and not got[i] and self._frame_ok(raw))
                    if debug is not None:
                        debug.append((round(arrival, 4), round(w0, 4),
                                      round(w1, 4), i, windows[i], ok,
                                      got[i]))
                    if not ok:
                        continue   # partly taken while moving, or row done
                    got[i] = 1
                    # forwarded as is: the K1 doesn't decode the point cloud
                    self._svc_send((head % (i,)).encode()
                                   + raw.replace(b"\n", b" ") + b"}\n")
            except OSError as e:
                in_flight = False
                raise self._driver_error(e)
            toolhead.wait_moves()
        finally:
            if in_flight:
                # don't leave a reply in the socket for the next request
                try:
                    self._recv(5.0)
                except OSError:
                    self._close()
            self._scan_end(name)
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_lidar_scan")
        while len(self.scans) >= 3:
            self.scans.pop(next(iter(self.scans)))
        self.scans[name] = {"x": x, "z": z, "x_dir": self.x_dir, "ys": ys,
                            "rows": [], "path": path and pts}
        return len(ys), self.reactor.monotonic() - start, len(ys) - sum(got)

    def _scan_end(self, name):
        """End the service's scan `name`; the service switches the laser off
        then. When that request fails (service gone, timeout), switch it off
        at the driver here. Never raises: called in the scans' finally
        blocks, where their own error has to go on."""
        try:
            self._svc({"cmd": "end", "name": name}, timeout=60.0)
        except (self.printer.command_error, OSError) as e:
            logging.info("lidar: scan %s: end failed (%s), laser off at the"
                         " driver", name, e)
            try:
                self._laser(False)
            except (self.printer.command_error, OSError):
                logging.exception("lidar: laser off after scan %s failed",
                                  name)

    def _safe_name(self, name, what="name"):
        try:
            return lidar_checks.safe_name(name, what)
        except lidar_checks.BadName as e:
            raise self.printer.command_error("LiDAR: %s" % (e,))

    def _save(self, name, scan):
        # compact copy for looking at on a PC: distances in um, -1 = empty
        name = self._safe_name(name)
        try:
            if not os.path.isdir(self.data_dir):
                os.makedirs(self.data_dir)
            with open(os.path.join(self.data_dir, name + ".json"), "w") as f:
                f.write(json.dumps({k: scan[k] for k in ("x", "z", "x_dir",
                                                         "ys")})[:-1])
                f.write(', "bin": %s, "bin_min": %s, "rows": [' % (
                    BIN, BIN_MIN))
                for i, row in enumerate(scan["rows"]):
                    f.write(("," if i else "") + "[" + ",".join(
                        str(int(v * 1000)) if v == v else "-1"
                        for v in row) + "]")
                    if i % 20 == 19:
                        self._yield()
                f.write("]}\n")
        except OSError:
            pass

    desc_LIDAR_SCAN = "Scan a strip with the LiDAR (X/Y where the laser looks)"

    def cmd_LIDAR_SCAN(self, gcmd):
        name = self._safe_name(gcmd.get("NAME"))
        args = (name, gcmd.get_float("X"), gcmd.get_float("Y0"),
                gcmd.get_float("Y1"), gcmd.get_float("STEP", 0.4, above=0.05),
                gcmd.get_float("Z", self.scan_z))
        mode = gcmd.get("MODE", self.mode).lower()
        if mode == "dwell" and self.service:
            dbg = [] if gcmd.get_int("DEBUG", 0) else None
            rows, secs, missed = self._scan_dwell(*args, level=gcmd.get_int(
                "LEVEL", self.scan_level, minval=0, maxval=2), debug=dbg)
            if dbg is not None:
                with open("/tmp/lidar_scan_debug.txt", "w") as f:
                    for row in dbg:
                        f.write("%r\n" % (row,))
            gcmd.respond_info("LiDAR scan %s: %d rows in %.0fs (%d filled in"
                              " from neighbours)" % (name, rows, secs, missed))
        else:
            rows, secs = self._scan(
                *args, gcmd.get_int("CAPTURES", self.captures, minval=1))
            gcmd.respond_info("LiDAR scan %s: %d rows in %.0fs" % (
                name, rows, secs))
        self.last_result = {"cmd": "LIDAR_SCAN", "name": name,
                            "x": args[1], "y0": args[2], "y1": args[3],
                            "scan_z": args[5], "rows": rows,
                            "secs": round(secs, 1),
                            "z": self._scan_height(name),
                            "module_temp": self._module_temp()}

    def _scan_height(self, name):
        """The line-centre height of scan `name` (mm, -distance: the median
        over its rows, as strip_column), None when nothing was seen or the
        heights are not to be had. Never raises (last_result)."""
        try:
            if self.service:
                hs = self._svc({"cmd": "heights", "scan": name})["h"]
                hs = [h for h in hs if lidar_checks._num(h)]
            else:
                hs = strip_column(self.scans[name]["rows"])
            h = median(hs)
            return round(h, 5) if h == h else None
        except Exception as e:
            logging.info("LIDAR_SCAN: heights of %s: %s", name, e)
            return None

    # --------------------------------------------------------------- timing
    def _median_dist(self, raw):
        """Median distance (um) of a get_point_cloud reply, None if empty."""
        try:
            pc = json.loads(raw.decode(errors="replace"))["result"][
                "point_cloud"]
        except (ValueError, KeyError, TypeError):
            return None
        return median([p[2] for p in pc]) if pc else None

    def _last_time_at(self, trapq, z, before, span=0.7, dt=0.002):
        """Latest print time before `before` at which the toolhead was at
        height z (linear interpolation), None if not within span."""
        t = before
        z1 = trapq.get_trapq_position(t)[0]
        if z1 is None:
            return None
        while t > before - span:
            p, v = trapq.get_trapq_position(t - dt)
            if p is None:
                return None
            if (p[2] - z) * (z1[2] - z) <= 0 and p[2] != z1[2]:
                return t - dt + dt * (z - p[2]) / (z1[2] - p[2])
            z1 = p
            t -= dt
        return None

    def _timing_frames(self, mcu, feed, end, ref="t"):
        """Stream frames while feed() queues the moves, until one
        arrives 0.3s after end[0] (the last move's end, once queued).
        Returns [(print time, median distance um or None)]; the time is
        _frame_time's for ref."""
        frames = []
        frame_msg = self._frame_msg()
        in_flight = False
        try:
            self._send(frame_msg)
            in_flight = True
            while True:
                raw, t = self._recv(5.0)
                in_flight = False
                pt = mcu.estimated_print_time(self._frame_time(raw, t, ref))
                # (not get_last_move_time() here: on an idle toolhead it
                # keeps moving ahead, and this would never end)
                last = bool(end) and pt > end[0] + 0.3
                if not last:
                    self._send(frame_msg)
                    in_flight = True
                # keep only the median: the raw frames of a long run
                # would pile up megabytes
                frames.append((pt, self._median_dist(raw)))
                if last:
                    break
                feed()
        except OSError as e:
            in_flight = False
            raise self._driver_error(e)
        finally:
            if in_flight:
                # (a move error in feed()) don't leave a reply in the
                # socket for the next request
                try:
                    self._recv(5.0)
                except OSError:
                    self._close()
        return frames

    def _timing_run(self, toolhead, mcu, trapq, z0, dz, speed, cycles,
                    debug=None):
        """(frame period, latencies, ref): ref "t0" when the driver time
        stamps the reply's first bytes too (the latencies count from
        those), else "t"."""
        raws = [self._call_raw({"control": "get_point_cloud"})[0]
                for i in range(4)]
        ref = "t0" if any(b'"t0": ' in r[:160] for r in raws) else "t"
        rest = [self._median_dist(r) for r in raws]
        rest = [r for r in rest if r is not None]
        if len(rest) < 3:
            raise self.printer.command_error(
                "LIDAR_TIMING: no points at Z%.2f: is a flat plate under"
                " the laser?" % (z0,))
        d0 = median(rest)
        f = speed * 60.0
        # up, pause, down, pause, `cycles` times, in 0.05mm steps fed while
        # the frames come in (Klipper blocks a command that queues more than
        # ~2s of moves). The pauses are longer than any latency, so the last
        # time the nozzle was at a height stays unambiguous. Fast ramps: the
        # laser hits at ~45 deg, so a Z move also slides the line over the
        # plate's texture, which reads as height noise; at 5mm/s 25um of
        # texture is 5ms of timing error (50ms at 0.5mm/s)
        n = max(1, int(round(dz / 0.05)))
        up = ["G1 Z%.4f F%.0f" % (z0 + dz * k / n, f) for k in range(1, n + 1)]
        down = ["G1 Z%.4f F%.0f" % (z0 + dz * k / n, f)
                for k in range(n - 1, -1, -1)]
        todo = (up + ["G4 P600"] + down + ["G4 P600"]) * cycles

        end = []   # print time the last move ends, once it is queued

        def feed(ahead=0.8):
            now = mcu.estimated_print_time(self.reactor.monotonic())
            while todo and toolhead.get_last_move_time() - now < ahead:
                self.gcode.run_script_from_command(todo.pop(0))
                if not todo:
                    end.append(toolhead.get_last_move_time())

        frames = self._timing_frames(mcu, feed, end, ref)
        toolhead.wait_moves()
        periods = [b[0] - a[0] for a, b in zip(frames, frames[1:])]
        lats = []
        for pt, dist in frames:
            self._yield()
            c = z = None
            if dist is not None:
                z = z0 + (dist - d0) / 1000.0
                if z0 + 0.15 * dz < z < z0 + 0.85 * dz:
                    c = self._last_time_at(trapq, z, pt)
                    if c is not None:
                        lats.append(pt - c)
            if debug is not None:
                debug.append((pt, dist, z, c,
                              trapq.get_trapq_position(pt)[0]))
        if len(lats) < 4:
            raise self.printer.command_error(
                "LIDAR_TIMING: only %d frames on the ramps" % (len(lats),))
        return median(periods), lats, ref

    desc_LIDAR_TIMING = ("Measure the LiDAR frame period and latency of the"
                         " current driver (slow Z moves over a flat plate)")

    def cmd_LIDAR_TIMING(self, gcmd):
        toolhead = self.printer.lookup_object("toolhead")
        mcu = self.printer.lookup_object("mcu")
        trapq = self._toolhead_trapq()
        z0 = gcmd.get_float("Z", self.scan_z)
        dz = gcmd.get_float("DZ", 1.5, above=0.3, maxval=2.0)
        speed = gcmd.get_float("SPEED", 5.0, above=0.2, maxval=10.0)
        cycles = gcmd.get_int("CYCLES", 15, minval=1, maxval=50)
        try:
            levels = [int(v) for v in gcmd.get("LEVELS", "0,1").split(",")]
        except ValueError:
            levels = []
        if not levels or any(v not in (0, 1, 2) for v in levels):
            raise gcmd.error("LIDAR_TIMING: LEVELS are 0, 1 or 2")
        driver = self._driver()
        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_lidar_timing\nG90\nG0 Z%.3f F600"
            % (z0,))
        toolhead.wait_moves()
        res = {}
        try:
            self._laser(True)
            for level in levels:
                self._call({"control": "set_point_cloud_level",
                            "level": level})
                dbg = [] if gcmd.get_int("DEBUG", 0) else None
                p, lats, ref = self._timing_run(toolhead, mcu, trapq, z0,
                                                dz, speed, cycles, dbg)
                if dbg is not None:
                    with open("/tmp/lidar_timing_%d.txt" % (level,), "w") as f:
                        for row in dbg:
                            f.write("%r\n" % (row,))
                # the frame's window: earliest .. latest measured capture
                # time before the arrival (a frame is not a snapshot);
                # "t0": counted from the reply's first bytes, which don't
                # wait for the points to be sent
                res[str(level)] = [round(p, 4), round(median(lats), 4),
                                   round(min(lats), 4), round(max(lats), 4)] \
                    + (["t0"] if ref == "t0" else [])
                gcmd.respond_info(
                    "LiDAR timing (%s, level %d): frame every %.1f ms,"
                    " covering %.0f..%.0f ms before %s (median %.0f,"
                    " %d frames)" % (driver, level, p * 1000.0,
                                     max(lats) * 1000.0, min(lats) * 1000.0,
                                     "its reply starts" if ref == "t0"
                                     else "it arrives",
                                     median(lats) * 1000.0, len(lats)))
        finally:
            try:
                self._call({"control": "set_point_cloud_level", "level": 0})
            except self.printer.command_error:
                pass
            self._laser(False)
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_lidar_timing")
        if gcmd.get_int("APPLY", 1):
            sv = self.printer.lookup_object("save_variables", None)
            saved = getattr(sv, "allVariables", None) or {}
            timing = dict(saved.get("lidar_timing") or {})
            timing[driver] = dict(timing.get(driver, {}), **res)
            # no spaces: one G-code parameter
            val = repr(timing).replace(" ", "")
            self.gcode.run_script_from_command(
                'SAVE_VARIABLE VARIABLE=lidar_timing VALUE="%s"' % (val,))
            gcmd.respond_info("LiDAR timing saved for %s: %s" % (
                driver, res))

    # ------------------------------------------------------------- bed mesh
    # [lidar] options; class defaults too, for objects built without
    # __init__ (tests)
    mesh_min = mesh_max = twist_y = ytwist_x = None
    mesh_max_count = 30   # 30x30: ~0.5s to build in Klipper on the K1
    camera = None         # [lidar] camera (None: x_dir < 0)

    def _laser_area(self, z):
        """Where the laser can look with the nozzle at height z (laser X/Y
        = mesh coordinates): the part of the travel the nozzle also covers
        shifted by the laser offset, 0.5mm inside, never below 0, narrowed
        by mesh_min/mesh_max. (x0, x1, y0, y1); empty if x1 <= x0 or
        y1 <= y0. Skew and keep-out zones are checked per move
        (_reach_x, _check_reach)."""
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        off = (self._xo(z), self._yo(z))
        area = []
        for i in (0, 1):
            a = max(max(lo[i], lo[i] + off[i]) + 0.5, 0.0)
            b = min(hi[i], hi[i] + off[i]) - 0.5
            if self.mesh_min is not None:
                a = max(a, self.mesh_min[i])
            if self.mesh_max is not None:
                b = min(b, self.mesh_max[i])
            area += [round(a, 3), round(b, 3)]
        return tuple(area)

    def _area_or_error(self, gcmd, z):
        x0, x1, y0, y1 = area = self._laser_area(z)
        if x1 - x0 < 1.0 or y1 - y0 < 1.0:
            raise gcmd.error(
                "LiDAR: the LiDAR reaches no part of the bed (laser area"
                " X%.1f-%.1f Y%.1f-%.1f at Z%.1f): check x_offset/y_offset"
                " and mesh_min/mesh_max in [lidar]" % (x0, x1, y0, y1, z))
        return area

    def _probe_reach(self, area):
        """area (x0, x1, y0, y1) narrowed to where the probe can go: it
        touches (x, y) with the nozzle at (x, y) - its offsets."""
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        off = self.printer.lookup_object("probe").get_offsets()
        out = list(area)
        for i in (0, 1):
            out[2 * i] = round(max(out[2 * i], lo[i] + off[i] + 0.5), 3)
            out[2 * i + 1] = round(min(out[2 * i + 1], hi[i] + off[i] - 0.5),
                                   3)
        return tuple(out)

    def _touch_area(self, gcmd, z):
        """The laser area where the touch method can also touch."""
        area = self._area_or_error(gcmd, z)
        if self._touch_mode() == "probe" and self.printer.lookup_object(
                "probe", None) is not None:
            area = self._probe_reach(area)
            if area[1] - area[0] < 1.0 or area[3] - area[2] < 1.0:
                raise gcmd.error("LiDAR: the probe can touch nowhere the"
                                 " LiDAR can see")
        return area

    def _fine_x(self, z):
        """X range of levels 4-5 (strips): the laser line reaches 14mm past
        its centre on the side away from the nozzle (K1 Max: right),
        within the travel."""
        ax0, ax1 = self._laser_area(z)[:2]
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"][0], st["axis_maximum"][0]
        xo = self._xo(z)
        left, right = (14.0, 1.0) if xo > 0 else (1.0, 14.0)
        return (round(max(ax0 - left, lo), 3), round(min(ax1 + right, hi), 3))

    def _bench_area(self, gcmd, methods):
        """MESH_BENCHMARK's default area: the laser area, where the probe
        reaches too if it is one of the methods."""
        area = self._area_or_error(gcmd, self.scan_z)
        if "probe" in methods and self.printer.lookup_object(
                "probe", None) is not None:
            area = self._probe_reach(area)
        return {"x0": gcmd.get_float("X0", area[0]),
                "x1": gcmd.get_float("X1", area[1]),
                "y0": gcmd.get_float("Y0", area[2]),
                "y1": gcmd.get_float("Y1", area[3])}

    def _twist_spots(self, gcmd, axis, z):
        """LIDAR_TWIST_CALIBRATE's spots (laser = nozzle touch coordinates):
        AXIS=X a line along X at twist_y (default: the area's Y centre),
        AXIS=Y lines along Y at ytwist_x (default: 1/3 and 2/3 of the
        area's X), within what the touch method reaches."""
        ax0, ax1, ay0, ay1 = self._touch_area(gcmd, z)
        if axis == "X":
            n = gcmd.get_int("POINTS", 7, minval=3, maxval=15)
            y = gcmd.get_float("Y", self.twist_y if self.twist_y is not None
                               else round((ay0 + ay1) / 2.0, 1))
            x0 = gcmd.get_float("X0", ax0)
            x1 = gcmd.get_float("X1", min(ax1, self._reach_x(
                y - 1.0, y + 1.0, z, 0.3)[1]))
            return [(x, y) for x in self._grid(x0, x1, n)]
        # the Y error is small (~10 um/100mm) next to the texture under
        # each spot (+-20 um between a nozzle touch and the laser's view of
        # the same spot, the same in every pass): only many spots help, so
        # two lines and a straight-line fit
        lx = self.ytwist_x or [round(ax0 + (ax1 - ax0) * f, 1)
                               for f in (1.0 / 3.0, 2.0 / 3.0)]
        if gcmd.get("X", None) is not None:
            try:
                lx = [float(v) for v in gcmd.get("X").split(",")]
            except ValueError:
                raise gcmd.error("LiDAR: X is one value or a list (X=100,200)")
        n = gcmd.get_int("POINTS", 9, minval=3, maxval=15)
        y0 = gcmd.get_float("Y0", ay0 + 1.0)
        y1 = gcmd.get_float("Y1", ay1 - 1.0)
        spots = []
        for i, x in enumerate(lx):
            ys = self._grid(y0, y1, n)
            spots += [(x, y) for y in (ys if i % 2 == 0 else ys[::-1])]
        return spots

    def _grid_axes(self, gcmd, z, nx, ny):
        """LIDAR_GRID_CALIBRATE's columns and rows: the area, 5mm in from
        its left edge and 1mm in along Y, within what the touch method
        reaches."""
        ax0, ax1, ay0, ay1 = self._touch_area(gcmd, z)
        y0 = gcmd.get_float("Y0", ay0 + 1.0)
        y1 = gcmd.get_float("Y1", ay1 - 1.0)
        x0 = gcmd.get_float("X0", ax0 + 5.0)
        x1 = gcmd.get_float("X1", min(ax1, self._reach_x(
            y0 - 1.0, y1 + 1.0, z, 0.3)[1]))
        return self._grid(x0, x1, nx), self._grid(y0, y1, ny)

    # ------------------------------------------------------- nozzle touches
    # load_cell: Kalico's [load_cell_probe] (the K1's load cells); probe:
    # any [probe], moved so the probe is over the spot (the reference is
    # then the probe, not the nozzle: less accurate); gcode: touch_gcode
    # with the nozzle over the spot, contact Z read from the status
    # "object:key" in touch_result; none: no touches
    TOUCH_MODES = ("load_cell", "probe", "gcode", "none")
    touch = touch_result = touch_wipe_gcode = None
    touch_gcode = "NOZZLE_TOUCH"
    touch_temp = 150.0

    def _touch_mode(self):
        if self.touch:
            return self.touch
        if self.printer.lookup_object("load_cell_probe", None) is not None:
            return "load_cell"
        if self.printer.lookup_object("probe", None) is not None:
            return "probe"
        return "none"

    def _touch_error(self, msg):
        return self.printer.command_error("LiDAR: " + msg)

    def _touch_ready(self, gcmd):
        """Refuse before anything moves if nozzle touches can't work."""
        mode = self._touch_mode()
        if mode == "none":
            raise gcmd.error(
                "LiDAR: this needs a touch method ([lidar] touch:):"
                " load_cell, probe or gcode")
        if mode == "load_cell":
            self._load_cell()
        if mode == "probe" and self.printer.lookup_object(
                "probe", None) is None:
            raise gcmd.error("LiDAR: touch: probe but no [probe]")
        if mode == "gcode":
            self._touch_result_object()

    # Kalico API differences between Simple AF's builds: in aug2026
    # (v2026.08) the load cell probe has its own LOAD_CELL_PROBE command
    # (get_printer_probe()), motion_report has trapqs and
    # axis_twist_compensation one z_compensations table; in nov2026
    # (v2026.10.00-248, motion_queuing) probes live in probe_list
    # (PROBE PROBE=<name>), motion_report has dtrapqs and the twist
    # compensation is a mesh per probe. Each helper works on both
    # (and on mainline Klipper's motion_report / axis twist table).
    def _load_cell(self):
        """(probe with last_z_result, touch command) of the load cell."""
        lcp = self.printer.lookup_object("load_cell_probe", None)
        if lcp is None:
            raise self._touch_error("touch: load_cell but no"
                                    " [load_cell_probe]")
        get = getattr(lcp, "get_printer_probe", None)
        if get is not None:
            return get(), "LOAD_CELL_PROBE"
        pl = self.printer.lookup_object("probe_list", None)
        pp = pl.get_probe("load_cell_probe") if pl is not None else None
        if pp is None:
            raise self._touch_error("touch: load_cell, but the load cell"
                                    " probe is not registered as a probe")
        return pp, "PROBE PROBE=%s" % (pp.probe_name,)

    def _toolhead_trapq(self):
        mr = self.printer.lookup_object("motion_report")
        d = getattr(mr, "dtrapqs", None)
        return (d if d is not None else mr.trapqs)["toolhead"]

    def _probe_twist_on(self):
        """Is axis twist compensation active for the [probe]?"""
        atc = self.printer.lookup_object("axis_twist_compensation", None)
        if atc is None:
            return False
        if hasattr(atc, "z_compensations"):
            return bool(atc.z_compensations)
        pl = self.printer.lookup_object("probe_list", None)
        p = pl.get_default_probe() if pl is not None else None
        c = atc.get_compensation(p) if p is not None else None
        return bool(c is not None and getattr(c, "mesh", None) is not None)

    def _touch_result_object(self):
        """(object, key) named by touch_result ("object:key")."""
        name, _, key = (self.touch_result or "").rpartition(":")
        obj = self.printer.lookup_object(name, None) if name else None
        if obj is None or not key:
            raise self._touch_error(
                "touch: gcode needs touch_result: <object>:<key> naming a"
                " status value that holds the contact Z (got %r)"
                % (self.touch_result,))
        return obj, key

    def _touch_xy(self, x, y):
        """Toolhead X/Y that puts the touching part over spot (x, y)."""
        if self._touch_mode() == "probe":
            off = self.printer.lookup_object("probe").get_offsets()
            return x - off[0], y - off[1]
        return x, y

    def _touch_start_z(self):
        """Nozzle Z to start a touch from: 2mm above the bed, or 2mm above
        where a probe triggers."""
        if self._touch_mode() == "probe":
            return self.printer.lookup_object("probe").get_offsets()[2] + 2.0
        return 2.0

    def _touch(self, samples):
        """Touch at the current position; the contact Z (median of
        samples)."""
        mode = self._touch_mode()
        run = self.gcode.run_script_from_command
        if mode == "load_cell":
            pp, cmd = self._load_cell()
            run("%s SAMPLES=%d SAMPLES_RESULT=median" % (cmd, samples))
            return pp.last_z_result
        if mode == "probe":
            run("PROBE SAMPLES=%d SAMPLES_RESULT=median" % (samples,))
            return self.printer.lookup_object("probe").get_status(
                self.reactor.monotonic())["last_z_result"]
        if mode == "gcode":
            obj, key = self._touch_result_object()
            zs = []
            for i in range(samples):
                run(self.touch_gcode)
                v = obj.get_status(self.reactor.monotonic()).get(key)
                if v is None:
                    raise self._touch_error(
                        "touch_result %r: no value after %s"
                        % (self.touch_result, self.touch_gcode))
                zs.append(float(v))
            return median(zs)
        raise self._touch_error("this needs a touch method ([lidar] touch:):"
                                " load_cell, probe or gcode")

    def _touch_heat(self, wait, wipe=True):
        """Nozzle to touch_temp (with wait: also until a hotter nozzle has
        cooled, _wait_nozzle), then touch_wipe_gcode."""
        run = self.gcode.run_script_from_command
        if wait:
            # (M109 does not wait while the nozzle cools, e.g. Kalico's
            # under MPC: a touch at print temperature marks the plate)
            self._wait_nozzle(self.touch_temp)
        else:
            run("M104 S%.0f" % (self.touch_temp,))
        if wait and wipe and self.touch_wipe_gcode:
            run(self.touch_wipe_gcode)

    def _grid(self, a, b, n):
        if n <= 1:
            return [round((a + b) / 2.0, 3)] if n == 1 else []
        return [round(a + (b - a) * i / (n - 1), 3) for i in range(n)]

    def _skewed(self, p):
        """Where the skew correction (SKEW_PROFILE / SET_SKEW) really sends
        the nozzle for G-code position p [x, y, z]: Klipper checks the
        travel limits after it (at the back -0.2 deg adds ~1mm in X)."""
        sk = self.printer.lookup_object("skew_correction", None)
        if sk is None:
            return list(p)
        return sk.calc_skew(list(p) + [0.0])[:3]

    def _gcode_position(self):
        """Where the toolhead is, in G-code coordinates (what _check_reach
        takes): its own position has the skew correction in it."""
        p = self.printer.lookup_object("toolhead").get_position()
        return self._unskewed(p[:3]) + list(p[3:])

    def _unskewed(self, p):
        """G-code position of toolhead (trapq) position p: the trapq has
        the skew-corrected one, the scans are planned in G-code."""
        sk = self.printer.lookup_object("skew_correction", None)
        if sk is None:
            return list(p)
        return sk.calc_unskew(list(p) + [0.0])[:3]

    def _reach_x(self, y0, y1, z, margin=0.5):
        """Laser X range the nozzle reaches at height z over laser Y y0-y1,
        skew correction included (it shifts X along Y, so the far end of
        the range decides)."""
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"][0], st["axis_maximum"][0]
        xo, yo = self._xo(z), self._yo(z)
        dx = [self._skewed([0.0, y - yo, z])[0] for y in (y0, y1)]
        return lo + xo - min(dx) + margin, hi + xo - max(dx) - margin

    def _check_reach(self, gcmd, segs, z=None, need_homed=True):
        """segs: (x0, y0, x1, y1) lines the toolhead will follow, nozzle
        coordinates, or laser ones with the nozzle at z: refuse before
        anything moves if the nozzle would leave its travel or cross a
        keep-out zone."""
        toolhead = self.printer.lookup_object("toolhead")
        st = toolhead.get_status(self.reactor.monotonic())
        if need_homed and "xyz" not in st["homed_axes"]:
            raise gcmd.error("LiDAR: home first (G28)")
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        # optional keep-out zones (_keep_out_check)
        ko = self.printer.lookup_object("keep_out", None)
        xo, yo = (0.0, 0.0) if z is None else (self._xo(z), self._yo(z))
        nz = 0.0 if z is None else z
        for x0, y0, x1, y1 in segs:
            a, b = [x0 - xo, y0 - yo, 0.0], [x1 - xo, y1 - yo, 0.0]
            for p in (a, b):
                q = self._skewed([p[0], p[1], nz])
                if not (lo[0] <= q[0] <= hi[0] and lo[1] <= q[1] <= hi[1]):
                    raise gcmd.error(
                        "LiDAR: the nozzle would go to X%.1f Y%.1f%s, outside"
                        " its travel" % (p[0], p[1], "" if abs(
                            q[0] - p[0]) + abs(q[1] - p[1]) < 0.001 else
                            " (X%.1f Y%.1f with the skew correction)" % (
                                q[0], q[1])))
            self._keep_out_check(gcmd, ko, a, b)

    def _keep_out_check(self, gcmd, ko, a, b):
        """Optional keep-out zones from a separate plugin (not part of
        FreeTheBeam since 0.5.0), nozzle line a -> b: an object with
        check_segment(p0_xy, p1_xy) that raises a command error, or the
        older _blocked(a, b) that returns True."""
        if ko is None:
            return
        check = getattr(ko, "check_segment", None)
        if check is not None:
            try:
                check(a[:2], b[:2])
            except self.printer.command_error as e:
                raise gcmd.error("LiDAR: %s" % (e,))
            return
        blocked = getattr(ko, "_blocked", None)
        if blocked is not None and blocked(a, b):
            raise gcmd.error(
                "LiDAR: the nozzle would cross a keep-out zone (X%.1f"
                " Y%.1f to X%.1f Y%.1f)" % (a[0], a[1], b[0], b[1]))

    def _saved(self):
        sv = self.printer.lookup_object("save_variables", None)
        return getattr(sv, "allVariables", None) or {}

    def _bed_temp_for_tables(self):
        """The bed temperature the tables are chosen for: its target, or
        the bed's own temperature when it isn't heated."""
        bed = self.printer.lookup_object("heater_bed", None)
        if bed is None:
            return 25.0
        st = bed.get_status(self.reactor.monotonic())
        return st.get("target") or st.get("temperature", 25.0)

    def _lidar_tables(self):
        """(X twist, Y table, note) for the current bed temperature and
        plate (lidar_plate): from the calibrations per temperature
        (lidar_cal_by_temp) when there are any, else the last calibration
        (lidar_twist, lidar_ytwist; with a plate only if untagged or its
        own)."""
        sv = self._saved()
        plate = sv.get("lidar_plate")
        store = sv.get("lidar_cal_by_temp")

        def last(var):
            v = sv.get(var)
            return v if plate is None or plate_of(v) in (None, plate) \
                else None
        if not store and plate is None:
            return sv.get("lidar_twist"), sv.get("lidar_ytwist"), ""
        t = self._bed_temp_for_tables()
        tw, yt, note = tables_for_temp(store, t, plate)
        if plate is not None and not tw and not yt and not (
                last("lidar_twist") or last("lidar_ytwist")):
            return None, None, (
                "plate %s, bed %.0fC: no LiDAR calibration for plate %s"
                " (other plates' runs are not used): LIDAR_MESH_CALIBRATION"
                " with this plate on" % (plate, t, plate))
        if plate is None:
            return (tw or sv.get("lidar_twist"), yt or sv.get("lidar_ytwist"),
                    "bed %.0fC: %s" % (t, note))
        for name, v in (("twist", tw), ("ytwist", yt)):
            if not v and last("lidar_" + name):
                note += "%s%s: the last calibration (lidar_%s)" % (
                    ", " if note else "", name, name)
        return (tw or last("lidar_twist"), yt or last("lidar_ytwist"),
                "plate %s, bed %.0fC: %s" % (plate, t, note))

    def _store_by_temp(self, tables):
        """Keep tables {"twist": ..., "ytwist": ...} (either, with their
        weight "w") as one more run under the bed temperature they were
        measured at (lidar_cal_by_temp; 5C steps, the last CAL_RUNS runs);
        meshes average the runs (tables_for_temp)."""
        t = int(5 * round(self._bed_temp_for_tables() / 5.0))
        store = dict(self._saved().get("lidar_cal_by_temp") or {})
        runs = cal_runs(store.get(str(t)) or {"runs": []})
        run = dict(tables, time=time.strftime("%Y-%m-%dT%H:%M"),
                   plate=self._saved().get("lidar_plate"))
        runs = (runs + [run])[-CAL_RUNS:]
        store[str(t)] = {"runs": runs}
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=lidar_cal_by_temp VALUE="%s"' % (
                repr(store).replace(" ", ""),))
        return t

    desc_LIDAR_PLATE = ("The plate on the bed (NAME=black_pei): LiDAR mesh"
                        " calibrations are kept and used per plate; no"
                        " NAME: show the plates' calibration runs")

    def cmd_LIDAR_PLATE(self, gcmd):
        """NAME=: the plate now on the bed (lidar_plate); RESET_RUNS=1 drops
        its calibration runs and the untagged ones (all of them when no plate
        is set), keeping the other plates' (LIDAR_MESH_CALIBRATION RESET=1);
        without either: the plates and their runs."""
        run = self.gcode.run_script_from_command
        name = gcmd.get("NAME", None)
        sv = self._saved()
        plate = sv.get("lidar_plate")
        if name is not None:
            if not PLATE_NAME.match(name):
                raise gcmd.error("LIDAR_PLATE: NAME is 1-32 of a-z, 0-9 and"
                                 " _ (e.g. black_pei)")
            run('SAVE_VARIABLE VARIABLE=lidar_plate VALUE="%r"' % (name,))
            plate = name
            gcmd.respond_info("LiDAR plate: %s" % (name,))
        if gcmd.get_int("RESET_RUNS", 0):
            store = sv.get("lidar_cal_by_temp") or {}
            left = drop_plate_runs(store, plate)
            n = sum(len(cal_runs(e)) for e in store.values()) - sum(
                len(e["runs"]) for e in left.values())
            run('SAVE_VARIABLE VARIABLE=lidar_cal_by_temp VALUE="%s"' % (
                repr(left).replace(" ", ""),))
            gcmd.respond_info(
                "LiDAR mesh calibration: %d earlier run%s cleared (%s)" % (
                    n, "" if n == 1 else "s", "all plates" if plate is None
                    else "plate %s and untagged; other plates kept" % (
                        plate,)))
        if name is None and not gcmd.get_int("RESET_RUNS", 0):
            for line in self._plate_report(plate):
                gcmd.respond_info(line)

    def _plate_report(self, plate, runs=True):
        """Console lines: the plate in use, the calibration runs per plate
        (bed temperatures, count, newest; runs=False: only a warning when
        the plate has none)."""
        byp = plate_runs(self._saved().get("lidar_cal_by_temp"))
        out = ["LiDAR plate: %s" % (
            plate if plate is not None else "not set (LIDAR_PLATE NAME=...;"
            " meshes use every calibration run)",)]
        shown = sorted(byp, key=lambda k: (k is None, k or "")) if runs \
            else []
        for p in shown:
            temps = byp[p]
            times = [t for ts in temps.values() for t in ts]
            out.append("  %s%s: %s, newest %s" % (
                p if p is not None else "untagged",
                " (in use)" if p == plate and p is not None else "",
                ", ".join("%sC x%d" % (t, len(temps[t])) for t in sorted(
                    temps, key=float)), max(times) or "?"))
        if plate is not None and plate not in byp:
            out.append("LiDAR plate %s: no calibration runs yet, run"
                       " LIDAR_MESH_CALIBRATION with this plate on (meshes"
                       " meanwhile use untagged tables only, never another"
                       " plate's)" % (plate,))
        return out

    def _temps(self):
        now = self.reactor.monotonic()
        toolhead = self.printer.lookup_object("toolhead")
        bed = self.printer.lookup_object("heater_bed", None)
        return (round(toolhead.get_extruder().get_heater().get_status(
            now)["temperature"], 1),
            round(bed.get_status(now)["temperature"], 1) if bed else None)

    # the five levels: (name, grid, continuous speed mm/s, dwell grid,
    # frames per point, dwell speed); 4 and 5 scan whole strips. Times and
    # accuracy on the K1 Max: docs/bed-mesh.md
    LEVELS = {
        1: ("quick", 7, 150.0, 7, 1, 300.0),
        2: ("fast", 12, 120.0, 12, 1, 200.0),
        3: ("normal", 20, 60.0, 15, 2, 200.0),
        4: ("fine", 30, None, None, None, None),
        5: ("ultimate", 30, None, None, None, None),
    }
    LEVEL_NAMES = {"quick": 1, "fast": 2, "normal": 3, "fine": 4,
                   "ultimate": 5}

    desc_LIDAR_BED_MESH = ("Bed mesh with the LiDAR, LEVEL=1-5 (quick, fast,"
                           " normal, fine, ultimate)")

    def cmd_LIDAR_BED_MESH(self, gcmd):
        """FALLBACK=1 (START_PRINT): the probe's mesh instead of an error
        when the LiDAR can't do it (service down, objects out of its reach,
        a failed scan), so the print goes on."""
        fallback = gcmd.get_int("FALLBACK", 0)
        if not fallback:
            try:
                self._bed_mesh_cmd(gcmd)
            except self.printer.command_error:
                raise
            except Exception as e:
                # an internal error would shut Klipper down
                logging.exception("lidar: LIDAR_BED_MESH failed")
                raise gcmd.error("LiDAR mesh: internal error (%s: %s)" % (
                    type(e).__name__, e))
            self._report_mesh(gcmd, "lidar")
            return
        try:
            self._bed_mesh_cmd(gcmd)
        except Exception as e:
            # anything at all: the print goes on with the probe's mesh
            why = str(e)
            if not isinstance(e, self.printer.command_error):
                logging.exception("lidar: LIDAR_BED_MESH FALLBACK=1 failed")
                why = "LiDAR mesh: internal error (%s: %s)" % (
                    type(e).__name__, e)
            adaptive = gcmd.get_int("ADAPTIVE", 0)
            gcmd.respond_info("%s: probe mesh instead (ADAPTIVE=%d)" % (
                why, adaptive))
            self.gcode.run_script_from_command(
                "BED_MESH_CALIBRATE ADAPTIVE=%d" % (adaptive,))
            self._report_mesh(gcmd, "probe (fallback: %s)" % (why,))
            return
        self._report_mesh(gcmd, "lidar")

    def _report(self, step_id, msg="", **values):
        """A step for an optional start_report plugin (not part of
        FreeTheBeam; the K1 Max config has one). Nothing
        happens without the plugin, and a failing report never stops the
        command that reports."""
        try:
            sr = self.printer.lookup_object("start_report", None)
            if sr is not None:
                sr.step(step_id, msg, **values)
        except Exception:
            logging.exception("lidar: start report step %s failed",
                              step_id)

    def _report_mesh(self, gcmd, source):
        """The `mesh` step of LIDAR_BED_MESH, inside a print only (START_PRINT
        passes FALLBACK=1; also when it was started from a command)."""
        try:
            ps = self.printer.lookup_object("print_stats", None)
            state = ps.get_status(self.reactor.monotonic()).get("state") \
                if ps is not None else ""
            if state not in ("printing", "paused") \
                    and not gcmd.get_int("FALLBACK", 0):
                return
            level = None
            mode = gcmd.get("MODE", None)
            if mode is not None:
                level = self.LEVEL_NAMES.get(mode.lower())
            else:
                level = gcmd.get_int("LEVEL", 2)
            values = {"source": source}
            if level is not None:
                values["level"] = level
            self._report("mesh", "", **values)
        except Exception:
            logging.exception("lidar: start report mesh step failed")

    def _bed_mesh_cmd(self, gcmd):
        if not self.service:
            raise gcmd.error("LiDAR: LIDAR_BED_MESH needs the lidar service")
        mode = gcmd.get("MODE", None)
        if mode is not None:
            if mode.lower() not in self.LEVEL_NAMES:
                raise gcmd.error("LiDAR: MODE is one of %s" % (
                    ", ".join(sorted(self.LEVEL_NAMES)),))
            level = self.LEVEL_NAMES[mode.lower()]
        else:
            level = gcmd.get_int("LEVEL", 2, minval=1, maxval=5)
        o = {"level": level, "profile": gcmd.get("PROFILE", "lidar"),
             "motion": gcmd.get("MOTION", "continuous").lower(),
             "z": gcmd.get_float("Z", self.scan_z),
             "half_x": gcmd.get_float("HALF_X", 3.0, above=0.2, maxval=10.0),
             "twist": gcmd.get_int("TWIST", 1),
             "adaptive": gcmd.get_int("ADAPTIVE", 0),
             "fallback": gcmd.get_int("FALLBACK", 0)}
        # lower bounds: a 0 here divides by zero deep inside the mesh
        above = {"SPEED": 0.0, "STEP": 0.05, "HALF_Y": 0.0}
        for k in ("X0", "X1", "Y0", "Y1", "SPEED", "STEP", "HALF_Y",
                  "STRIP_X0", "STRIP_X1"):
            v = gcmd.get_float(k, None)
            if v is not None:
                if k in above and not v > above[k]:
                    raise gcmd.error("LiDAR: %s must be above %g" % (
                        k, above[k]))
                o[k.lower()] = v
        minval = {"COUNT_X": 4, "COUNT_Y": 4, "FRAMES": 1, "STRIPS": 1,
                  "TOUCHES": 2, "SAMPLES": 1}
        for k in ("COUNT_X", "COUNT_Y", "FRAMES", "STRIPS", "TOUCHES",
                  "WIPE", "BED_OFF", "BOTH_WAYS", "SAMPLES", "MAX_ORDER"):
            v = gcmd.get_int(k, None)
            if v is not None:
                if v < minval.get(k, v):
                    raise gcmd.error("LiDAR: %s must be at least %d" % (
                        k, minval[k]))
                o[k.lower()] = v
        if o["motion"] not in ("continuous", "dwell"):
            raise gcmd.error("LiDAR: MOTION is continuous or dwell")
        self._mesh(gcmd, o)

    def _area(self, gcmd, o, fine):
        """Mesh area (laser = mesh coordinates): given, the printed objects
        (ADAPTIVE=1, like the probe's adaptive mesh) or all the LiDAR
        reaches."""
        ax0, ax1, y0, y1 = self._area_or_error(gcmd, o["z"])
        # strips (fine) look 14mm either side of their centre line
        x0, x1 = self._fine_x(o["z"]) if fine else (ax0, ax1)
        # strips (fine) reach 14mm past their centre line
        rx0, rx1 = self._reach_x(y0, y1, o["z"], 0.3)
        w = 14.0 if fine else 0.0
        x0, x1 = max(x0, rx0 - w), min(x1, rx1 + w)
        lim = (x0, x1, y0, y1)     # what the LiDAR can see
        pts = []
        if o.get("adaptive") or o.get("fallback"):
            eo = self.printer.lookup_object("exclude_object", None)
            objs = eo.get_status(self.reactor.monotonic()).get(
                "objects", []) if eo is not None else []
            pts = [p for ob in objs for p in (ob.get("polygon") or [])]
        if pts:
            # objects out of the LiDAR's reach: the probe (FALLBACK=1,
            # also for a whole-bed mesh), else a warning
            bx0, bx1 = min(p[0] for p in pts), max(p[0] for p in pts)
            by0, by1 = min(p[1] for p in pts), max(p[1] for p in pts)
            if bx0 < x0 - 1.0 or bx1 > x1 + 1.0 or by0 < y0 - 1.0 \
                    or by1 > y1 + 1.0:
                msg = ("the objects (X%.0f-%.0f Y%.0f-%.0f) reach past"
                       " what the LiDAR sees (X%.0f-%.0f Y%.0f-%.0f)" % (
                           bx0, bx1, by0, by1, x0, x1, y0, y1))
                if o.get("fallback"):
                    raise gcmd.error("LiDAR mesh: " + msg)
                gcmd.respond_info("LiDAR mesh: %s, the mesh keeps its"
                                  " edge values there" % (msg,))
        if o.get("adaptive"):
            if pts:
                m = 5.0
                # the LiDAR has no absolute height: the mesh is made 0 at
                # zero_reference_position (where Z is homed and touched),
                # so that spot has to be in it
                ref = self.printer.lookup_object("bed_mesh").bmc.zero_ref_pos
                if ref is not None:
                    bx0, bx1 = min(bx0, ref[0]), max(bx1, ref[0])
                    by0, by1 = min(by0, ref[1]), max(by1, ref[1])
                x0 = max(x0, bx0 - m)
                x1 = min(x1, bx1 + m)
                y0 = max(y0, by0 - m)
                y1 = min(y1, by1 + m)
            else:
                gcmd.respond_info("LiDAR mesh: no objects defined, whole bed")
        x0, x1 = o.get("x0", x0), o.get("x1", x1)
        y0, y1 = o.get("y0", y0), o.get("y1", y1)

        def widen(a, b, lo, hi, size=20.0):
            # bicubic needs 4 points a side: keep at least 20mm, this axis
            # only, inside what the LiDAR sees (it still holds a..b, so
            # the objects and the zero reference stay in)
            if b - a >= size:
                return a, b
            c = (a + b) / 2.0
            a, b = c - size / 2.0, c + size / 2.0
            if a < lo:
                a, b = lo, lo + size
            if b > hi:
                a, b = max(lo, hi - size), hi
            return a, b
        x0, x1 = widen(x0, x1, lim[0], lim[1])
        y0, y1 = widen(y0, y1, lim[2], lim[3])
        return x0, x1, y0, y1

    def _counts(self, o, n, x0, x1, y0, y1, full_x, full_y):
        # the level's spacing over the whole bed, fewer points on a smaller
        # area (4 to mesh_max_count)
        def cnt(size, full):
            return max(4, min(n, int(round(size / (full / (n - 1)))) + 1))
        nx = o.get("count_x", cnt(x1 - x0, full_x))
        ny = o.get("count_y", cnt(y1 - y0, full_y))
        m = self.mesh_max_count
        return min(max(nx, 4), m), min(max(ny, 4), m)

    # what is read from the service's mesh replies: the reply holds a
    # result; an ok result its matrix and range, a fine one (levels 4, 5)
    # also tilt and seams, and the touch correction and the two-direction
    # lag when they are there
    SVC_RESULT = (("result", dict),)
    MESH_SPEC = (("matrix", list, 1), ("range", lidar_checks.NUMBER))
    MESH_FINE_SPEC = (("tilt", lidar_checks.NUMBER), ("seams", list))
    MESH_CORRECTION_SPEC = (
        ("correction", dict), ("correction.order", int),
        ("correction.loo_rms", lidar_checks.NUMBER),
        ("correction.touches", list), ("correction.loo", dict),
        ("correction.drift_per_min", lidar_checks.NUMBER))
    MESH_LAG_SPEC = (("lag", dict), ("lag.shift", lidar_checks.NUMBER),
                     ("lag.rms", lidar_checks.NUMBER))

    def _mesh_result_checked(self, res, fine):
        """An ok mesh result has what _mesh and MESH_BENCHMARK read, else
        command_error ("bad reply")."""
        spec = self.MESH_SPEC + (self.MESH_FINE_SPEC if fine else ())
        if res.get("correction"):
            spec += self.MESH_CORRECTION_SPEC
        if res.get("spread") is not None:
            spec += (("spread", lidar_checks.NUMBER),)
        return self._reply_checked("mesh_fine" if fine else "mesh_fast",
                                   res, spec)

    def _mesh(self, gcmd, o):
        """One LiDAR mesh with options o (LIDAR_BED_MESH, MESH_BENCHMARK).
        Returns the service's result plus "seconds"."""
        level = o["level"]
        name, n, cspeed, dn, dframes, dspeed = self.LEVELS[level]
        fine = level >= 4
        z = o["z"]
        x0, x1, y0, y1 = self._area(gcmd, o, fine)
        dwell = o["motion"] == "dwell"
        if not fine and dwell:
            n = dn
        ax0, ax1, ay0, ay1 = self._laser_area(z)
        if fine:
            ax0, ax1 = self._fine_x(z)
        nx, ny = self._counts(o, n, x0, x1, y0, y1, ax1 - ax0, ay1 - ay0)
        xs, ys = self._grid(x0, x1, nx), self._grid(y0, y1, ny)
        twist, yt, tnote = self._lidar_tables() if o["twist"] else (
            None, None, "")
        if tnote:
            gcmd.respond_info("LiDAR mesh: tables for %s" % (tnote,))
        if yt:
            twist = dict(twist or {}, ys=yt["ys"], ycomp=yt["comp"])
        if twist is None and o["twist"]:
            gcmd.respond_info(
                "LiDAR mesh: no LiDAR twist table yet (LIDAR_MESH_"
                "CALIBRATION), the mesh keeps the X-beam twist (~0.2mm across X)"
                + ("; the touches correct it" if level == 5 else ""))
        elif yt is None and o["twist"]:
            gcmd.respond_info(
                "LiDAR mesh: no Y table yet (LIDAR_MESH_CALIBRATION), the mesh"
                " can be tilted along Y by ~10-20 um/100mm"
                + ("; the touches correct it" if level == 5 else ""))
        bm = self.printer.lookup_object("bed_mesh")
        start = self.reactor.monotonic()
        # the scan moves must not follow the old mesh; a mesh that fails
        # leaves the old one active, as before the command
        old_mesh = bm.get_mesh()
        bm.set_mesh(None)
        loaded = False
        try:
            how = name
            if fine:
                res = self._mesh_fine(gcmd, o, xs, ys, z, twist, level == 5)
                how += " (strips, STEP %.1f)" % (o.get("step", 2.0),)
            elif dwell:
                # one scan along a path through the grid points (serpentine
                # by columns), FRAMES frames 1mm apart in Y standing at each
                frames = o.get("frames", dframes)
                speed = o.get("speed", dspeed)
                self._check_reach(gcmd, [(x, y0, x, y1) for x in xs] + [
                    (a, y, b, y) for a, b in zip(xs, xs[1:])
                    for y in (y0, y1)], z)
                path = []
                for i, x in enumerate(xs):
                    for y in (ys if i % 2 == 0 else ys[::-1]):
                        path += [(x, y + k - (frames - 1) / 2.0)
                                 for k in range(frames)]
                rows, secs, missed = self._scan_dwell(
                    "mesh_fast", xs[0], y0, y1, 1.0, z, path=path, speed=speed)
                res = self._svc_checked(
                    {"cmd": "mesh_fast", "scan": "mesh_fast", "xs": xs,
                     "ys": ys, "half_x": o["half_x"],
                     "half_y": o.get("half_y", 1.5), "twist": twist},
                    self.SVC_RESULT, timeout=60.0)["result"]
                res["missed"] = missed
                how += " (dwell, %d frame%s at %.0fmm/s)" % (
                    frames, "s" if frames > 1 else "", speed)
            else:
                speed = o.get("speed", cspeed)
                self._check_reach(gcmd, [(x, y0, x, y1) for x in xs] + [
                    (a, y, b, y) for a, b in zip(xs, xs[1:])
                    for y in (y0, y1)], z)
                kept, dropped = self._scan_moving(
                    "mesh_fast", xs, y0, y1, z, speed, o.get("both_ways", 0),
                    gcmd)
                res = self._svc_checked(
                    {"cmd": "mesh_fast", "scan": "mesh_fast", "xs": xs,
                     "ys": ys, "half_x": o["half_x"],
                     "half_y": o.get("half_y", 1.5), "twist": twist},
                    self.SVC_RESULT, timeout=60.0)["result"]
                res.update({"kept": kept, "dropped": dropped})
                how += " (continuous at %.0fmm/s, %d frames, %d dropped)" % (
                    speed, kept, dropped)
                lag = res.get("lag")
                if lag:
                    self._reply_checked("mesh_fast", res, self.MESH_LAG_SPEC)
                    gcmd.respond_info(
                        "LiDAR mesh: the two directions agree best shifted by"
                        " %+.2fmm (%.4fs at %.0fmm/s; rms %.0f -> %.0f um):"
                        " moving_lag %+.4f" % (
                            lag["shift"], lag["shift"] / speed, speed,
                            (lag["rms0"] or 0) * 1000, lag["rms"] * 1000,
                            self.moving_lag + lag["shift"] / speed))
            if not res.get("ok"):
                raise gcmd.error("LiDAR mesh: %s" % (res.get("reason"),))
            self._mesh_result_checked(res, fine)
            self._load_mesh(gcmd, bm, o["profile"], xs, ys, res["matrix"])
            loaded = True
        finally:
            if not loaded:
                bm.set_mesh(old_mesh)
        secs = self.reactor.monotonic() - start
        res["seconds"] = round(secs, 1)
        self.last_result = res
        info = {"method": "lidar level %d %s" % (level, how),
                "twist": bool(twist), "seconds": round(secs, 1),
                "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
        extra = ""
        if fine:
            extra = (", profile tilt %.4f mm/mm, seams %s (X, step um,"
                     " spread um), height map %s" % (res["tilt"], res["seams"],
                                              res.get("map_file")))
        elif res.get("spread") is not None:
            extra = ", frame spread %.0f um" % (res["spread"] * 1000.0,)
        c = res.get("correction")
        if c:
            info["loo_um"] = round(c["loo_rms"] * 1000.0, 1)
            extra += (", nozzle correction order %d, LOO rms %.1f um at %d"
                      " touches (orders: %s), drift %+.1f um/min" % (
                          c["order"], c["loo_rms"] * 1000.0,
                          len(c["touches"]), ", ".join(
                              "%s: %.1f" % (k, v * 1000.0)
                              for k, v in sorted(c["loo"].items())),
                          c["drift_per_min"] * 1000.0))
        self.mesh_info[o["profile"]] = info
        gcmd.respond_info(
            "LiDAR mesh level %d %s: %dx%d points X%.0f-%.0f Y%.0f-%.0f,"
            " range %.3fmm, %.0fs%s%s" % (
                level, how, nx, ny, x0, x1, y0, y1, res["range"], secs,
                "" if twist else ", NO twist table", extra))
        return res

    def _wait_nozzle(self, temp):
        """Set the nozzle to temp and wait until it is there, cooling
        included (lidar_checks.nozzle_wait_script)."""
        heater = self.printer.lookup_object("toolhead").get_extruder() \
            .get_heater()
        cur = heater.get_temp(self.reactor.monotonic())[0]
        self.gcode.run_script_from_command(
            lidar_checks.nozzle_wait_script(cur, temp))

    def _mesh_fine(self, gcmd, o, xs, ys, z, twist, touch):
        # strips that use the whole laser line (+-14mm), side by side,
        # covering the mesh area
        x0, x1, y0, y1 = xs[0], xs[-1], ys[0], ys[-1]
        rx1 = min(self._laser_area(z)[1], self._reach_x(y0, y1, z, 0.3)[1])
        # the first strip's line starts at the fine area's left edge
        sx0 = o.get("strip_x0", max(x0 + 13.5, min(
            self._fine_x(z)[0] + 14.0, rx1)))
        sx1 = o.get("strip_x1", min(max(x1 - 13.5, sx0), rx1))
        ns = o.get("strips", max(1, int(math.ceil((sx1 - sx0) / 28.0)) + 1))
        step = o.get("step", 2.0)
        half_y = o.get("half_y", 2.0)
        sxs = self._grid(sx0, sx1, ns) if ns > 1 else [(sx0 + sx1) / 2]
        if ns > 1 and sxs[1] - sxs[0] > 28.5:
            raise gcmd.error("LiDAR: strips more than 28.5mm apart leave"
                             " gaps (the line is ~28mm wide)")
        self._check_reach(gcmd, [(x, y0, x, y1) for x in sxs], z)
        if touch:
            self._touch_ready(gcmd)
            # the nozzle heats for the touches while the LiDAR scans
            self._touch_heat(wait=False)
        for i, x in enumerate(sxs):
            name = "mesh_s%02d" % (i,)
            a, b = (y0, y1) if i % 2 == 0 else (y1, y0)
            rows, secs, missed = self._scan_dwell(name, x, a, b, step, z)
            self._svc({"cmd": "mesh_strip", "mesh": "fine",
                       "scan": name, "first": i == 0}, timeout=60.0)
            gcmd.respond_info("LiDAR mesh: strip %d/%d at X%.1f, %.0fs"
                              % (i + 1, ns, x, secs))
        touches = None
        if touch:
            n = o.get("touches", 5)
            m = 5.0
            tx = self._grid(x0 + m, x1 - m, n)
            ty = self._grid(y0 + m, y1 - m, n)
            run = self.gcode.run_script_from_command
            self._touch_heat(wait=True, wipe=o.get("wipe", 1))
            spots = [(x, y) for i, x in enumerate(tx)
                     for y in (ty if i % 2 == 0 else ty[::-1])]
            touches = self.touch_grid(gcmd, spots, o.get("samples", 3),
                                      o.get("bed_off", 1))
        ext, bed = self._temps()
        sv = self._saved()
        ps = self.printer.lookup_object("print_stats", None)
        meta = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "extruder": ext, "bed": bed, "z": z, "step": step,
                "twist": twist, "level": o["level"],
                "mesh_xs": xs, "mesh_ys": ys,
                "filament": sv.get("filament_type"),
                "file": ps.get_status(self.reactor.monotonic()).get(
                    "filename") if ps is not None else None}
        return self._svc_checked(
            {"cmd": "mesh_fine", "mesh": "fine", "xs": xs, "ys": ys,
             "x_dir": self.x_dir, "half_x": o["half_x"], "half_y": half_y,
             "twist": twist, "meta": meta, "touches": touches,
             "max_order": o.get("max_order", 3)},
            self.SVC_RESULT, timeout=180.0)["result"]

    def touch_grid(self, gcmd, spots, samples=3, bed_off=1, ref=None,
                   ref_every=6):
        """Nozzle touches (_touch) at spots [(x, y)], nozzle coordinates,
        bed mesh off. Every ref_every spots, and at the start and the end,
        the reference spot (zero_reference_position) once more: the drift
        in time between them comes off later (drift_fit). bed_off: the bed
        heater off just for each touch (its switching disturbs the load
        cells; a few seconds don't cool the bed). Returns [(x, y, z, time,
        is_ref)]."""
        self._touch_ready(gcmd)
        zt = self._touch_start_z()
        bm = self.printer.lookup_object("bed_mesh")
        if ref is None:
            ref = bm.bmc.zero_ref_pos
        if ref is None:
            ax0, ax1, ay0, ay1 = self._laser_area(self.scan_z)
            ref = (round((ax0 + ax1) / 2.0, 3), round((ay0 + ay1) / 2.0, 3))
        ref = list(ref)
        self._check_reach(gcmd, [self._touch_xy(x, y) * 2
                                 for x, y in spots + [ref]])
        heater = self.printer.lookup_object("heater_bed", None)
        target = heater.get_status(self.reactor.monotonic())["target"] \
            if heater is not None else 0.0
        off = on = ""
        if bed_off and target > 0:
            off = "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0\nG4 P300\n"
            on = "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=%.1f\n" % (
                target,)
        run = self.gcode.run_script_from_command
        old = bm.get_mesh()
        bm.set_mesh(None)
        out = []
        order = [tuple(ref)]
        for i, p in enumerate(spots):
            if i and i % ref_every == 0:
                order.append(tuple(ref))
            order.append(p)
        order.append(tuple(ref))
        try:
            run("G90\nG0 Z5 F900")
            # the first nozzle tap after a wipe reads off: throw it away
            run("G0 X%.2f Y%.2f F9000\nG0 Z%.2f F900\n%s" % (
                self._touch_xy(*ref) + (zt, off)))
            self._touch(1)
            run("%sG0 Z5 F900" % (on,))
            for k, (x, y) in enumerate(order):
                run("G0 Z5 F900\nG0 X%.2f Y%.2f F9000\nG0 Z%.2f F900\n%s" % (
                    self._touch_xy(x, y) + (zt, off)))
                nz = self._touch(samples)
                run("%sG0 Z5 F900" % (on,))
                out.append((x, y, nz, self.reactor.monotonic(),
                            (x, y) == tuple(ref)))
                gcmd.respond_info("  touch %d/%d X%.1f Y%.1f: z %.4f" % (
                    k + 1, len(order), x, y, nz))
        finally:
            if on:
                run(on)
            bm.set_mesh(old)
        return out

    def _bed_restore(self, heater, target, on):
        try:
            now = heater.get_status(self.reactor.monotonic()).get("target")
            if now != target:
                self.gcode.run_script_from_command(on.strip())
        except self.printer.command_error:
            logging.exception("lidar: bed heater restore failed")

    def _scan_moving(self, name, xs, y0, y1, z, speed, both_ways=0,
                     gcmd=None):
        """Columns at laser X xs from y0 to y1 (serpentine; both_ways: each
        column there and back), at constant speed, frames streamed. Each
        frame covers a window before it arrives (LIDAR_TIMING, + moving_lag)
        and is kept if the toolhead stood still or moved along Y at the full
        speed for all of it, at the middle of where it looked (trapq); the
        others (speeding up, slowing down, X steps) are dropped. The ends of
        every column stand still for one whole frame. Returns (kept,
        dropped).

        The trapq only answers from its history, and a move gets there once
        it is finalized, which for a long cruise is near its end: asked
        earlier, it answers with the previous move clamped at its end (the
        end of the speed-up, 0.4 mm into the column, at full speed). Frames
        therefore wait until the history covers their window (2026-10-29:
        without this the first half of every column was put at its start,
        stripes alternating by column).

        A column that got (almost) no frames (2026-11-17: a driver timeout
        and module re-init during the first column) is scanned once more in
        the same scan, its frames added to the few it has."""
        toolhead = self.printer.lookup_object("toolhead")
        mcu = self.printer.lookup_object("mcu")
        trapq = self._toolhead_trapq()
        period, lo, hi, src = self._timing(self.scan_level)
        ref = self._timing_ref(self.scan_level)
        lag = self.moving_lag
        xo, yo = self._xo(z), self._yo(z)
        hold = period + (hi - lo) + 2 * self.dwell_margin + \
            self.dwell_settle + 0.05
        f, travel = speed * 60.0, max(speed, 150.0) * 60.0

        def column(i):
            """Start, end and moves of column i (from its start)."""
            a, b = (y0, y1) if i % 2 == 0 else (y1, y0)
            legs = [b, a] if both_ways else [b]
            cmds = ["G4 P%.0f" % (hold * 1000.0,)]
            for e in legs:
                cmds += ["G0 Y%.3f F%.0f" % (e - yo, f),
                         "G4 P%.0f" % (hold * 1000.0,)]
            return a, legs[-1], cmds
        todo = []
        for i, x in enumerate(xs):
            a, here, cmds = column(i)
            if i:
                todo.append("G0 X%.3f Y%.3f F%.0f" % (x - xo, a - yo,
                                                      travel))
            todo += cmds
        head = ('{"cmd": "frame", "name": %s, "x": %%.3f, "y": %%.3f,'
                ' "span": %%.3f, "dir": %%d, "t": %%.4f, "raw": '
                % (json.dumps(name),))
        end = []
        move_end = [0.0]   # print time the last queued G0 ends
        pending = []       # (arrival, raw): waiting for the trapq history
        count = [0, 0]     # kept, dropped
        per_col = dict((x, 0) for x in xs)    # kept per column

        def feed(ahead=1.0):
            now = mcu.estimated_print_time(self.reactor.monotonic())
            while todo and toolhead.get_last_move_time() - now < ahead:
                cmd = todo.pop(0)
                self.gcode.run_script_from_command(cmd)
                if cmd.startswith("G0"):
                    move_end[0] = toolhead.get_last_move_time()
                if not todo:
                    end.append(toolhead.get_last_move_time())

        def place(arrival, raw):
            w0, w1 = arrival - hi + lag, arrival - lo + lag
            ps = [trapq.get_trapq_position(w) for w in
                  (w0, (w0 + w1) / 2, w1)]
            # error replies (no points) are dropped too
            ok = all(p is not None for p, v in ps) and self._frame_ok(raw)
            still = mv = False
            if ok:
                ps = [(self._unskewed(p), v) for p, v in ps]
                p0, p1 = ps[0][0], ps[2][0]
                vs = [v for p, v in ps]
                still = max(vs) < 1e-6 and abs(p0[1] - p1[1]) < 1e-4
                # moving: full speed over the whole window, and it really
                # moved that far (a clamped answer has the speed, not the
                # distance)
                run = speed * (w1 - w0)
                mv = (min(vs) > 0.97 * speed and max(vs) < 1.03 * speed
                      and abs(p0[0] - p1[0]) < 1e-3
                      and abs(abs(p1[1] - p0[1]) - run) < 0.1 * run + 0.05)
                lx = (p0[0] + p1[0]) / 2 + xo
                col = min(xs, key=lambda c: abs(c - lx))
                ok = (still or mv) and abs(col - lx) < 0.05
            if ok:
                ly = (p0[1] + p1[1]) / 2 + yo
                d = 0 if still else (1 if p1[1] > p0[1] else -1)
                self._svc_send((head % (
                    col, ly, abs(p1[1] - p0[1]), d, arrival)).encode()
                    + raw.replace(b"\n", b" ") + b"}\n")
                count[0] += 1
                per_col[col] += 1
            else:
                count[1] += 1

        def flush(final=False):
            # place the frames whose window the history covers by now
            horizon = self._trapq_horizon(trapq)
            while pending and (final or (
                    horizon is not None and
                    pending[0][0] - lo + lag <= horizon)):
                place(*pending.pop(0))

        in_flight = [False]

        def sweep():
            # stream frames while the moves in todo run
            self._send(frame_msg)
            in_flight[0] = True
            feed()
            while True:
                raw, t = self._recv(5.0)
                in_flight[0] = False
                arrival = mcu.estimated_print_time(
                    self._frame_time(raw, t, ref))
                last = bool(end) and arrival - hi > end[0]
                if not last:
                    self._send(frame_msg)
                    in_flight[0] = True
                feed()
                pending.append((arrival, raw))
                flush()
                if last:
                    break
            toolhead.wait_moves()
            # the last move reaches the history shortly after it ended;
            # after it the toolhead stands still, so what is left can go
            stop = self.reactor.monotonic() + 3.0
            while pending and self.reactor.monotonic() < stop:
                h = self._trapq_horizon(trapq)
                if h is not None and h >= move_end[0] - 1e-6:
                    break
                self.reactor.pause(self.reactor.monotonic() + 0.05)
            flush(final=True)

        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=_lidar_scan")
        try:
            # setup inside the try: RESTORE_GCODE_STATE also when it fails
            self.gcode.run_script_from_command(
                "G90\nG0 Z%.3f F600\nG0 X%.3f Y%.3f F%.0f" % (
                    z, xs[0] - xo, y0 - yo, travel))
            toolhead.wait_moves()
            self._job_exposure()
            self._svc({"cmd": "begin", "name": name, "x": xs[0], "z": z,
                       "x_dir": self.x_dir, "x_offset": xo, "y_offset": yo,
                       "captures": 1, "level": self.scan_level, "path": []})
            self._note_scan(name)
            frame_msg = self._frame_msg()
            try:
                sweep()
                # columns with (almost) no frames: once more, from where the
                # toolhead is along its end row (y0 or y1), then along the
                # column to its start: only paths _check_reach passed
                hx = xs[-1]
                for x in poor_columns(xs, per_col):
                    a, end_y, cmds = column(xs.index(x))
                    if gcmd is not None:
                        self._check_reach(gcmd, [(hx, here, x, here),
                                                 (x, here, x, a)], z)
                    n0 = per_col[x]
                    todo[:] = ["G0 X%.3f Y%.3f F%.0f" % (
                        x - xo, here - yo, travel), "G0 Y%.3f F%.0f" % (
                        a - yo, travel)] + cmds
                    del end[:]
                    sweep()
                    hx, here = x, end_y
                    msg = "LiDAR mesh: rescanned X%.1f (%d frames)" % (
                        x, per_col[x] - n0)
                    if gcmd is not None:
                        gcmd.respond_info(msg)
                    logging.info("lidar: %s", msg)
            except OSError as e:
                in_flight[0] = False
                raise self._driver_error(e)
        finally:
            if in_flight[0]:
                try:
                    self._recv(5.0)
                except OSError:
                    self._close()
            self._scan_end(name)
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=_lidar_scan")
        return count[0], count[1]

    def _trapq_horizon(self, trapq):
        """Print time up to which the trapq's history is complete: the end
        of its newest finalized move (None if empty)."""
        f = getattr(trapq, "history_end", None)
        if f is not None:       # the offline simulator
            return f()
        try:
            from klippy import chelper      # Kalico
        except ImportError:
            import chelper                  # mainline: klippy/ on sys.path
        ffi_main, ffi_lib = chelper.get_ffi()
        data = ffi_main.new("struct pull_move[1]")
        if not ffi_lib.trapq_extract_old(trapq.trapq, data, 1, 0.0, 1e30):
            return None
        return data[0].print_time + data[0].move_t

    # ------------------------------------------------------- compare/bench
    def _zmesh(self, bm, name):
        """A profile (or "active") as a Kalico ZMesh."""
        if name == "active":
            m = bm.get_mesh()
            if m is None:
                raise self.printer.command_error("no active mesh")
            return m
        prof = bm.pmgr.get_profiles().get(name)
        if prof is None:
            raise self.printer.command_error("no mesh profile %s" % (name,))
        mod = sys.modules[type(bm).__module__]
        z = mod.ZMesh(prof["mesh_params"], name)
        z.build_mesh([list(r) for r in prof["points"]])
        return z

    def compare(self, bm, a, b, step=10.0):
        """mesh_stats of profile a - profile b over their overlap, on a
        step mm grid (~0.12ms per point on the K1)."""
        za, zb = self._zmesh(bm, a), self._zmesh(bm, b)
        pa, pb = za.get_mesh_params(), zb.get_mesh_params()
        x0, x1 = max(pa["min_x"], pb["min_x"]), min(pa["max_x"], pb["max_x"])
        y0, y1 = max(pa["min_y"], pb["min_y"]), min(pa["max_y"], pb["max_y"])
        if x1 - x0 < step or y1 - y0 < step:
            raise self.printer.command_error(
                "meshes %s and %s don't overlap" % (a, b))
        nx = int((x1 - x0) / step) + 1
        ny = int((y1 - y0) / step) + 1
        pts = []
        for j in range(ny):
            y = y0 + (y1 - y0) * j / max(ny - 1, 1)
            for i in range(nx):
                x = x0 + (x1 - x0) * i / max(nx - 1, 1)
                pts.append((x, y, za.calc_z(x, y) - zb.calc_z(x, y)))
            self._yield()
        st = mesh_stats(pts)
        st["area"] = [round(x0, 1), round(x1, 1), round(y0, 1), round(y1, 1)]
        return st

    def _info(self, name):
        i = self.mesh_info.get(name)
        if i:
            return "%s: %s, %s" % (name, i["method"], i["time"])
        return "%s: not made this session (method unknown)" % (name,)

    desc_MESH_COMPARE = "Compare two bed mesh profiles (A - B)"

    def cmd_MESH_COMPARE(self, gcmd):
        bm = self.printer.lookup_object("bed_mesh")
        a, b = gcmd.get("A"), gcmd.get("B", "active")
        try:
            st = self.compare(bm, a, b, gcmd.get_float("STEP", 10.0,
                                                       minval=2.0))
        except self.printer.command_error as e:
            raise gcmd.error("MESH_COMPARE: %s" % (e,))
        tw = self._probe_twist_on()
        gcmd.respond_info(
            "MESH_COMPARE %s - %s over X%.0f-%.0f Y%.0f-%.0f (%d points):\n"
            "  offset %+.1f um, plane X %+.1f Y %+.1f um/100mm\n"
            "  after the offset: rms %.1f um, max %.1f um\n"
            "  after the plane:  rms %.1f um, max %.1f um\n"
            "  worst (X, Y, um): %s\n  %s\n  %s\n"
            "  axis twist compensation (probe meshes) is %s now" % (
                a, b, st["area"][0], st["area"][1], st["area"][2],
                st["area"][3], st["n"], st["offset"] * 1000,
                st["plane_x"] * 1000, st["plane_y"] * 1000, st["rms"] * 1000,
                st["max"] * 1000, st["rms_plane"] * 1000,
                st["max_plane"] * 1000, ", ".join(
                    "(%.0f, %.0f, %+.0f)" % (x, y, v * 1000)
                    for x, y, v in st["worst"]),
                self._info(a), self._info(b), "ON" if tw else "OFF"))
        self.last_result = dict(st, a=a, b=b)

    desc_MESH_BENCHMARK = ("Run several bed mesh methods on one area, judge"
                           " them against a nozzle-touch grid")

    def cmd_MESH_BENCHMARK(self, gcmd):
        """METHODS (comma list): probe, 1-5 (LiDAR levels), cont<speed>
        (level 2 grid moving at that speed), dwell<level>, repeat<level>.
        Then a TRUTH x TRUTH grid of nozzle touches (held out: level 5's own
        touches are not scored) judges every mesh; the run goes to the helper
        as JSON + HTML (benchmarks/)."""
        if not self.service:
            raise gcmd.error("MESH_BENCHMARK needs the lidar service")
        methods = [m.strip().lower() for m in gcmd.get(
            "METHODS", "probe,1,2,3,4,5,repeat2").split(",") if m.strip()]
        nt = gcmd.get_int("TRUTH", 6, minval=0, maxval=10)
        if nt or "5" in methods:
            self._touch_ready(gcmd)
        area = self._bench_area(gcmd, methods)
        if nt == 1:
            raise gcmd.error("MESH_BENCHMARK: TRUTH is 0 (no touches) or"
                             " 2-10")
        # every method checked before the first one runs
        plans = []
        for m in methods:
            o = None
            try:
                if m == "probe":
                    pass
                elif m.startswith("cont"):
                    o = {"level": 2, "speed": float(m[4:])}
                    if not o["speed"] > 0:
                        raise ValueError(m)
                elif m.startswith("dwell"):
                    o = {"level": int(m[5:]), "motion": "dwell"}
                elif m.startswith("repeat"):
                    o = {"level": int(m[6:])}
                elif m in ("1", "2", "3", "4", "5"):
                    o = {"level": int(m)}
                else:
                    raise ValueError(m)
            except ValueError:
                o = {"level": None}
            if o is not None and o["level"] not in self.LEVELS:
                raise gcmd.error("MESH_BENCHMARK: unknown method %s (probe,"
                                 " 1-5, cont<speed>, dwell<level>,"
                                 " repeat<level>)" % (m,))
            plans.append((m, o))
        bm = self.printer.lookup_object("bed_mesh")
        run = self.gcode.run_script_from_command
        stamp = time.strftime("%Y%m%d-%H%M%S")
        done = []      # (name, profile, seconds, note, own touches)
        for m, mo in plans:
            t0 = self.reactor.monotonic()
            note, own = "", []
            if m == "probe":
                prof = "bench_probe"
                run("BED_MESH_CALIBRATE PROFILE=%s MESH_MIN=%.1f,%.1f"
                    " MESH_MAX=%.1f,%.1f PROBE_COUNT=12,12" % (
                        prof, area["x0"], area["y0"], area["x1"],
                        area["y1"]))
                tw = self._probe_twist_on()
                note = "axis twist compensation %s" % (
                    "ON" if tw else "OFF (carries the X-beam twist)")
                self.mesh_info[prof] = {
                    "method": "probe 12x12, " + note,
                    "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
            else:
                o = dict(area, z=self.scan_z, half_x=3.0, twist=1,
                         adaptive=0, motion="continuous")
                o.update(mo)
                prof = "bench_L" + m if m in ("1", "2", "3", "4", "5") \
                    else "bench_" + m
                o["profile"] = prof
                res = self._mesh(gcmd, o)
                if o["level"] == 5 and res.get("correction"):
                    own = [(t[0], t[1]) for t in res["correction"]["touches"]]
                    note = "LOO %.1f um" % (
                        res["correction"]["loo_rms"] * 1000,)
            done.append((m, prof, self.reactor.monotonic() - t0, note, own))
        truth = []
        if nt:
            # the judge: its own grid, inset differently from level 5's
            tx = self._grid(area["x0"] + 12.0, area["x1"] - 12.0, nt)
            ty = self._grid(area["y0"] + 12.0, area["y1"] - 12.0, nt)
            spots = [(x, y) for i, x in enumerate(tx)
                     for y in (ty if i % 2 == 0 else ty[::-1])]
            tch = self.touch_grid(gcmd, spots)
            refs = [(t[3], t[2]) for t in tch if t[4]]
            z0, k = drift_fit(refs)
            t0 = refs[0][0] if refs else 0.0
            truth = [(x, y, z - k * (t - t0)) for x, y, z, t, r in tch
                     if not r]
        out = []
        first = {}
        for m, prof, secs, note, own in done:
            zm = self._zmesh(bm, prof)
            p = zm.get_mesh_params()
            e = {"name": m, "profile": prof, "time": round(secs, 1),
                 "note": note, "xs": self._grid(p["min_x"], p["max_x"],
                                                p["x_count"]),
                 "ys": self._grid(p["min_y"], p["max_y"], p["y_count"]),
                 "matrix": zm.get_probed_matrix()}
            held = [(x, y, z) for x, y, z in truth
                    if all(abs(x - a) > 3 or abs(y - b) > 3 for a, b in own)
                    and p["min_x"] <= x <= p["max_x"]
                    and p["min_y"] <= y <= p["max_y"]]
            if len(held) >= 4:
                d = [(x, y, z - zm.calc_z(x, y)) for x, y, z in held]
                e["vs_nozzle"] = mesh_stats(d)
                mu = e["vs_nozzle"]["offset"]
                e["touch_res"] = [(x, y, round(v - mu, 5)) for x, y, v in d]
            if m != "probe" and any(x[0] == "probe" for x in done):
                e["vs_probe"] = self.compare(bm, prof, "bench_probe")
            lv = m[6:] if m.startswith("repeat") else None
            if lv and lv in first:
                e["repeat"] = self.compare(bm, prof, first[lv])
            if m in ("1", "2", "3", "4", "5"):
                first[m] = prof
            out.append(e)
            gcmd.respond_info(
                "MESH_BENCHMARK %-8s %5.0fs  vs nozzle %s  vs probe %s%s" % (
                    m, secs, "rms %.1f max %.1f um" % (
                        e["vs_nozzle"]["rms"] * 1000,
                        e["vs_nozzle"]["max"] * 1000)
                    if "vs_nozzle" in e else "-",
                    "rms %.1f um" % (e["vs_probe"]["rms"] * 1000,)
                    if "vs_probe" in e else "-",
                    "  repeat rms %.1f um" % (e["repeat"]["rms"] * 1000,)
                    if "repeat" in e else ""))
        ext, bed = self._temps()
        ref = "5" if "5" in methods else ("probe" if "probe" in methods
                                          else None)
        rep = self._svc({"cmd": "benchmark_save", "run": {
            "stamp": stamp, "area": area, "extruder": ext, "bed": bed,
            "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "ref": ref,
            "truth": [list(t) for t in truth], "methods": out,
            "summary": "bed %s C, extruder %s C, %d nozzle touches" % (
                bed, ext, len(truth))}}, timeout=60.0)
        gcmd.respond_info("MESH_BENCHMARK saved: %s" % (rep["html"],))

    def _load_mesh(self, gcmd, bm, profile, xs, ys, matrix):
        """Make the matrix Klipper's active mesh and save it as a profile
        for this session (SAVE_CONFIG keeps it), like BED_MESH_CALIBRATE."""
        mod = sys.modules[type(bm).__module__]
        cfg = bm.bmc.orig_config
        algo = cfg["algo"]
        if algo == "lagrange" and max(len(xs), len(ys)) > 6:
            algo = "bicubic"
        params = {"min_x": xs[0], "max_x": xs[-1], "min_y": ys[0],
                  "max_y": ys[-1], "x_count": len(xs), "y_count": len(ys),
                  "mesh_x_pps": cfg["mesh_x_pps"],
                  "mesh_y_pps": cfg["mesh_y_pps"],
                  "algo": algo if max(cfg["mesh_x_pps"],
                                      cfg["mesh_y_pps"]) else "direct",
                  "tension": cfg["tension"]}
        z_mesh = mod.ZMesh(params, profile)
        # the learned first-layer map, before the mesh is made
        # relative to the zero reference; not on MESH_BENCHMARK's meshes
        # (they are judged against nozzle touches)
        if not str(profile).startswith("bench_"):
            matrix = self._corrmap_apply(gcmd, xs, ys, matrix)
        # relative to where Z is homed, like the probe's mesh (the LiDAR
        # has no absolute height)
        ref = bm.bmc.zero_ref_pos
        inside = ref is not None and xs[0] <= ref[0] <= xs[-1] and \
            ys[0] <= ref[1] <= ys[-1]
        z0 = ref_height(xs, ys, matrix, ref) if inside else None
        if z0 is not None:
            matrix = [[v - z0 for v in r] for r in matrix]
        try:
            z_mesh.build_mesh([list(r) for r in matrix])
        except mod.BedMeshError as e:
            raise gcmd.error(str(e))
        if inside and z0 is None:
            z_mesh.set_zero_reference(*ref)
        elif not inside:
            gcmd.respond_info("LiDAR mesh: zero_reference_position not"
                              " inside the mesh, mesh relative to its median")
        bm.set_mesh(z_mesh)
        bm.save_profile(profile)

    def _learn_on(self):
        """The First_Layer_Learn switch, as _fl_feedback reads it."""
        return self._switch_on("First_Layer_Learn", "sw_first_layer_learn")

    def _corrmap_apply(self, gcmd, xs, ys, matrix):
        """matrix (rows = ys) minus the learned first-layer map of the job's
        plate when First_Layer_Learn is on: cells seen in >= 3 prints,
        mean removed, +-0.05 mm (lidar_checks.corrmap_grid). Any failure
        leaves the matrix as it is (one console line)."""
        try:
            if not self.service or not self._learn_on():
                return matrix
            plate = self._job_plate()
            rep = self._svc_checked({"cmd": "corrmap_get", "plate": plate},
                                    self.CORRMAP_SPEC, timeout=10.0)
            cell = float(rep["cell"])
            if not cell > 0:
                raise ValueError("cell %r" % (rep["cell"],))
            grid = lidar_checks.corrmap_grid(rep["cells"])
            out = [[v - lidar_checks.corrmap_at(grid, x, y, cell)
                    for x, v in zip(xs, row)] for y, row in zip(ys, matrix)]
            gcmd.respond_info("First-layer correction map: %d cells, plate %s"
                              % (len(grid), plate))
            # this job's mesh has the map taken off: its first-layer check
            # measures what is left (meta corrmap_applied, _fl_analyze)
            self.corrmap_applied = (self._job_key(), plate)
            return out
        except Exception as e:
            logging.exception("LiDAR: first-layer correction map")
            gcmd.respond_info("First-layer correction map skipped: %s" % (e,))
            return matrix

    CORRMAP_SPEC = (("cell", lidar_checks.NUMBER), ("cells", dict))

    desc_LIDAR_TWIST_CALIBRATE = ("Measure the LiDAR's X-beam twist (AXIS=X)"
                                  " or its error along Y (AXIS=Y) against"
                                  " nozzle touches (load cells)")

    def cmd_LIDAR_TWIST_CALIBRATE(self, gcmd):
        """At spots along X (one Y): the nozzle touches the bed with the load
        cells, then the laser looks at the same spot. The gantry tips the
        toolhead forward/back by an amount that changes along X; the LiDAR
        (21mm in front of the nozzle) reads that as height. LiDAR - nozzle
        relative to its mean is the correction LIDAR_BED_MESH takes off.
        AXIS=Y: the same at spots along Y (one X), saved as lidar_ytwist:
        LiDAR meshes were tilted along Y by 10-20 um/100mm against the
        nozzle and the probe (2026-10-29, 2026-11-01)."""
        if not self.service:
            raise gcmd.error("LiDAR: LIDAR_TWIST_CALIBRATE needs the lidar"
                             " service")
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        self._touch_ready(gcmd)
        zt = self._touch_start_z()
        z = gcmd.get_float("Z", self.scan_z)
        axis = gcmd.get("AXIS", "X").upper()
        if axis not in ("X", "Y"):
            raise gcmd.error("LiDAR: AXIS is X or Y")
        spots = self._twist_spots(gcmd, axis, z)
        # the coordinate along the measured axis
        k = 0 if axis == "X" else 1
        passes = gcmd.get_int("PASSES", 2, minval=1, maxval=4)
        samples = gcmd.get_int("SAMPLES", 3, minval=1)
        max_spread = gcmd.get_float("MAX_SPREAD", 0.04, above=0.0)
        apply = gcmd.get_int("APPLY", 1)
        # the bed heater switching disturbs the load cells: off just for
        # each touch (like touch_grid), so a hot bed stays at temperature
        bed_off = gcmd.get_int("BED_OFF", 1)
        heater = self.printer.lookup_object("heater_bed", None)
        target = heater.get_status(self.reactor.monotonic()).get(
            "target", 0.0) if heater is not None else 0.0
        off = on = ""
        if bed_off and target > 0:
            off = "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0\nG4 P300\n"
            on = "\nSET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=%.1f" % (
                target,)
        # the nozzle touches at (x, y), the laser looks at y-1..y+1
        self._check_reach(gcmd, [(x, y - 1.0, x, y + 1.0) for x, y in spots],
                          z)
        self._check_reach(gcmd, [self._touch_xy(x, y) * 2 for x, y in spots])
        bm = self.printer.lookup_object("bed_mesh")
        old_mesh = bm.get_mesh()
        gcode_move = self.printer.lookup_object("gcode_move")
        z_off = gcode_move.get_status(
            self.reactor.monotonic())["homing_origin"][2]
        run = self.gcode.run_script_from_command
        gcmd.respond_info("LiDAR twist (%s): %d spots X%.0f-%.0f Y%.0f-%.0f,"
                          " %d passes" % (
                              axis, len(spots), min(sp[0] for sp in spots),
                              max(sp[0] for sp in spots),
                              min(sp[1] for sp in spots),
                              max(sp[1] for sp in spots), passes))
        diffs = dict((sp, []) for sp in spots)
        dists = []
        bm.set_mesh(None)
        try:
            run("G90\nG0 Z5 F900")
            # the first nozzle tap after a wipe reads off: throw it away
            run("G0 X%.2f Y%.2f F9000\nG0 Z%.2f F900" % (
                self._touch_xy(*spots[0]) + (zt,)))
            self._touch(1)
            run("G0 Z5 F900")
            for p in range(passes):
                for x, y in (spots if p % 2 == 0 else spots[::-1]):
                    run("G0 Z5 F900\nG0 X%.2f Y%.2f F9000\nG0 Z%.2f F900\n"
                        "%s" % (self._touch_xy(x, y) + (zt, off)))
                    nz = self._touch(samples)
                    run("G0 Z5 F900%s" % (on,))
                    h = self.twist_reading(x, y, z)
                    diffs[(x, y)].append((self.reactor.monotonic(), h - nz))
                    # LiDAR distance with the nozzle tip on the surface
                    dists.append(-h - (z + z_off - nz))
                    gcmd.respond_info("  X%.1f Y%.1f: nozzle z %.4f, LiDAR"
                                      " %.4f" % (x, y, nz, h))
            run("G0 Z5 F900")
        finally:
            if on:
                # a failed touch skips the rest of its script, the "on"
                # line included: the bed back at its target
                self._bed_restore(heater, target, on)
            bm.set_mesh(old_mesh)
        vals, drift, spread = drift_fit_spots(diffs)
        means = [vals[sp] for sp in spots]
        avg = sum(means) / len(means)
        comp = [round(m - avg, 5) for m in means]
        along = [sp[k] for sp in spots]
        slope, err, sd = line_slope(spots, comp, k)
        c0 = sum(comp) / len(comp) - slope * sum(along) / len(along)
        gcmd.respond_info(
            "LiDAR twist (LiDAR - nozzle, um): %s; slope %+.1f +-%.1f"
            " um/100mm, scatter %.0f um; drift %+.1f um/min taken out, then"
            " pass spread %.3fmm" % (
                ", ".join("%s%.0f %+.0f" % (axis, a, c * 1000.0)
                          for a, c in zip(along, comp)),
                slope * 1e5, err * 1e5, sd * 1000.0, drift * 6e4, spread))
        if passes > 1 and spread > max_spread:
            raise gcmd.error("LiDAR twist: passes disagree by %.3fmm (more"
                             " than MAX_SPREAD), not saved" % (spread,))
        if axis == "X":
            self.twist_save(gcmd, along, comp, spots[0][1], z, spread, dists,
                            apply)
        else:
            # the straight line through all spots, at the ends of the range
            # (ytwist_at holds the end values beyond them)
            ye = [min(along), max(along)]
            line = [round(slope * a + c0, 5) for a in ye]
            self.twist_save(gcmd, ye, line, sorted(set(sp[0] for sp in spots)),
                            z, spread, dists, apply, axis,
                            extra={"slope": round(slope, 7),
                                   "slope_err": round(err, 7),
                                   "scatter": round(sd, 5)})

    desc_LIDAR_XY_CHECK = (
        "Check the X/Y belts and pulleys with photos of the empty plate"
        " (MOTOR=A, B or BOTH, ~11 min each; the bed mesh must be active)."
        " Reports only, nothing is changed")

    # the picture, mm to each side of its centre (31 x 23 mm), + the 3 mm its
    # centre lies beside the laser line
    XY_PICTURE = (16.0, 15.0)
    XY_EXPOSURES = (2000, 4000, 1000)

    def _xy_area(self, z):
        """Nozzle x0, x1, y0, y1 that keep the whole picture on the plate and
        the nozzle in its travel. The plate is taken to start 5 mm before
        mesh_min (without it: where the travel does, not below 0) and to end
        with the travel; mesh_max narrows the rows."""
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        x0, x1, y0, y1 = self._laser_area(z)
        out = []
        for i, (a, b) in enumerate(((x0, x1), (y0, y1))):
            edge = max(lo[i], 0.0) if self.mesh_min is None else \
                self.mesh_min[i] - 5.0
            half = self.XY_PICTURE[i]
            out += [max(a, edge + half), min(b, hi[i] - half)]
        x0, x1, y0, y1 = out
        y1 -= 2.0               # off keep-out zones that start at mesh_max
        r0, r1 = self._reach_x(y0, y1, z, 0.5)
        x0, x1 = max(x0, r0), min(x1, r1)
        xo, yo = self._xo(z), self._yo(z)
        return x0 - xo, x1 - xo, y0 - yo, y1 - yo

    def _xy_photo(self, req):
        """One photo for the helper; a second try, a lost picture must not
        end a 20 minute run."""
        try:
            return self._svc(req, timeout=60.0)
        except self.printer.command_error as e:
            self.gcode.respond_info("LiDAR XY check: %s, once more" % (e,))
            self.reactor.pause(self.reactor.monotonic() + 2.0)
        return self._svc(req, timeout=60.0)

    def cmd_LIDAR_XY_CHECK(self, gcmd):
        """The rows come from lidar_checks.xy_rows, one per motor. Every photo
        is taken standing still and matched on the helper while the head
        moves on; the verdict comes with xy_finish."""
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        if not self.service or self.svc_local:
            raise gcmd.error("LiDAR: LIDAR_XY_CHECK needs the helper on"
                             " another machine (numpy/PIL): its photo analysis"
                             " is too heavy for the printer itself")
        if not self._camera_ok():
            raise gcmd.error("LiDAR: LIDAR_XY_CHECK needs the camera"
                             " ([lidar] camera: False, or x_dir is not -1)")
        motor = gcmd.get("MOTOR", "BOTH").strip().upper()
        if motor not in ("A", "B", "BOTH"):
            raise gcmd.error("LiDAR: MOTOR=A, B or BOTH")
        step = gcmd.get_float("STEP", 3.0, minval=2.0, maxval=4.0)
        reverse = gcmd.get_int("REVERSE", 12, minval=0, maxval=40)
        keep = gcmd.get_int("KEEP", 0, minval=0, maxval=1)
        if self.printer.lookup_object("bed_mesh").get_mesh() is None:
            raise gcmd.error("LiDAR: LIDAR_XY_CHECK needs a bed mesh (LIDAR_BED"
                             "_MESH or BED_MESH_PROFILE LOAD=): the camera's"
                             " height changes the picture's scale")
        cfg = self.printer.lookup_object("configfile").get_status(
            self.reactor.monotonic()).get("settings", {})
        z = self.scan_z
        try:
            rows = lidar_checks.xy_rows(
                cfg.get("printer", {}).get("kinematics"), self._xy_area(z),
                step, reverse, "AB" if motor == "BOTH" else motor)
        except ValueError as e:
            raise gcmd.error("LiDAR XY check: %s" % (e,))
        for r in rows:
            a, b = r["lead"][0], r["points"][-1]
            self._check_reach(gcmd, [a + b])
            r["period"] = cfg.get(r["stepper"], {}).get("rotation_distance")
        job = time.strftime("xykeep_%Y%m%d-%H%M%S" if keep
                            else "xy_%Y%m%d-%H%M%S")
        photos = sum(len(r["points"]) + len(r["reverse"]) for r in rows) \
            + 2 * len(self.XY_EXPOSURES)
        self._svc({"cmd": "xy_begin", "job": job,
                   "diagonal": rows[0]["label"] == "X+Y"
                   or rows[0]["label"] == "X-Y",
                   "rows": [dict(((k, r[k]) for k in (
                       "motor", "stepper", "label", "k", "belt", "period")),
                       step=step) for r in rows]})
        gcmd.respond_info(
            "LiDAR XY check: motor %s, %d photos (~%.0f min); the plate must"
            " stay empty" % (" and ".join(r["motor"] for r in rows), photos,
                             photos * 5.0 / 60.0))
        run = self.gcode.run_script_from_command
        exposure = [self.XY_EXPOSURES[0]]

        def go(p, feed=3000, dwell=100):
            run("G1 X%.3f Y%.3f F%d\nM400\nG4 P%d" % (p[0], p[1], feed, dwell))

        def photo(kind, n, i, p, e=None):
            self._xy_photo({
                "cmd": "xy_photo", "job": job, "kind": kind, "row": n, "i": i,
                "name": "%s%d_%03d%s" % (kind, n, i, "" if e is None
                                         else "_%d" % (e,)),
                "x": p[0], "y": p[1], "z": z, "light": 1, "laser": 0,
                "exposure": exposure[0] if e is None else e})
        try:
            for n, r in enumerate(rows):
                run("G90\nG1 Z10 F600")
                go(r["lead"][0], 9000)
                run("G1 Z%.3f F600" % (z,))
                for i, p in enumerate(r["lead"][1:]):
                    go(p, dwell=250 if n == 0 else 100)
                    for e in self.XY_EXPOSURES if n == 0 else ():
                        photo("test", n, i, p, e)
                if n == 0:
                    ex = self._svc_checked({"cmd": "xy_exposure", "job": job},
                                           [("exposure", int)], 90.0)
                    exposure[0] = ex["exposure"]
                for i, p in enumerate(r["points"]):
                    go(p, dwell=250)
                    photo("fwd", n, i, p)
                for i, lead in r["reverse"]:
                    go(lead[0], 9000)
                    for p in lead[1:]:
                        go(p)
                    go(r["points"][i], dwell=250)
                    photo("rev", n, i, r["points"][i])
                if n + 1 < len(rows):
                    gcmd.respond_info("LiDAR XY check: motor %s done, now %s"
                                      % (r["motor"], rows[n + 1]["motor"]))
        finally:
            run("G90\nG1 Z20 F600")
        res = self._svc_checked({"cmd": "xy_finish", "job": job},
                                [("lines", list, 1), ("results", list, 1),
                                 ("html", str)], 240.0)
        self.last_result = {"cmd": "LIDAR_XY_CHECK", "exposure": exposure[0],
                            "results": res["results"], "html": res["html"]}
        for text in res["lines"]:
            gcmd.respond_info("LiDAR " + str(text))
        gcmd.respond_info("LiDAR XY check: page with the charts on the helper:"
                          " %s" % (res["html"],))

    desc_LIDAR_GRID_CALIBRATE = (
        "Calibrate the LiDAR against nozzle touches on a grid (COUNT=7,5):"
        " X curve + Y curve for LIDAR_BED_MESH, the rest reported")

    def cmd_LIDAR_GRID_CALIBRATE(self, gcmd):
        """At every grid point the nozzle taps the bed with the load cells
        until 3 readings agree, then the laser looks at the same spot,
        before moving on (passes in alternate order, so a drift in time
        cancels). LiDAR - nozzle splits into an X curve (saved as
        lidar_twist), a Y curve (lidar_ytwist) and the interaction left
        after both, which is only reported (and saved as data): each spot's
        texture scatters +-13-20 um between the nozzle and the laser's view
        of it, so a per-point map would mostly copy that. Method and
        analysis after Axis Twist Mesh (see grid_analyze)."""
        if not self.service:
            raise gcmd.error("LiDAR: LIDAR_GRID_CALIBRATE needs the lidar"
                             " service")
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        self._touch_ready(gcmd)
        zt = self._touch_start_z()
        z = gcmd.get_float("Z", self.scan_z)
        try:
            cnt = [int(v) for v in gcmd.get("COUNT", "7,5").split(",")]
        except ValueError:
            raise gcmd.error("LiDAR: COUNT=nx,ny")
        nx, ny = (cnt * 2)[:2]
        if not (3 <= nx <= 15 and 3 <= ny <= 15):
            raise gcmd.error("LiDAR: COUNT 3-15 per axis")
        xs, ys = self._grid_axes(gcmd, z, nx, ny)
        x0, x1, y0, y1 = xs[0], xs[-1], ys[0], ys[-1]
        passes = gcmd.get_int("PASSES", 2, minval=1, maxval=4)
        tol = gcmd.get_float("TOLERANCE", 0.010, above=0.0)
        max_taps = gcmd.get_int("MAX_TAPS", 7, minval=MIN_AGREEING_TAPS)
        max_spread = gcmd.get_float("MAX_SPREAD", 0.04, above=0.0)
        apply = gcmd.get_int("APPLY", 1)
        # serpentine by rows
        order = [(i, j) for j in range(ny)
                 for i in (range(nx) if j % 2 == 0 else range(nx - 1, -1, -1))]
        pts = [(xs[i], ys[j]) for i, j in order]
        self._check_reach(gcmd, [(x, y - 1.0, x, y + 1.0) for x, y in pts], z)
        self._check_reach(gcmd, [self._touch_xy(x, y) * 2 for x, y in pts])
        heater = self.printer.lookup_object("heater_bed", None)
        target = heater.get_status(self.reactor.monotonic()).get(
            "target", 0.0) if heater is not None else 0.0
        off = on = ""
        if gcmd.get_int("BED_OFF", 1) and target > 0:
            off = "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0\nG4 P300\n"
            on = "\nSET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=%.1f" % (
                target,)
        bm = self.printer.lookup_object("bed_mesh")
        old_mesh = bm.get_mesh()
        gcode_move = self.printer.lookup_object("gcode_move")
        z_off = gcode_move.get_status(
            self.reactor.monotonic())["homing_origin"][2]
        run = self.gcode.run_script_from_command
        gcmd.respond_info(
            "LiDAR grid: %dx%d points X%.0f-%.0f Y%.0f-%.0f, %d passes"
            " (~%.0f min)" % (nx, ny, x0, x1, y0, y1, passes,
                              nx * ny * passes * 21.0 / 60.0))
        diffs = dict((k, []) for k in order)
        dists, retaps = [], 0
        bm.set_mesh(None)
        try:
            run("G90\nG0 Z5 F900")
            # the first nozzle tap after a wipe reads off: throw it away
            run("G0 X%.2f Y%.2f F9000\nG0 Z%.2f F900" % (
                self._touch_xy(*pts[0]) + (zt,)))
            self._touch(1)
            run("G0 Z5 F900")
            for p in range(passes):
                for i, j in (order if p % 2 == 0 else order[::-1]):
                    x, y = xs[i], ys[j]
                    run("G0 Z5 F900\nG0 X%.2f Y%.2f F9000\nG0 Z%.2f F900"
                        % (self._touch_xy(x, y) + (zt,)))
                    taps, nz = [], None
                    while nz is None:
                        if len(taps) >= max_taps:
                            raise gcmd.error(
                                "LiDAR grid: no %d of %d nozzle taps at"
                                " X%.1f Y%.1f agreed within %.3fmm (%s);"
                                " clean the nozzle or raise TOLERANCE" % (
                                    MIN_AGREEING_TAPS, max_taps, x, y, tol,
                                    ", ".join("%.4f" % t for t in taps)))
                        if taps:
                            run("G91\nG0 Z1 F600\nG90")
                        if off:
                            run(off)
                        taps.append(self._touch(1))
                        if on:
                            run(on)
                        nz = agreeing_value(taps, MIN_AGREEING_TAPS, tol)
                    retaps += len(taps) - MIN_AGREEING_TAPS
                    run("G0 Z5 F900")
                    h = self.twist_reading(x, y, z)
                    diffs[(i, j)].append((self.reactor.monotonic(), h - nz))
                    dists.append(-h - (z + z_off - nz))
            run("G0 Z5 F900")
        finally:
            if on:
                # a failed touch skips the rest of its script, the "on"
                # line included: the bed back at its target
                self._bed_restore(heater, target, on)
            bm.set_mesh(old_mesh)
        d, drift, spread = drift_fit_spots(diffs)
        try:
            rep = grid_analyze(xs, ys, d, tol)
        except ValueError as e:
            raise gcmd.error("LiDAR grid: %s" % (e,))

        def um(vals):
            return ", ".join("%+.0f" % (v * 1000.0) for v in vals)
        gcmd.respond_info(
            "LiDAR grid (LiDAR - nozzle): X curve %s (X %s) range %.0f um;"
            " Y curve %s (Y %s) range %.0f um; left after both: rms %.1f um,"
            " max %.0f um; %d extra taps; drift %+.1f um/min taken out, then"
            " pass spread %.3fmm" % (
                um(rep["x_effect"]), ",".join("%.0f" % v for v in xs),
                rep["x_effect_range"] * 1000.0, um(rep["y_effect"]),
                ",".join("%.0f" % v for v in ys),
                rep["y_effect_range"] * 1000.0,
                rep["interaction_rms"] * 1000.0,
                rep["interaction_max"] * 1000.0, retaps, drift * 6e4,
                spread))
        gcmd.respond_info("LiDAR grid, left after both curves (um, rows Y"
                          " front to back): %s" % ("; ".join(
                              "Y%.0f: %s" % (ys[j], um(rep["interaction"][j]))
                              for j in range(ny)),))
        for x, y, v in rep["suspect_points"]:
            gcmd.respond_info("LiDAR grid: suspect point X%.0f Y%.0f (%+.0f"
                              " um off its neighbours), re-run if it stays"
                              % (x, y, v * 1000.0))
        for axis, pos, jump in rep["edge_warnings"]:
            gcmd.respond_info("LiDAR grid: the %s curve bends at its edge"
                              " %s%.0f by %+.0f um more than its trend (a"
                              " real bend of the gantry, or a misreading"
                              " there: check)" % (axis, axis, pos,
                                                  jump * 1000.0))
        if passes > 1 and spread > max_spread:
            raise gcmd.error("LiDAR grid: passes disagree by %.3fmm (more"
                             " than MAX_SPREAD), not saved" % (spread,))
        if not apply:
            return
        stamp = time.strftime("%Y-%m-%dT%H:%M")
        ym = sum(ys) / len(ys)
        xm = sum(xs) / len(xs)
        tables = (
            ("lidar_twist", {"xs": xs, "comp": [round(v, 5) for v in
                                                rep["x_effect"]],
                             "y": round(ym, 1), "z": z,
                             "spread": round(spread, 4), "time": stamp,
                             "source": "grid %dx%d" % (nx, ny)}),
            ("lidar_ytwist", {"ys": ys, "comp": [round(v, 5) for v in
                                                 rep["y_effect"]],
                              "x": round(xm, 1), "z": z,
                              "spread": round(spread, 4), "time": stamp,
                              "source": "grid %dx%d" % (nx, ny)}),
            ("lidar_grid", {"xs": xs, "ys": ys, "time": stamp,
                            "rms": round(rep["interaction_rms"], 5),
                            "rest": [[None if v is None else round(v, 4)
                                      for v in row]
                                     for row in rep["interaction"]]}))
        ext, bed = self._temps()
        # weights in the average of runs: the rows (X curve) and columns
        # (Y curve) each point of a curve averages
        tables[0][1]["w"], tables[1][1]["w"] = ny, nx
        plate = self._saved().get("lidar_plate")
        for var, val in tables:
            val["bed"], val["plate"] = bed, plate
            run('SAVE_VARIABLE VARIABLE=%s VALUE="%s"' % (
                var, repr(val).replace(" ", "")))
        t = self._store_by_temp({"twist": tables[0][1],
                                 "ytwist": tables[1][1]})
        gcmd.respond_info("LiDAR grid: tables kept for bed %dC (with the"
                          " earlier runs in lidar_cal_by_temp, which"
                          " meshes average)" % (t,))
        dist = round(sum(dists) / len(dists), 4)
        gcmd.respond_info(
            "LiDAR grid saved: X curve (lidar_twist) and Y curve"
            " (lidar_ytwist) for LIDAR_BED_MESH, the rest as data"
            " (lidar_grid); LiDAR distance with the nozzle on the bed"
            " %.4fmm" % (dist,))

    # public: for other plugins that measure a probe and the LiDAR against the
    # same nozzle touches
    def twist_reach(self, x, y, z=None):
        """Whether the laser can look at (x, y) from height z."""
        z = self.scan_z if z is None else z

        class _G:
            error = self.printer.command_error
        try:
            self._check_reach(_G(), [(x, y - 1.0, x, y + 1.0)], z)
        except self.printer.command_error:
            return False
        return True

    def twist_reading(self, x, y, z=None):
        """Height (mm, toolhead frame) the LiDAR reads at laser (x, y) from
        nozzle height z: a few frames standing still around the spot. Bed
        mesh off, printer homed."""
        z = self.scan_z if z is None else z
        path = [(x, y - 1.0), (x, y), (x, y + 1.0)]
        self._scan_dwell("twist", x, y, y, 1.0, z, path=path)
        r = self._svc({"cmd": "heights", "scan": "twist"})
        h = median([v for v in r["h"] if v is not None])
        if h != h:
            raise self.printer.command_error(
                "LiDAR twist: nothing seen at X%.1f Y%.1f" % (x, y))
        return h

    def twist_save(self, gcmd, xs, comp, y, z, spread, dists, apply=1,
                   axis="X", extra=None):
        """Save a twist table (comp = LiDAR - nozzle relative to the mean,
        per laser X; axis Y: xs are laser Y, y the X they were taken at)
        and log the LiDAR distance with the nozzle on the bed (dists,
        mm)."""
        run = self.gcode.run_script_from_command
        ext, bed = self._temps()
        stamp = time.strftime("%Y-%m-%dT%H:%M")
        if axis == "X":
            var = "lidar_twist"
            twist = {"xs": xs, "comp": comp, "y": y, "z": z,
                     "spread": round(spread, 4), "time": stamp}
        else:
            var = "lidar_ytwist"
            twist = {"ys": xs, "comp": comp, "x": y, "z": z,
                     "spread": round(spread, 4), "time": stamp}
            twist.update(extra or {})
        # kept as data for the Z offset question (nothing uses it yet)
        dist = round(sum(dists) / len(dists), 4)
        log = list(self._saved().get("lidar_zero_log") or [])[-19:]
        log.append([stamp, dist, ext, bed])
        gcmd.respond_info("LiDAR distance with the nozzle on the bed: %.4fmm"
                          " (extruder %s, bed %s)" % (dist, ext, bed))
        if not apply:
            return
        twist["bed"] = bed
        twist["plate"] = self._saved().get("lidar_plate")
        # weight in the average of runs: the lines it came from
        twist["w"] = len(y) if isinstance(y, list) else 1
        for v, val in ((var, twist), ("lidar_zero_log", log)):
            # no spaces: one G-code parameter
            run('SAVE_VARIABLE VARIABLE=%s VALUE="%s"' % (
                v, repr(val).replace(" ", "")))
        t = self._store_by_temp({"twist" if axis == "X" else "ytwist":
                                 twist})
        gcmd.respond_info("LiDAR twist saved (%s, and for bed %dC), used by"
                          " LIDAR_BED_MESH" % (var, t))

    # ---------------------------------------------------- first-layer check
    desc_FIRST_LAYER_SCAN = ("First-layer check: PHASE=before (bare plate"
                             " under the objects), PHASE=after (the first"
                             " layer, same rows), PHASE=cancel")

    def cmd_FIRST_LAYER_SCAN(self, gcmd):
        phase = gcmd.get("PHASE").lower()
        if phase == "cancel":
            self.fl = None
            return
        if phase == "before":
            return self._fl_before(gcmd)
        if phase == "after":
            return self._fl_after(gcmd)
        raise gcmd.error("FIRST_LAYER_SCAN: PHASE=before, after or cancel")

    def _fl_z_offset(self):
        gm = self.printer.lookup_object("gcode_move")
        return gm.get_status(self.reactor.monotonic())["homing_origin"][2]

    def _fl_scans(self, gcmd, phase):
        """The planned strips, bed mesh off (the scans are in the toolhead
        frame), every strip the same rows both times."""
        fl = self.fl
        bm = self.printer.lookup_object("bed_mesh", None)
        mesh = bm.get_mesh() if bm is not None else None
        if bm is not None:
            bm.set_mesh(None)
        try:
            for i, x in enumerate(fl["strips"]):
                name = "fl_%s%02d" % (phase[0], i)
                self._scan_dwell(name, x, fl["y0"], fl["y1"], fl["step"],
                                 fl["z"])
                self._svc({"cmd": "fl_strip", "fl": fl["id"],
                           "phase": phase, "scan": name}, timeout=60.0)
        finally:
            if bm is not None:
                bm.set_mesh(mesh)
        fl["z_" + phase] = round(fl["z"] + self._fl_z_offset(), 5)

    def _fl_before(self, gcmd):
        self.fl = None
        if not self.service:
            raise gcmd.error("FIRST_LAYER_SCAN: needs the lidar service")
        eo = self.printer.lookup_object("exclude_object", None)
        objs = eo.get_status(self.reactor.monotonic()).get("objects", []) \
            if eo is not None else []
        objs = [{"name": o.get("name"), "polygon": [
            (float(p[0]), float(p[1])) for p in o.get("polygon") or []]}
            for o in objs]
        objs = [o for o in objs if len(o["polygon"]) >= 3]
        if not objs:
            gcmd.respond_info("First-layer check: no objects in the file"
                              " (label objects in the slicer), skipped")
            self._report("fl_check", "no objects in the file (label objects"
                         " in the slicer)", armed=0)
            return
        height = gcmd.get_float("HEIGHT", 0.2, above=0.04, maxval=1.0)
        z = self.scan_z + height
        toolhead = self.printer.lookup_object("toolhead")
        st = toolhead.get_status(self.reactor.monotonic())
        if "xyz" not in st["homed_axes"]:
            raise gcmd.error("FIRST_LAYER_SCAN: home first")
        yo = self._yo(z)
        ly0 = st["axis_minimum"][1] + yo + 0.5
        ay1 = self._laser_area(z)[3]
        rx0, rx1 = self._reach_x(ly0, ay1, z)
        lo, hi = (rx0, ly0), (rx1, ay1)
        width, spacing = self._fl_width()   # usable line, if measured
        plan = fl_plan([o["polygon"] for o in objs],
                       gcmd.get_float("MARGIN", 8.0, minval=4.0),
                       lo, hi, gcmd.get_float("STEP", 2.0, minval=0.5),
                       max_time=gcmd.get_float("MAX_TIME", 120.0,
                                               above=10.0),
                       width=width, spacing=spacing)
        if plan is None:
            gcmd.respond_info("First-layer check: the objects are out of the"
                              " LiDAR's reach, skipped")
            self._report("fl_check", "the objects are out of the LiDAR's"
                         " reach", armed=0)
            return
        # STRIP_SHIFT (mm, test): every strip moved sideways, so the parts
        # are seen by other places along the line (centre vs ends)
        shift = gcmd.get_float("STRIP_SHIFT", 0.0, minval=-14.0, maxval=14.0)
        if shift:
            plan["strips"] = [round(x + shift, 2) for x in plan["strips"]]
            gcmd.respond_info("First-layer check: strips shifted by %+.1fmm"
                              % (shift,))
        try:
            self._check_reach(gcmd, [(x, plan["y0"], x, plan["y1"])
                                     for x in plan["strips"]], z)
        except self.printer.command_error as e:
            gcmd.respond_info("First-layer check: skipped (%s)" % (e,))
            self._report("fl_check", str(e), armed=0)
            return
        ps = self.printer.lookup_object("print_stats", None)
        # the slicer's whole first layer (brim, skirt): the prime keeps off it
        area = print_area(gcmd.get("PRINT_MIN", ""), gcmd.get("PRINT_MAX", ""))
        self.fl = dict(plan, z=z, height=height, objects=objs, area=area,
                       id=time.strftime("%Y%m%d-%H%M%S"),
                       filament=gcmd.get("FILAMENT_TYPE", "") or "",
                       filament_name=gcmd.get("FILAMENT_NAME", "") or "",
                       file=ps.get_status(self.reactor.monotonic()).get(
                           "filename") if ps is not None else "",
                       armed=False)
        t0 = self.reactor.monotonic()
        try:
            self._svc({"cmd": "fl_begin", "fl": self.fl["id"]})
            self._fl_scans(gcmd, "before")
        except self.printer.command_error as e:
            # the helper or the driver not answering: the print goes on, only
            # the (optional) check is lost
            self.fl = None
            gcmd.respond_info("First-layer check: skipped (%s)" % (e,))
            self._report("fl_check", str(e), armed=0)
            return
        self.fl["armed"] = True
        self.fl["temps_before"] = self._temps()
        gcmd.respond_info(
            "First-layer check: bare plate scanned, %d strips X%.0f-%.0f,"
            " Y%.0f-%.0f every %.1fmm, %.0fs (the first layer is scanned"
            " the same way when layer 2 starts)" % (
                len(plan["strips"]), plan["strips"][0], plan["strips"][-1],
                plan["y0"], plan["y1"], plan["step"],
                self.reactor.monotonic() - t0))
        self._report("fl_check", "bare plate scanned, %d strips" % (
            len(plan["strips"]),), armed=1)

    FL_PRIME_RETRACT = 0.5   # mm, after the prime line (like the line purge)

    def _fl_prime(self, fl, retract, tip, purge):
        """Prime after the first-layer scan, like the start purge: the
        nozzle oozed for minutes, so first refill it (retract + tip mm in
        place), then a purge line of `purge` mm (fl_prime_plan: in front of
        the objects, else beside or behind them), a short retract and a
        flick for the string. Height and speed from _KAMP_Settings. Called
        lifted, hot. The plan, or None (nothing done: no room)."""
        kamp = self.printer.lookup_object("gcode_macro _KAMP_Settings", None)
        kv = getattr(kamp, "variables", None) or {}
        height = float(kv.get("purge_height", 0.5))
        flow = float(kv.get("flow_rate", 12.0))

        class _G:
            error = self.printer.command_error

        def fits(segs):
            try:
                self._check_reach(_G(), segs)
                return True
            except self.printer.command_error:
                return False
        p = fl_prime_plan(fl.get("objects"), tip, purge, height, flow, fits,
                          area=fl.get("area"))
        if p is None:
            return None
        gm = self.printer.lookup_object("gcode_move")
        lift = gm.get_status(self.reactor.monotonic())["gcode_position"][2]
        run = self.gcode.run_script_from_command
        run("G90\nG0 X%.3f Y%.3f F%.0f\nG0 Z%.3f F600" % (
            p["x0"], p["y0"], self.speed * 60.0, p["z"]))
        run("M83")
        if retract + tip > 0:
            run("G1 E%.2f F%.0f" % (retract + tip, p["feed"]))
        if purge > 0:
            run("G1 X%.3f Y%.3f E%.3f F%.0f" % (p["x1"], p["y1"], purge,
                                                p["feed"]))
        run("G1 E-%.2f F2100\nG0 X%.3f Y%.3f F6000\nG90\nG0 Z%.3f F600" % (
            self.FL_PRIME_RETRACT, p["fx"], p["fy"], max(lift, 1.0)))
        return p

    FL_FINAL_A2 = ("First-layer check: not run at the end of a multi-layer"
                   " print (layer 2 never called _FIRST_LAYER_AFTER)")

    def _fl_final_ok(self, fl, pos_z):
        """May FIRST_LAYER_SCAN PHASE=after FINAL=1 (END_PRINT) scan? Only
        after a one-layer print: when the layer 2 hook never ran, the
        toolhead is on top of the finished part and the scan height is
        below it. print_stats' layer count wins when it is counting
        (current_layer >= 1); a file that sets TOTAL_LAYER but never
        CURRENT_LAYER leaves it 0, then the toolhead Z decides.
        -> (ok, console message when not ok)"""
        ps = self.printer.lookup_object("print_stats", None)
        info = {}
        if ps is not None:
            info = ps.get_status(self.reactor.monotonic()).get("info") or {}
        cur = info.get("current_layer")
        if isinstance(cur, int) and not isinstance(cur, bool) and cur >= 1:
            ok = cur <= 1
        else:
            ok = pos_z <= fl["height"] + 0.5
        return ok, ("" if ok else self.FL_FINAL_A2)

    def _fl_after(self, gcmd):
        """FIRST_LAYER_SCAN PHASE=after, inside the print: never raises.
        Whatever fails (the service, a partial reply, a bug) loses only the
        check: one console line, the print goes on. The G-code state is
        restored by _fl_after_run's finally before anything comes here."""
        try:
            return self._fl_after_run(gcmd)
        except Exception as e:
            logging.exception("lidar: first-layer check (after) failed")
            self.fl = None
            try:
                gcmd.respond_info("first-layer check skipped: %s" % (e,))
            except Exception:
                logging.exception("lidar: first-layer check message failed")
            return None

    def _fl_after_run(self, gcmd):
        fl = self.fl
        if fl is None or not fl.get("armed"):
            return
        final = gcmd.get_int("FINAL", 0)
        ps = self.printer.lookup_object("print_stats", None)
        state = ps.get_status(self.reactor.monotonic())["state"] \
            if ps is not None else "printing"
        # FINAL (END_PRINT): only at the end of a real print, not after
        # START_PRINT/END_PRINT run by a calibration command
        if (state != "printing" and not final) or \
                state not in ("printing", "paused"):
            gcmd.respond_info("First-layer check: print is %s, skipped"
                              % (state,))
            self.fl = None
            return
        gm = self.printer.lookup_object("gcode_move")
        pos = gm.get_status(self.reactor.monotonic())["gcode_position"]
        # never drive the nozzle down into the print: FINAL only after a
        # one-layer print, and no after-scan below the nozzle (A2, R2-01)
        ok, why = self._fl_final_ok(fl, pos[2]) if final else (True, "")
        if ok and fl["z"] < pos[2] - 0.05:
            ok, why = False, ("First-layer check: skipped, the scan height"
                              " Z%.2f is below the nozzle (Z%.2f)"
                              % (fl["z"], pos[2]))
        if not ok:
            gcmd.respond_info(why)
            self.fl = None
            return
        fl["armed"] = False
        retract = gcmd.get_float("RETRACT", 1.0, minval=0.0, maxval=3.0)
        cool = gcmd.get_float("COOL", 30.0, minval=0.0, maxval=80.0)
        # the nozzle oozes for minutes while it waits: refill the tip (TIP mm
        # on top of the retract), then purge PRIME mm as a line off the part
        # (3 mm only refilled it: nothing reached the plate, 2026-11-17)
        tip = gcmd.get_float("TIP", 5.0, minval=0.0, maxval=20.0)
        prime = gcmd.get_float("PRIME", 20.0, minval=0.0, maxval=60.0)
        run = self.gcode.run_script_from_command
        heater = self.printer.lookup_object("toolhead").get_extruder() \
            .get_heater()
        target = heater.get_status(self.reactor.monotonic())["target"]
        t0 = self.reactor.monotonic()
        res = None
        # the slicer's first-layer limits are still active here (accel 3000
        # on the K1 Max profiles): the scan's row moves then took 37 instead
        # of 22 s per strip. Scan at START_PRINT's limits (like the bare-plate
        # scan), give the print its own back afterwards
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        was = [st.get(k) for k in ("max_velocity", "max_accel",
                                   "square_corner_velocity")]
        # (Simple AF: _START_END_PARAMS; else the [printer] section's)
        sp = self.printer.lookup_object("gcode_macro _START_END_PARAMS", None)
        sv = getattr(sp, "variables", None) or {}
        fast = None
        if None not in was:
            pc = {}
            cf = self.printer.lookup_object("configfile", None)
            if cf is not None:
                pc = cf.get_status(self.reactor.monotonic()).get(
                    "settings", {}).get("printer", {})
            fast = (max(was[0], float(sv.get("start_max_velocity", pc.get(
                        "max_velocity", was[0])))),
                    max(was[1], float(sv.get("start_max_accel", pc.get(
                        "max_accel", was[1])))))
            if fast == tuple(was[:2]):
                fast = None
        run("SAVE_GCODE_STATE NAME=_fl_after")
        try:
            if fast:
                run("SET_VELOCITY_LIMIT VELOCITY=%.0f ACCEL=%.0f" % fast)
            # no ooze onto the layer while the LiDAR looks at it: retract,
            # and let the nozzle cool a little (heated back before printing)
            if retract:
                run("M83\nG1 E-%.2f F1800" % (retract,))
            if cool and target > 0:
                run("M104 S%.0f" % (max(0.0, target - cool),))
            run("G90\nG0 Z%.3f F600" % (max(fl["z"], pos[2] + 1.0),))
            self._fl_scans(gcmd, "after")
            fl["temps_after"] = self._temps()
            res = self._fl_analyze(gcmd)
        except Exception as e:
            # the print goes on; only the check is lost (a partial service
            # reply too: L1)
            if not isinstance(e, self.printer.command_error):
                logging.exception("lidar: first-layer check (after) failed")
            gcmd.respond_info("first-layer check skipped: %s" % (e,))
        finally:
            if fast:
                run("SET_VELOCITY_LIMIT VELOCITY=%.0f ACCEL=%.0f"
                    " SQUARE_CORNER_VELOCITY=%g" % tuple(was))
            if not final:
                # back over where the print stopped, still lifted, hot
                # again, then down and unretracted
                if cool and target > 0:
                    run("M109 S%.0f" % (target,))
                back = retract
                p = self._fl_prime(fl, retract, tip, prime) \
                    if tip or prime else None
                if p is not None:
                    # the purge refilled it and left this much retracted
                    # for the travel back
                    back = self.FL_PRIME_RETRACT
                    gcmd.respond_info(
                        "First-layer check: primed %.0f+%.0f mm (%s of the"
                        " objects, X%.0f-%.0f Y%.0f-%.0f)" % (
                            tip, prime, p["side"], p["x0"], p["x1"],
                            p["y0"], p["y1"]))
                elif tip or prime:
                    gcmd.respond_info("First-layer check: prime skipped (no"
                                      " room around the objects)")
                run("G90\nG0 X%.3f Y%.3f F%.0f" % (pos[0], pos[1],
                                                     self.speed * 60.0))
                run("RESTORE_GCODE_STATE NAME=_fl_after MOVE=1"
                    " MOVE_SPEED=10")
                if back:
                    run("SAVE_GCODE_STATE NAME=_fl_u\nM83\nG1 E%.2f F1800\n"
                        "RESTORE_GCODE_STATE NAME=_fl_u" % (back,))
            else:
                run("RESTORE_GCODE_STATE NAME=_fl_after")
            self.fl = None
        gcmd.respond_info("First-layer check: print paused %.0fs for the"
                          " scan" % (self.reactor.monotonic() - t0,))
        if res:
            self._fl_finish(gcmd, res, final)
        return res

    # ------------------------------------------- acting on the verdicts
    def _fl_status(self):
        """exclude_object's status: (objects, excluded names, upper case)."""
        eo = self.printer.lookup_object("exclude_object", None)
        st = eo.get_status(self.reactor.monotonic()) if eo is not None \
            else {}
        return (st.get("objects") or [],
                set(str(n).upper() for n in st.get("excluded_objects") or []))

    def _switch_on(self, pin, var):
        """A switch: the output pin of that name, else (mainline Klipper
        without virtual pins) the saved variable; neither = off."""
        sw = self.printer.lookup_object("output_pin " + pin, None)
        if sw is not None:
            return sw.get_status(self.reactor.monotonic()).get(
                "value", 0) > 0
        try:
            return float(self._saved().get(var) or 0) > 0
        except (TypeError, ValueError):
            return False

    def _fl_action_on(self):
        """First_Layer_Action (off = report only)."""
        return self._switch_on("First_Layer_Action", "sw_first_layer_action")

    def _fl_finish(self, gcmd, res, final):
        """After the check, the print restored: act on the verdicts (not at
        the end of the print, not with First_Layer_Action off) and record
        them for the start report. The print goes on whatever happens here."""
        out = {"excluded": [], "paused": False}
        try:
            on = self._fl_action_on()
            if not final and on:
                out = self._fl_act(gcmd, res)
            elif any(o.get("verdict") == "failed"
                     for o in res.get("objects") or []) or \
                    res.get("nothing_stuck"):
                gcmd.respond_info(
                    "First-layer check: %s, nothing excluded or paused"
                    % ("end of the print" if final else
                       "First_Layer_Action is off"))
            objs = res.get("objects") or []
            sr = self.printer.lookup_object("start_report", None)
            if sr is not None and objs:
                sr.add_event("first_layer", {
                    "verdicts": dict((str(o.get("name")), o.get("verdict"))
                                     for o in objs),
                    "excluded": out["excluded"], "paused": out["paused"],
                    "nothing_stuck": bool(res.get("nothing_stuck"))})
        except Exception:
            logging.exception("lidar: first-layer action failed")

    def _fl_run(self, gcmd, script):
        """One command of the action; a failure is said, never raised."""
        try:
            self.gcode.run_script_from_command(script)
            return True
        except self.printer.command_error as e:
            gcmd.respond_info("First-layer check: %s failed (%s)" % (
                script.split()[0], e))
            return False

    def _fl_pause(self, gcmd, msg):
        gcmd.respond_info(msg)
        ps = self.printer.lookup_object("print_stats", None)
        state = ps.get_status(self.reactor.monotonic()).get("state") \
            if ps is not None else "printing"
        if state == "paused":
            return True
        return state == "printing" and self._fl_run(gcmd, "PAUSE")

    def _fl_act(self, gcmd, res):
        """Exclude the objects with nothing on the plate, pause when no
        object would be left (or nothing stuck at all). Only objects that
        are in exclude_object's list and not yet excluded count. A result
        of an older service (no verdicts) changes nothing. Always the
        console says what was decided and how to turn it off.
        -> {"excluded": [names], "paused": bool}"""
        out = {"excluded": [], "paused": False}
        objs = res.get("objects") or []
        if not any("verdict" in o for o in objs):
            return out
        listed, excluded = self._fl_status()
        names = [str(o.get("name")) for o in listed
                 if str(o.get("name")).upper() not in excluded]
        if not names:
            return out
        by = dict((str(o.get("name")).upper(), o) for o in objs)
        failed = [n for n in names
                  if (by.get(n.upper()) or {}).get("verdict") == "failed"]
        off = " (turn this off: the First_Layer_Action switch)"
        if res.get("nothing_stuck"):
            out["paused"] = self._fl_pause(
                gcmd, "First-layer check: nothing stuck to the plate (%s):"
                " print paused, nothing excluded; look at the plate, RESUME"
                " or CANCEL_PRINT%s" % (self.FL_STUCK_TEXT, off))
        elif failed and len(failed) == len(names):
            out["paused"] = self._fl_pause(
                gcmd, "First-layer check: %s failed (no plastic found in"
                " the outline), no object would be left: print paused,"
                " nothing excluded; look at the plate, RESUME or"
                " CANCEL_PRINT%s" % (", ".join(failed), off))
        else:
            for n in failed:
                o = by[n.upper()]
                if not self._fl_run(gcmd, "EXCLUDE_OBJECT NAME=%s" % (n,)):
                    continue
                out["excluded"].append(n)
                gcmd.respond_info(
                    "First-layer check: %s failed, excluded from the print:"
                    " no plastic found in its outline (%d cells scanned,"
                    " %.0f %% covered, median %s). A thin light part on a"
                    " dark plate can be missed by the LiDAR%s" % (
                        n, o.get("cells_all", 0),
                        (o.get("coverage") or 0.0) * 100,
                        "%.3fmm" % o["median"] if o.get("median")
                        is not None else "none", off))
        return out

    def _fstore(self):
        """The filament card plugin (klipper/filament_store.py) or None."""
        return self.printer.lookup_object("filament_store", None)

    def _fs_lookup(self, dataset, key, plate=None):
        """A filament's saved value of a data set: through the plugin (alias
        and " vN" hits count), else by the exact key. None = nothing saved."""
        fs = self._fstore()
        if fs is not None:
            return fs.lookup(dataset, key, plate)[0]
        table = self._saved().get(dataset) or {}
        if dataset == "fl_bias":
            table = table.get(plate) or {} if plate else {}
        return filament_table_get(table, key)

    def _saved_nozzle(self):
        """The saved nozzle_diameter as "%.1f", else the 0.4 nozzle's."""
        try:
            n = float(self._saved().get("nozzle_diameter"))
        except (TypeError, ValueError, OverflowError):
            n = None
        if n is None or not math.isfinite(n) or \
                not NOZZLE_MIN <= n <= NOZZLE_MAX:
            n = NOZZLE_DEFAULT
        return "%.1f" % n

    def _fkey(self, name, ftype=""):
        """A filament's full key "<name>|<nozzle>" (written always): the
        filament card's, else built here with the saved nozzle. A name that
        already carries a nozzle (last_filament_name) is kept."""
        fs = self._fstore()
        if fs is not None:
            return fs.key(name, ftype)
        k = filament_name_key(name, ftype)
        if split_filament_key(k)[1] is not None:
            return k
        return k + NOZZLE_SEP + self._saved_nozzle()

    @staticmethod
    def _key_new(key):
        """A stored key as a full key: an old key is the 0.4 nozzle's."""
        if split_filament_key(key)[1] is not None:
            return str(key)
        return "%s%s%.1f" % (key, NOZZLE_SEP, NOZZLE_DEFAULT)

    def _fl_key(self, fl):
        return self._fkey(fl.get("filament_name") or fl.get("filament")
                          or "")

    # what is read from an ok fl_analyze result: here, and in
    # _fl_feedback (FL_FEEDBACK_SPEC); every object needs a name and cells
    FL_RESULT_SPEC = (
        ("median", lidar_checks.NUMBER), ("error", lidar_checks.NUMBER),
        ("p05", lidar_checks.NUMBER), ("p95", lidar_checks.NUMBER),
        ("area_mm2", lidar_checks.NUMBER), ("objects", list),
        ("tilt_um_per_100mm", (list, type(None)), 2),
        ("drift", dict), ("drift.plane", list, 3))
    FL_FEEDBACK_SPEC = (
        ("cells", lidar_checks.NUMBER), ("height", lidar_checks.NUMBER),
        ("error", lidar_checks.NUMBER), ("p05", lidar_checks.NUMBER),
        ("p95", lidar_checks.NUMBER),
        ("drift.bare_rms", lidar_checks.NUMBER))
    FL_OBJECT_SPEC = (("name", object), ("cells", lidar_checks.NUMBER))

    def _fl_result_checked(self, res):
        """An ok fl_analyze result has what is read from it, else
        command_error ("bad reply")."""
        spec = self.FL_RESULT_SPEC + self.FL_FEEDBACK_SPEC
        drift = res.get("drift")
        if isinstance(drift, dict) and drift.get("surface") == "quadratic":
            spec += (("drift.bowl", lidar_checks.NUMBER),)
        self._reply_checked("fl_analyze", res, spec)
        try:
            lidar_checks.check_each(res["objects"], self.FL_OBJECT_SPEC,
                                    "objects")
        except lidar_checks.BadReply as e:
            raise self.printer.command_error(
                "LiDAR service: bad reply to fl_analyze: %s" % (e,))
        return res

    def _fl_analyze(self, gcmd):
        fl = self.fl
        meta = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "file": fl["file"], "filament": fl["filament"],
                "filament_name": fl["filament_name"],
                "temps_before": fl.get("temps_before"),
                "temps_after": fl.get("temps_after"),
                "z_offset": round(self._fl_z_offset(), 5),
                # the learned correction map is kept per plate
                "plate": self._job_plate()}
        # the mesh of this job had the plate's map taken off: the service
        # folds residual + map (the residual alone settles at half the error)
        meta["corrmap_applied"] = self.corrmap_applied is not None and \
            self.corrmap_applied == (self._job_key(), meta["plate"])
        plan = {"strips": fl["strips"], "y0": fl["y0"], "y1": fl["y1"],
                "step": fl["step"], "x_dir": self.x_dir,
                "z_before": fl["z_before"], "z_after": fl["z_after"],
                "height": fl["height"], "objects": fl["objects"]}
        # parts too narrow to fit the line ramp use this filament's last ones
        key = self._fl_key(fl)
        ramp = self._fl_ramp_for(key)
        if ramp is not None:
            plan["line_ramp"] = ramp
        plate = self._saved().get("lidar_plate")
        # the LiDAR's bias on this plate and filament counts in which cells
        # are printed and in each object's verdict
        bias = self._fl_bias_for(plate, key)
        plan["bias"] = 0.0 if bias is None else bias
        try:
            rep = self._svc({"cmd": "fl_analyze", "fl": fl["id"],
                             "plan": plan, "meta": meta}, timeout=60.0)
        except self.printer.command_error as e:
            gcmd.respond_info("First-layer check: analysis failed (%s)"
                              % (e,))
            return None
        # a partial reply raises (command_error, "bad reply"): _fl_after
        # skips the check, the print goes on
        res = self._reply_checked("fl_analyze", rep,
                                  self.SVC_RESULT)["result"]
        if res.get("ok"):
            self._fl_result_checked(res)
        self._fl_ramp_store(key, res)
        if not res.get("ok"):
            gcmd.respond_info("First-layer check: no result (%s)"
                              % (res.get("reason"),))
            if res.get("nothing_stuck"):
                gcmd.respond_info("  nothing stuck: " + self.FL_STUCK_TEXT)
                self._fl_say_verdicts(gcmd, res)
            self._fl_say_raised(gcmd, res, fl["height"])
            return res
        bias = self._fl_apply_bias(res, plate, key)
        h = fl["height"]
        tl = res.get("tilt_um_per_100mm")
        gcmd.respond_info(
            "First-layer check: %.3fmm measured for %.3fmm sliced (%+.3f),"
            " p05-p95 %.3f-%.3f over %.0f mm2; %s; plate drift between the"
            " scans %+.0f um%s" % (
                res["median"], h, res["error"], res["p05"], res["p95"],
                res["area_mm2"], "tilt X %+.0f Y %+.0f um/100mm" % tuple(tl)
                if tl else "no tilt (cells in one row)",
                res["drift"]["plane"][0] * 1000,
                ", curved by %.0f um (taken off)" % (
                    res["drift"]["bowl"] * 1000)
                if res["drift"].get("surface") == "quadratic" else ""))
        if bias is not None:
            gcmd.respond_info(
                "  LiDAR bias %+.3fmm for %s on %s taken off (read %.3fmm;"
                " FIRST_LAYER_BIAS)" % (bias, key, plate, res["median_raw"]))
        for o in res["objects"][:6]:
            gcmd.respond_info("  %s: %s (%d cells%s)%s" % (
                o["name"], "%.3fmm" % o["median"] if o.get("median")
                is not None else "no plastic", o["cells"],
                ", %.0f %% covered" % (o["coverage"] * 100)
                if o.get("coverage") is not None else "",
                ", " + o["verdict"] if o.get("verdict") else ""))
        if res.get("nothing_stuck"):
            gcmd.respond_info("  nothing stuck: " + self.FL_STUCK_TEXT)
        self._fl_say_verdicts(gcmd, res)
        self._fl_say_raised(gcmd, res, h)
        self._fl_feedback(gcmd, res, meta["z_offset"], self._fl_status()[1])
        if res.get("html"):
            gcmd.respond_info("  report: %s on the helper" % (res["html"],))
        return res

    FL_STUCK_TEXT = "no plastic found on any object (bare plate fit good)"

    def _fl_say_verdicts(self, gcmd, res):
        """One line: the objects by verdict. A result without verdict keys
        comes from a lidar service older than this plugin."""
        objs = res.get("objects") or []
        if not objs:
            return
        if not any("verdict" in o for o in objs):
            gcmd.respond_info("  verdict not available (the lidar service"
                              " is older than this plugin: update the helper)")
            return
        groups = []
        for v, label in (("failed", "failed"),
                         ("borderline", "borderline"), ("ok", "ok"),
                         (None, "no verdict")):
            n = [str(o.get("name")) for o in objs if o.get("verdict") == v]
            if n:
                groups.append("%s: %s" % (label, ", ".join(n)))
        gcmd.respond_info("  verdicts - " + "; ".join(groups))

    def _fl_say_raised(self, gcmd, res, h):
        """One line per object with plastic far above the layer (fl_raised):
        a blob, a curled corner or plastic dragged by the nozzle. A report;
        nothing acts on it."""
        by = dict((o.get("name"), o) for o in res.get("objects") or [])
        for name in res.get("raised") or []:
            o = by.get(name) or {}
            gcmd.respond_info(
                "  raised: %s, %d cells above %.2fmm (highest %s): a blob,"
                " a curled corner or plastic on the nozzle? (report only)" % (
                    name, o.get("raised") or 0,
                    max(FL_RAISED_MIN, FL_RAISED_K * h),
                    "%.2fmm" % o["raised_max"]
                    if o.get("raised_max") is not None else "?"))

    # the laser line's slope along itself on plastic (fl_analyze's line ramp,
    # um/mm, PLA ~ -0.9): the last FL_RAMP_KEEP fits per filament; their
    # median is used where a part is too narrow to fit it (< 40 mm in X)
    FL_RAMP_KEEP, FL_RAMP_MAX = 5, 5.0

    def _fl_ramp_for(self, key):
        """This filament's line ramp (mm per mm) or None."""
        vals = self._fs_lookup("fl_line_ramp", key) or []
        return median(vals) / 1000.0 if vals else None

    def _fl_ramp_store(self, key, res):
        """Keep a fitted (not the plan's), plausible line ramp."""
        r = res.get("line_ramp")
        if not (res.get("ok") and res.get("line_ramp_fitted")) or r is None \
                or abs(r) > self.FL_RAMP_MAX:
            return
        saved = dict(self._saved().get("fl_line_ramp") or {})
        # an old key's fits (0.4 nozzle) go on under the new key
        saved[key] = (list(filament_table_get(saved, key) or [])
                      + [round(r, 2)])[-self.FL_RAMP_KEEP:]
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=fl_line_ramp VALUE="%s"' % (
                repr(saved).replace(" ", ""),))

    # what the LiDAR reads minus the true height (mm), per plate and filament:
    # white PLA on black smooth PEI read ~37 um low (contact probe on 9 pads);
    # taken off before the check reports or learns
    FL_BIAS_MAX = 0.15

    def _fl_bias_for(self, plate, key):
        if not plate:
            return None
        v = self._fs_lookup("fl_bias", key, plate)
        return None if v is None else float(v)

    def _fl_apply_bias(self, res, plate, key):
        """Take this plate's and filament's LiDAR bias off a check's result
        (median, error, p05/p95, objects); the bias or None."""
        b = self._fl_bias_for(plate, key) if res.get("ok") else None
        if b is None:
            return None
        res["median_raw"] = res["median"]
        for k in ("median", "error", "p05", "p95"):
            if res.get(k) is not None:
                res[k] = round(res[k] - b, 4)
        for o in res.get("objects") or []:
            if o.get("median") is not None:     # None: nothing printed
                o["median"] = round(o["median"] - b, 4)
        res["bias"] = b
        return b

    desc_FIRST_LAYER_BIAS = (
        "The first-layer check's LiDAR bias per plate and filament (LiDAR"
        " minus true height, mm; white PLA on black PEI ~ -0.037): VALUE="
        " sets it for the current plate and last filament (PLATE=,"
        " FILAMENT= to choose), CLEAR=1 removes it, no parameters: list")

    def cmd_FIRST_LAYER_BIAS(self, gcmd):
        sv = self._saved()
        table = dict((p, dict(f)) for p, f in
                     (sv.get("fl_bias") or {}).items())
        value = gcmd.get_float("VALUE", None)
        clear = gcmd.get_int("CLEAR", 0)
        if value is None and not clear:
            rows = ["%s / %s: %+.3f mm" % (p, f, v) for p in sorted(table)
                    for f, v in sorted(table[p].items())]
            gcmd.respond_info("First-layer bias (LiDAR minus true height): %s"
                              % ("; ".join(rows) if rows else "none set"))
            return
        plate = gcmd.get("PLATE", sv.get("lidar_plate"))
        if not plate:
            raise gcmd.error("FIRST_LAYER_BIAS: no plate set (LIDAR_PLATE"
                             " NAME=... first, or PLATE=)")
        name = filament_name_key(gcmd.get("FILAMENT", sv.get(
            "last_filament_name") or ""))
        if name == "unknown":
            raise gcmd.error("FIRST_LAYER_BIAS: no filament (FILAMENT=)")
        key = self._fkey(name)
        if clear:
            # on the 0.4 nozzle the old key (no nozzle) goes too, else it
            # would be read again
            for k in (key, legacy_filament_key(key)):
                if k is not None:
                    table.get(plate, {}).pop(k, None)
            if not table.get(plate):
                table.pop(plate, None)
            msg = "removed for %s / %s" % (plate, key)
        else:
            if abs(value) > self.FL_BIAS_MAX:
                raise gcmd.error("FIRST_LAYER_BIAS: %.3f mm is implausible"
                                 " (at most +-%.2f)" % (value,
                                                        self.FL_BIAS_MAX))
            table.setdefault(plate, {})[key] = round(value, 4)
            msg = "%+.3f mm for %s / %s" % (value, plate, key)
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=fl_bias VALUE="%s"' % (
                repr(table).replace(" ", ""),))
        gcmd.respond_info("First-layer bias: " + msg)

    # learning: half the error per print, at most FL_STEP per print and
    # FL_MAX in total (mm), only from a clean measurement
    FL_RATE, FL_STEP, FL_MAX = 0.5, 0.03, 0.15

    def _fl_learn_error(self, res, skip):
        """The error to learn from. Objects that failed (no plastic) or
        are excluded are left out: the error is then the cell-weighted
        mean of the other objects' medians minus the sliced height. None =
        nothing left; res["error"] when nothing is left out."""
        objs = res.get("objects") or []
        skip = set(str(n).upper() for n in skip or ())
        out = [o for o in objs if o.get("verdict") == "failed"
               or str(o.get("name")).upper() in skip]
        if not out:
            return res["error"], []
        keep = [o for o in objs if o not in out
                and o.get("median") is not None and o.get("cells")]
        names = [str(o.get("name")) for o in out]
        if not keep:
            return None, names
        w = float(sum(o["cells"] for o in keep))
        return sum(o["median"] * o["cells"] for o in keep) / w \
            - res["height"], names

    def _fl_feedback(self, gcmd, res, applied, skip=()):
        # (_fl_analyze checked these already; this also holds for callers
        # that did not)
        self._reply_checked("fl_analyze", res, self.FL_FEEDBACK_SPEC)
        e, left_out = self._fl_learn_error(res, skip)
        if e is None:
            gcmd.respond_info("  Z offset now %+.3f; nothing to learn from:"
                              " every object failed or is excluded"
                              % (applied,))
            return
        good = (res["cells"] >= 100 and res["p95"] - res["p05"] <= 0.15
                and abs(e) <= 0.15 and res["drift"]["bare_rms"] <= 0.03)
        gcmd.respond_info(
            "  Z offset now %+.3f; for %.3fmm it would be %+.3f (%s%s)" % (
                applied, res["height"], applied - e,
                "measurement clean" if good else "measurement too noisy or"
                " too far off to learn from",
                "; without " + ", ".join(left_out) if left_out else ""))
        on = self._switch_on("First_Layer_Learn", "sw_first_layer_learn")
        if not (on and good):
            return
        key = self._fl_key(self.fl)
        step = max(-self.FL_STEP, min(self.FL_STEP, -self.FL_RATE * e))
        new = max(-self.FL_MAX, min(self.FL_MAX, applied + step))
        saved = dict(self._saved().get("fl_zoffset") or {})
        saved[key] = round(new, 4)
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=fl_zoffset VALUE="%s"' % (
                repr(saved).replace(" ", ""),))
        gcmd.respond_info("  learned for %s: Z offset %+.3f from the next"
                          " print (First_Layer_Learn)" % (key, new))

    # ----------------------------------------------------------------- skew
    desc_SKEW_SCAN = ("Scan a printed square for SKEW_CALIBRATE (NAME=, ROT="
                      "how far it is turned from as printed, e.g. 45 then"
                      " 135)")

    def cmd_SKEW_SCAN(self, gcmd):
        if not self.service:
            raise gcmd.error("SKEW_SCAN: needs the lidar service")
        name = gcmd.get("NAME")
        rot = gcmd.get_float("ROT", 0.0)
        toolhead = self.printer.lookup_object("toolhead")
        st = toolhead.get_status(self.reactor.monotonic())
        if "xyz" not in st["homed_axes"]:
            raise gcmd.error("SKEW_SCAN: home first (G28)")
        ps = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if ps in ("printing", "paused"):
            raise gcmd.error("SKEW_SCAN: not while a print is running")
        box = [gcmd.get_float(k, None) for k in ("X0", "Y0", "X1", "Y1")]
        if None in box:
            # the last print's objects
            eo = self.printer.lookup_object("exclude_object", None)
            objs = eo.get_status(self.reactor.monotonic()).get(
                "objects", []) if eo is not None else []
            pts = [p for o in objs for p in o.get("polygon") or []]
            if not pts:
                raise gcmd.error("SKEW_SCAN: give the part's area as X0= Y0="
                                 " X1= Y1= (no objects from the last print)")
            box = [min(p[0] for p in pts), min(p[1] for p in pts),
                   max(p[0] for p in pts), max(p[1] for p in pts)]
        # the part may lie turned: scan the square around its circle
        cx, cy = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
        r = math.hypot(box[2] - box[0], box[3] - box[1]) / 2.0
        box = [cx - r, cy - r, cx + r, cy + r]
        # the part's top (~1mm) stays in the LiDAR's 3-5mm range, and so
        # does the plate; Z homed on top of the part only adds its height
        height = gcmd.get_float("HEIGHT", 1.0, minval=0.2, maxval=3.0)
        z = gcmd.get_float("Z", self.scan_z + height, minval=self.scan_z)
        yo = self._yo(z)
        ly0 = st["axis_minimum"][1] + yo + 0.5
        ay1 = self._laser_area(z)[3]
        rx0, rx1 = self._reach_x(ly0, ay1, z)
        lo, hi = (rx0, ly0), (rx1, ay1)
        plan = skew_plan(box, gcmd.get_float("MARGIN", 10.0, minval=4.0),
                         lo, hi, gcmd.get_float("STEP", 1.0, minval=0.2,
                                                maxval=2.0))
        if plan is None:
            raise gcmd.error("SKEW_SCAN: the part is out of the LiDAR's"
                             " reach")
        self._check_reach(gcmd, [(x, plan["y0"], x, plan["y1"])
                                 for x in plan["strips"]], z)
        gcmd.respond_info(
            "Skew scan %s: %d strips X%.0f-%.0f, Y%.0f-%.0f every %.1fmm"
            " (about %.0fs)" % (name, len(plan["strips"]),
                                plan["strips"][0] - 14,
                                plan["strips"][-1] + 14, plan["y0"],
                                plan["y1"], plan["step"], plan["est"]))
        bm = self.printer.lookup_object("bed_mesh", None)
        mesh = bm.get_mesh() if bm is not None else None
        if bm is not None:
            bm.set_mesh(None)
        try:
            for i, x in enumerate(plan["strips"]):
                sname = "skew_%02d" % (i,)
                self._scan_dwell(sname, x, plan["y0"], plan["y1"],
                                 plan["step"], z)
                self._svc({"cmd": "skew_strip", "sk": name, "scan": sname,
                           "first": i == 0}, timeout=60.0)
        finally:
            if bm is not None:
                bm.set_mesh(mesh)
        res = self._svc({"cmd": "skew_analyze", "sk": name, "rot": rot,
                         "x_dir": self.x_dir,
                         "meta": {"time": time.strftime("%Y-%m-%dT%H:%M"),
                                  "box": box, "plan": plan, "z": z}},
                        timeout=120.0)
        if not res.get("ok"):
            raise gcmd.error("SKEW_SCAN: %s" % (res.get("error"),))
        m = res["result"]
        self.last_result = m
        if not m["ok"]:
            raise gcmd.error("SKEW_SCAN: %s" % (m["reason"],))
        gcmd.respond_info(
            "Skew scan %s (ROT=%.0f, %s): %s corner %.3f +-%.3f deg, part"
            " %.2f x %.2f mm, sides at %+.2f deg, parallel within %.3f/%.3f"
            " deg, edge rms %s um, %s points" % (
                name, rot, m["mode"],
                "front" if m["mode"] == "diamond" else "front-left",
                m["alpha"], m["sigma"], m["size"][0], m["size"][1], m["phi"],
                m["parallel_deg"][0], m["parallel_deg"][1],
                "/".join("%.0f" % (v * 1000.0) for v in m["rms"].values()),
                "/".join(str(v) for v in m["points"].values())))
        if m["mode"] != "diamond":
            gcmd.respond_info(
                "Skew scan: sides along the rows are only placed to about a"
                " row; for a precise result lay the part at about 45 degrees")
        gcmd.respond_info(
            "Skew scan: next, turn the part a quarter turn where it lies"
            " (don't flip it over) and run SKEW_SCAN NAME=<other> ROT=%.0f,"
            " then SKEW_CALIBRATE NAMES=%s,<other>" % (rot + 90.0, name))

    desc_SKEW_CALIBRATE = ("XY skew from SKEW_SCANs of one part turned"
                           " between them (NAMES=a,b; APPLY=1 sets it)")

    def cmd_SKEW_CALIBRATE(self, gcmd):
        if not self.service:
            raise gcmd.error("SKEW_CALIBRATE: needs the lidar service")
        names = [n.strip() for n in gcmd.get("NAMES").split(",") if n.strip()]
        res = self._svc({"cmd": "skew_solve", "names": names,
                         "printed_skew": gcmd.get_float("PRINTED_SKEW", 0.0),
                         "length": gcmd.get_float("LENGTH", 100.0,
                                                  above=10.0)})
        if not res.get("ok"):
            raise gcmd.error("SKEW_CALIBRATE: %s" % (res.get("error"),))
        r = res["result"]
        self.last_result = r
        if not r["ok"]:
            raise gcmd.error("SKEW_CALIBRATE: %s" % (r["reason"],))
        ac, bd, ad = r["set_skew"]
        gcmd.respond_info(
            "Skew: the part's corner is %.3f deg as printed, so XY skew"
            " %+.3f +-%.3f deg = %+.3f mm per 100 mm (measuring error of the"
            " scans %+.3f deg, residuals %s). Klipper: SET_SKEW XY=%.4f,%.4f,"
            "%.4f" % (r["angle"], r["skew_deg"], r["sigma_deg"],
                      r["mm_per_100"], r["measurement_d"], r["residuals"],
                      ac, bd, ad))
        if not gcmd.get_int("APPLY", 0):
            return
        if self.printer.lookup_object("skew_correction", None) is None:
            raise gcmd.error("SKEW_CALIBRATE: no [skew_correction] section")
        if abs(r["skew_deg"]) > 1.0 or r["sigma_deg"] > 0.1:
            raise gcmd.error("SKEW_CALIBRATE: %+.3f +-%.3f deg looks wrong,"
                             " not applied" % (r["skew_deg"],
                                               r["sigma_deg"]))
        self.gcode.run_script_from_command(
            "SET_SKEW XY=%.4f,%.4f,%.4f\nSKEW_PROFILE SAVE=lidar" % (
                ac, bd, ad))
        gcmd.respond_info("Skew: in use now as profile 'lidar'; SAVE_CONFIG"
                          " keeps it (it is loaded at startup)")

    # ------------------------------------------------------------- analysis
    desc_LIDAR_PA_ANALYZE = "Find pressure advance from a LiDAR PA test scan"

    def cmd_LIDAR_PA_ANALYZE(self, gcmd):
        test = self.pa_test
        if test is None:
            tf = os.path.join(self.data_dir, "pa_test.json")
            if not os.path.exists(tf):
                raise gcmd.error("LiDAR: no PA test layout found")
            with open(tf) as f:
                test = json.load(f)
        if self.service:
            res = self._svc({"cmd": "pa_analyze", "base": gcmd.get("BASE"),
                             "scan": gcmd.get("SCAN"), "test": test},
                            timeout=120.0)["result"]
        else:
            res = self._pa_local(gcmd, test)
        self.last_result = res
        for line in res["report"]:
            gcmd.respond_info(line)
        if not res["ok"]:
            raise gcmd.error("LiDAR PA: %s" % (res.get("reason"),))
        pa = res["pa"]
        if gcmd.get_int("APPLY", 1):
            # saved for the test's filament (filament_pa), set now
            self._pf_save_pa(self._pf_key(test), res, "LiDAR")
        else:
            gcmd.respond_info("LiDAR pressure advance: %.4f (not saved)"
                              % (pa,))

    def _pa_local(self, gcmd, test):
        base = self.scans.get(gcmd.get("BASE"))
        scan = self.scans.get(gcmd.get("SCAN"))
        if base is None or scan is None:
            raise gcmd.error("LiDAR: scan %s/%s not in memory" % (
                gcmd.get("BASE"), gcmd.get("SCAN")))
        if base["ys"] != scan["ys"] or base["x"] != scan["x"]:
            raise gcmd.error("LiDAR: base and scan don't cover the same rows")
        line_x = [test["x0"] + i * test["pitch"] for i in range(
            len(test["pa"]))]
        A = []
        for r in range(len(scan["ys"])):
            A.append(line_areas(base["rows"][r], scan["rows"][r], scan["x"],
                                scan["x_dir"], line_x))
            self._yield()   # one row at a time: never block the reactor long
        res = pa_fit(scan["ys"], A, test)
        try:
            with open(os.path.join(self.data_dir, "pa_result.json"), "w") as f:
                json.dump(dict(res, areas=A, ys=scan["ys"]), f)
        except OSError:
            pass
        return res

    # ------------------------------------------------------- PA test print
    # --------------------------------------- PA + flow calibration print
    # One print for PA and/or flow (docs/camera.md; flow bands since 0.5.0):
    # 9 PA lines photographed by the LiDAR's camera (line WIDTH: the LiDAR
    # misreads thin translucent lines) and 6 one-layer bands at 92..112 %
    # judged by the camera (IR), the LiDAR (bare + printed strips) or both
    # (benchmark: the user picks with LIDAR_PA_SAVE / LIDAR_FLOW_SAVE). The
    # helper plans the print (pf_plan), takes and analyses the photos
    # (photo, pf_analyze); this plugin checks the paths, moves, scans and
    # saves the results. The flow is EXPERIMENTAL (the camera read ~4 % low
    # against a printed check on the K1 Max): FLOW_METHOD defaults to BOTH,
    # nothing saved until LIDAR_FLOW_SAVE. Without the helper (or in local
    # mode) LIDAR_PA_CALIBRATE prints the LiDAR-only PA test instead.
    desc_LIDAR_PA_FLOW_CALIBRATE = ("Print PA lines and/or flow bands"
                                    " (TESTS=PA,FLOW FLOW_METHOD=IR|LIDAR|"
                                    "BOTH), measure them, save the results")
    desc_LIDAR_PA_CALIBRATE = ("Print and measure a pressure advance test"
                               " (camera/LiDAR strips with the helper, else"
                               " the LiDAR-only test)")
    desc_LIDAR_PA_FLOW_STEP = ("Internal step of the PA/flow calibration"
                               " print (BARE, PHOTOS, ANALYZE)")
    desc_LIDAR_FLOW_SAVE = ("Save the flow of the last LiDAR benchmark"
                            " (METHOD=IR camera, METHOD=LIDAR)")
    desc_LIDAR_PA_SAVE = ("Save the PA of the last LiDAR benchmark"
                          " (METHOD=IR camera, METHOD=LIDAR)")
    PF_FILE = "lidar_pa_flow_test.gcode"
    # -------------------------------------------- where test prints go
    # The defaults are the K1 Max's; where they don't fit, the print is
    # centred in the laser area. X=/Y= must fit, else nothing is started.
    PA_PITCH = 3.0
    PA_SEG_LENS = (15.0, 20.0, 15.0, 20.0, 15.0, 20.0, 15.0)
    CROSS_HALF = 15.0

    def _place(self, gcmd, default, centred, checks):
        """(x, y) from X=/Y=, else default, else centred. checks(x, y) ->
        [(segs, z)] for _check_reach (z None: nozzle coordinates)."""
        x, y = gcmd.get_float("X", None), gcmd.get_float("Y", None)
        # not homed yet is fine: the travel limits are known, and the test
        # prints home in START_PRINT
        if x is None and y is None:
            class _G:
                error = self.printer.command_error
            try:
                for segs, z in checks(*default):
                    self._check_reach(_G(), segs, z, need_homed=False)
            except self.printer.command_error:
                default = centred
        pos = (default[0] if x is None else x, default[1] if y is None else y)
        for segs, z in checks(*pos):
            self._check_reach(gcmd, segs, z, need_homed=False)
        return pos

    def _area_centre(self, gcmd, z):
        x0, x1, y0, y1 = self._area_or_error(gcmd, z)
        return (x0 + x1) / 2.0, (y0 + y1) / 2.0

    def _pa_place(self, gcmd, lines):
        """Front-left line start (x0, y0) of LIDAR_PA_CALIBRATE's lines."""
        w = (lines - 1) * self.PA_PITCH
        length = sum(self.PA_SEG_LENS)
        cx, cy = self._area_centre(gcmd, self.scan_z)

        def checks(x0, y0):
            return [([(x0, y0, x0 + w, y0), (x0, y0 + length, x0 + w,
                                              y0 + length)], None),
                    ([(x0 + w / 2.0, y0 - 3.0, x0 + w / 2.0,
                       y0 + length + 3.0)], self.scan_z)]
        return self._place(gcmd, (130.0, 100.0),
                           (round(cx - w / 2.0, 1), round(cy - length / 2.0,
                                                          1)), checks)

    def _creality_place(self, gcmd):
        """Front-left corner of Creality's 27 x 139mm PA frame."""
        cx, cy = self._area_centre(gcmd, self.scan_z)

        def checks(ox, oy):
            return [([(ox, oy, ox + 27.0, oy), (ox, oy + 139.0, ox + 27.0,
                                                 oy + 139.0)], None)]
        return self._place(gcmd, (170.0, 60.0),
                           (round(cx - 13.5, 1), round(cy - 69.5, 1)), checks)

    def _cross_place(self, gcmd, z1, z2):
        """Centre of LIDAR_OFFSET_CALIBRATE's cross, scanned at Z1 and Z2."""
        h = self.CROSS_HALF
        centre = tuple(round(v, 1) for v in self._area_centre(gcmd, z2))

        def checks(cx, cy):
            return [([(cx, cy - h, cx, cy + h)], z) for z in (z1, z2)] + [
                ([(cx - 10.0, cy, cx + 10.0, cy),
                  (cx, cy - 10.0, cx, cy + 10.0),
                  (cx, cy - h - 12.0, cx, cy - h - 12.0)], None)]
        return self._place(gcmd, (150.0, 150.0), centre, checks)

    def _camera_ok(self):
        """The camera calibrations need the helper (numpy/PIL, the photos)
        and a module mounted like the K1 Max's (picture columns along -X:
        x_dir -1); `camera: False` in [lidar] switches them off."""
        cam = self.camera
        if cam is None:           # objects built without __init__ (tests)
            cam = getattr(self, "x_dir", -1.0) < 0
        return bool(self.service) and not self.svc_local and cam

    def cmd_LIDAR_PA_CALIBRATE(self, gcmd):
        """With the helper (not local): the PA lines of the PA/flow print,
        METHOD=IR (camera, the default when it is on), LIDAR (strips) or
        BOTH (benchmark); else the LiDAR-only PA test print."""
        if not self.service or self.svc_local:
            return self._pa_lidar_print(gcmd)
        return self._pf_calibrate(gcmd, tests="PA", pa_method=gcmd.get(
            "METHOD", "IR" if self._camera_ok() else "LIDAR"))

    PF_METHODS = {"IR": "ir", "LIDAR": "lidar", "BOTH": "both"}

    def cmd_LIDAR_PA_FLOW_CALIBRATE(self, gcmd):
        return self._pf_calibrate(gcmd)

    def _pf_calibrate(self, gcmd, tests=None, pa_method=None):
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        if not self.service:
            raise gcmd.error("LiDAR: the PA/flow calibration needs the helper"
                             " service ([lidar] service:)")
        if self.svc_local:
            # photos and bands are analysed with numpy/PIL, which the
            # printer may not have: refuse before anything is printed
            raise gcmd.error("LiDAR: the PA/flow calibration needs the helper"
                             " on another machine (numpy/PIL); the service on"
                             " this printer (local mode) can't run it;"
                             " LIDAR_PA_CALIBRATE prints the LiDAR-only PA"
                             " test instead")
        tests = [t.strip().lower() for t in (tests or gcmd.get(
            "TESTS", "PA,FLOW")).split(",") if t.strip()]
        if not tests or [t for t in tests if t not in ("pa", "flow")]:
            raise gcmd.error("LiDAR: TESTS=PA, FLOW or PA,FLOW")
        method = self.PF_METHODS.get(gcmd.get("FLOW_METHOD", "BOTH").upper())
        pa_method = self.PF_METHODS.get((pa_method or gcmd.get(
            "PA_METHOD", "IR")).upper())
        if method is None or pa_method is None:
            raise gcmd.error("LiDAR: PA_METHOD / FLOW_METHOD = IR, LIDAR or"
                             " BOTH")
        uses_ir = ("pa" in tests and pa_method != "lidar") or (
            "flow" in tests and method != "lidar")
        if uses_ir and not self._camera_ok():
            raise gcmd.error("LiDAR: the camera calibrations are off"
                             " ([lidar] camera: False, or x_dir is not -1);"
                             " use PA_METHOD=LIDAR / FLOW_METHOD=LIDAR")
        try:
            flows = [float(v) for v in gcmd.get(
                "FLOWS", "0.92,0.96,1.00,1.04,1.08,1.12").split(",")]
        except ValueError:
            flows = []
        if len(flows) < 3 or not all(0.5 < f < 1.5 for f in flows) or \
                flows != sorted(flows):
            raise gcmd.error("LiDAR: FLOWS= at least 3 rising factors, e.g."
                             " 0.92,0.96,1.00 (not percent)")
        toolhead = self.printer.lookup_object("toolhead")
        ext = toolhead.get_extruder()
        # last_filament_name is a full key: its name part (the test print's
        # START_PRINT gets a name; the key gets this nozzle again)
        name = gcmd.get("FILAMENT_NAME", "").strip() or split_filament_key(
            self._saved().get("last_filament_name", "") or "")[0]
        params = {
            "tests": tests, "flow_method": method, "pa_method": pa_method,
            "flows": flows,
            "extruder_temp": gcmd.get_float("EXTRUDER_TEMP", above=150.0),
            "bed_temp": gcmd.get_float("BED_TEMP", 60.0, minval=0.0),
            "filament_name": name,
            "filament_type": gcmd.get("FILAMENT_TYPE", "").strip(),
            "pa_start": gcmd.get_float("PA_START", 0.0, minval=0.0),
            "pa_step": gcmd.get_float("PA_STEP", 0.01, above=0.0),
            "speed": gcmd.get_float("SPEED", 40.0, above=5.0),
            "pa_keep": ext.get_status(self.reactor.monotonic()).get(
                "pressure_advance", 0.0),
            "fil_area": getattr(ext, "filament_area", 2.405),
            "max_accel": toolhead.max_accel}
        plans = {}

        def plan_at(x, y):
            if (x, y) not in plans:
                plans[(x, y)] = self._svc({"cmd": "pf_plan", "params": dict(
                    params, x=x, y=y)})
            return plans[(x, y)]

        def checks(x, y):
            p = plan_at(x, y)
            return [(p["segments"], None), (p["laser_segments"], 3.0)]
        # the K1 Max position where it fits, else everything the nozzle
        # does (the print, the cool-down spot, the laser's strips and
        # photos) centred in the travel
        p0 = plan_at(100.0, 35.0)
        pts = [(s[i], s[i + 1]) for s in p0["segments"] for i in (0, 2)]
        pts += [(s[i] - self._xo(3.0), s[i + 1] - self._yo(3.0))
                for s in p0["laser_segments"] for i in (0, 2)]
        st = toolhead.get_status(self.reactor.monotonic())
        lo, hi = st["axis_minimum"], st["axis_maximum"]
        centred = tuple(round(d + (lo[i] + hi[i]) / 2.0 - (
            min(p[i] for p in pts) + max(p[i] for p in pts)) / 2.0, 1)
            for i, d in ((0, 100.0), (1, 35.0)))
        x, y = self._place(gcmd, (100.0, 35.0), centred, checks)
        params.update(x=x, y=y)
        plan = plan_at(x, y)
        test = dict(plan["test"], job=time.strftime("%Y%m%d-%H%M%S"))
        if not os.path.isdir(self.data_dir):
            os.makedirs(self.data_dir)
        with open(os.path.join(self.data_dir, "pa_flow_test.json"), "w") as f:
            json.dump(test, f)
        with open(os.path.join(self.gcode_dir, self.PF_FILE), "w") as f:
            f.write("\n".join(plan["gcode"]) + "\n")
        self.pf = test
        what = []
        names = {"ir": "camera", "lidar": "LiDAR",
                 "both": "benchmark: camera and LiDAR"}
        if "pa" in test:
            what.append("PA %.3f-%.3f (%s)" % (
                test["pa"]["pa"][0], test["pa"]["pa"][-1], names[pa_method]))
        if "flow" in test:
            what.append("flow bands %s (%s)" % (
                "/".join("%.0f" % (f * 100) for f in flows), names[method]))
        a = test["area"]
        self.gcode.respond_info(
            "LiDAR calibration for %s at %.0f/%.0f C: %s; keep the plate clear"
            " X%.0f-%.0f Y%.0f-%.0f; starting %s" % (
                name or params["filament_type"] or "unknown",
                params["extruder_temp"], params["bed_temp"], ", ".join(what),
                a[0], a[2], a[1], a[3], self.PF_FILE))
        self.gcode.run_script_from_command(
            "SDCARD_PRINT_FILE FILENAME=%s" % (self.PF_FILE,))

    def _pa_lidar_print(self, gcmd):
        """The LiDAR-only PA test print (no helper or no camera): lines
        scanned before and after printing (thin translucent lines read low,
        so PA from the line HEIGHT can be less sure than the camera's)."""
        temp = gcmd.get_float("EXTRUDER_TEMP", above=150.0)
        bed = gcmd.get_float("BED_TEMP", minval=0.0)
        chamber = gcmd.get_float("CHAMBER_TEMP", 0.0, minval=0.0)
        pa0 = gcmd.get_float("PA_START", 0.0, minval=0.0)
        pas = gcmd.get_float("PA_STEP", 0.01, above=0.0)
        lines = gcmd.get_int("LINES", 9, minval=4, maxval=9)
        x0, y0 = self._pa_place(gcmd, lines)
        fast = gcmd.get_float("FAST", 150.0, above=20.0)
        slow = gcmd.get_float("SLOW", 20.0, above=1.0)
        height = gcmd.get_float("HEIGHT", 0.2, above=0.05)
        width = gcmd.get_float("WIDTH", 0.45, above=0.1)
        accel = gcmd.get_float("ACCEL", 5000.0, above=100.0)
        fan = gcmd.get_int("FAN", 64, minval=0, maxval=255)
        pitch = self.PA_PITCH
        # slow / fast segments along Y; slow ones are long enough to settle
        segs = [(ln, slow if i % 2 == 0 else fast)
                for i, ln in enumerate(self.PA_SEG_LENS)]
        y1 = y0 + sum(s[0] for s in segs)
        x1 = x0 + (lines - 1) * pitch
        cx = (x0 + x1) / 2.0
        toolhead = self.printer.lookup_object("toolhead")
        fil_area = getattr(toolhead.get_extruder(), "filament_area", 2.405)
        epm = height * width / fil_area
        test = {"x0": x0, "pitch": pitch, "y0": y0, "y1": y1,
                "pa": [round(pa0 + i * pas, 4) for i in range(lines)],
                "dirs": [1 if i % 2 == 0 else -1 for i in range(lines)],
                "segments": segs, "fast": fast, "slow": slow,
                "height": height, "width": width,
                # the PA is saved for this filament (filament_pa)
                "filament_name": gcmd.get("FILAMENT_NAME", "").strip() or str(
                    self._saved().get("last_filament_name") or ""),
                "filament_type": gcmd.get("FILAMENT_TYPE", "").strip()}
        if not os.path.isdir(self.data_dir):
            os.makedirs(self.data_dir)
        with open(os.path.join(self.data_dir, "pa_test.json"), "w") as f:
            json.dump(test, f)
        self.pa_test = test
        scan = "X=%.2f Y0=%.2f Y1=%.2f" % (cx, y0 - 3, y1 + 3)

        g = ["; LiDAR pressure advance test, written by lidar.py",
             "; PA %s" % (" ".join("%.3f" % p for p in test["pa"]),),
             "SET_PRINT_STATS_INFO TOTAL_LAYER=1",
             "EXCLUDE_OBJECT_DEFINE NAME=lidar_pa_test CENTER=%.1f,%.1f"
             " POLYGON=[[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f]]" % (
                 cx, (y0 + y1) / 2, x0 - 2, y0 - 2, x1 + 2, y0 - 2,
                 x1 + 2, y1 + 2, x0 - 2, y1 + 2),
             # the bare plate is scanned inside START_PRINT, after the nozzle
             # touch and before heating up and purging (_LIDAR_PRINT_SCAN)
             "SET_GCODE_VARIABLE MACRO=_LIDAR_PRINT_SCAN VARIABLE=x VALUE=%.2f"
             % (cx,),
             "SET_GCODE_VARIABLE MACRO=_LIDAR_PRINT_SCAN VARIABLE=y0 VALUE=%.2f"
             % (y0 - 3,),
             "SET_GCODE_VARIABLE MACRO=_LIDAR_PRINT_SCAN VARIABLE=y1 VALUE=%.2f"
             % (y1 + 3,),
             "START_PRINT EXTRUDER_TEMP=%.0f BED_TEMP=%.0f CHAMBER_TEMP=%.0f"
             % (temp, bed, chamber),
             "SET_PRINT_STATS_INFO CURRENT_LAYER=1",
             "M83", "G90",
             "SET_VELOCITY_LIMIT ACCEL=%.0f" % (accel,),
             "M106 S%d" % (fan,),
             "EXCLUDE_OBJECT_START NAME=lidar_pa_test",
             "G0 Z2 F600",
             "G0 X%.3f Y%.3f F9000" % (x0, y0),
             "G0 Z%.3f F600" % (height,)]
        # serpentine: each line starts where the last one ended, so there
        # are no travels to string across the lines
        for i, pa in enumerate(test["pa"]):
            x = x0 + i * pitch
            d = test["dirs"][i]
            g.append("SET_PRESSURE_ADVANCE ADVANCE=%.4f" % (pa,))
            y = y0 if d > 0 else y1
            for seglen, v in (segs if d > 0 else list(reversed(segs))):
                y += d * seglen
                g.append("G1 X%.3f Y%.3f E%.5f F%.0f" % (
                    x, y, seglen * epm, v * 60.0))
            if i + 1 < lines:
                g.append("G1 X%.3f E%.5f F%.0f" % (
                    x + pitch, pitch * epm, slow * 60.0))
        g += ["G1 E-0.8 F2400",
              "G0 Z3 F600",
              "EXCLUDE_OBJECT_END NAME=lidar_pa_test",
              "M106 S0",
              "SET_VELOCITY_LIMIT ACCEL=%.0f" % (toolhead.max_accel,),
              # cool down over the purge line, in front of the test, so
              # nothing drips onto the lines while they are scanned
              "G0 X%.3f Y%.3f F9000" % (cx, y0 - 12),
              "M104 S150",
              "M106 S255",
              "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155",
              "M106 S0",
              "LIDAR_SCAN NAME=pa_scan " + scan,
              "LIDAR_PA_ANALYZE BASE=pa_base SCAN=pa_scan",
              "END_PRINT"]
        fn = "lidar_pa_test.gcode"
        with open(os.path.join(self.gcode_dir, fn), "w") as f:
            f.write("\n".join(g) + "\n")
        gcmd.respond_info(
            "LiDAR PA test: %d lines, PA %.3f-%.3f, X%.0f-%.0f Y%.0f-%.0f;"
            " starting %s" % (lines, test["pa"][0], test["pa"][-1], x0 - 2,
                              x1 + 2, y0 - 2, y1 + 2, fn))
        self.gcode.run_script_from_command(
            "SDCARD_PRINT_FILE FILENAME=%s" % (fn,))


    def _pf_job(self, gcmd):
        """The running calibration's test (json), refusing stale ones."""
        st = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())
        if st.get("filename") != self.PF_FILE:
            raise gcmd.error("LIDAR_PA_FLOW_STEP: only inside %s" % (
                self.PF_FILE,))
        try:
            with open(os.path.join(self.data_dir, "pa_flow_test.json")) as f:
                disk = json.load(f)
        except (OSError, ValueError) as e:
            raise gcmd.error("LIDAR_PA_FLOW_STEP: no calibration job (%s)"
                             % (e,))
        if self.pf is None:
            self.pf = disk
        elif self.pf.get("job") != disk.get("job"):
            raise gcmd.error("LIDAR_PA_FLOW_STEP: stale calibration job %s"
                             " (file has %s)" % (self.pf.get("job"),
                                                 disk.get("job")))
        return self.pf

    def _pf_goto(self, x, y, z=3.0):
        """Laser (camera) position x, y at height z."""
        self.gcode.run_script_from_command(
            "G90\nG1 Z%.2f F600\nG1 X%.3f Y%.3f F9000\nM400\nG4 P300" % (
                z, x - self._xo(z), y - self._yo(z)))

    def _pf_photo(self, t, name, x, y, exposure):
        self._pf_goto(x, y)
        return self._svc({"cmd": "photo", "job": t["job"], "name": name,
                          "x": x, "y": y, "z": 3.0, "exposure": exposure,
                          "light": 1, "laser": 0}, timeout=60.0)

    def _pf_strips(self, t, suffix=""):
        for s in t.get("strips") or []:
            self._scan_dwell(s["name"] + suffix, s["x"], s["y0"], s["y1"],
                             0.4, 3.0, job=t.get("job"))

    def cmd_LIDAR_PA_FLOW_STEP(self, gcmd):
        t = self._pf_job(gcmd)
        step = gcmd.get("STEP", "").upper()
        if step == "BARE":
            # nozzle cool (no ooze on the plate), exposure for this plate,
            # a plate photo (photo exposure, fallback decision), the strips
            self.gcode.run_script_from_command(
                "M104 S150\nTEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155")
            pp = t["plate_photo"]
            self._pf_goto(pp["x"], pp["y"])
            ae = self._job_exposure()
            t["exposure"], t["x_range"] = ae["exposure"], ae.get("x_range")
            ph = self._pf_photo(t, "plate", pp["x"], pp["y"], 1000)
            med = ph.get("median") or 0.0    # None: brightness unreadable
            t["photo_exposure"] = 2000 if med < 20 else 1000
            # LiDAR PA strips: asked for, or a bright plate (the camera's
            # fallback)
            t["lidar_pa"] = "pa" in t and (
                t["pa"].get("method", "ir") != "ir" or med > 60)
            if t["lidar_pa"]:
                s = t["pa_strip"]
                self._scan_dwell("pf_pa_base", s["x"], s["y0"], s["y1"], 0.4,
                                 3.0, job=t.get("job"))
            self._pf_strips(t)
            self.gcode.respond_info(
                "LiDAR calibration: exposure %d (%s), plate %.0f -> photos at"
                " %d%s%s" % (t["exposure"], ae.get("x_range"), med,
                             t["photo_exposure"],
                             ", LiDAR PA strip too" if t["lidar_pa"] else "",
                             ", %d bare band strips" % len(t["strips"])
                             if t.get("strips") else ""))
        elif step == "PHOTOS":
            e = t.get("photo_exposure", 2000)
            for ph in t["photos"]:
                self._pf_photo(t, ph["name"], ph["x"], ph["y"],
                               ph.get("exposure") or e)
            if t.get("lidar_pa"):
                s = t["pa_strip"]
                self._scan_dwell("pf_pa_scan", s["x"], s["y0"], s["y1"], 0.4,
                                 3.0, job=t.get("job"))
            self._pf_strips(t, "_after")
        elif step == "ANALYZE":
            try:
                self._pf_analyze(t)
            finally:
                self.pf = None
        else:
            raise gcmd.error("LIDAR_PA_FLOW_STEP: STEP=BARE|PHOTOS|ANALYZE")

    def _pf_key(self, t):
        return self._fkey(t.get("filament_name"), t.get("filament_type"))

    def _pf_save_flow(self, key, fl, src):
        sv = self._saved()
        try:
            z = float(self._fs_lookup("fl_zoffset", key) or 0.0)
        except (TypeError, ValueError):
            z = 0.0
        saved = dict(sv.get("lidar_flow") or {})
        saved[key] = {"f": fl["f"], "dfdh": 0.0, "z": round(z, 4),
                      "t": time.strftime("%Y-%m-%d"), "src": src}
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=lidar_flow VALUE="%s"'
            % (repr(saved).replace(" ", ""),))
        self.gcode.respond_info(
            "LiDAR flow for %s (%s): %.0f %% -> M221 S%.1f at print start"
            " (keep the slicer's flow ratio at 1.0)" % (
                key, {"ir": "camera", "lidar": "LiDAR"}[src],
                fl["flow"] * 100, 100.0 / fl["f"]))

    def _pf_analyze(self, t):
        say = self.gcode.respond_info
        try:
            r = self._svc({"cmd": "pf_analyze", "job": t["job"], "test": t},
                          timeout=240.0)
        except self.printer.command_error as e:
            say("LiDAR calibration analysis failed, nothing saved: %s" % (e,))
            return
        pa, pas, flows = r.get("pa"), r.get("pas") or {}, r.get("flows") or {}
        for line in [l for m in sorted(pas) for l in pas[m].get("report")
                     or []] + [l for m in sorted(flows)
                               for l in flows[m].get("report") or []]:
            say(line)
        key, method = self._pf_key(t), r.get("flow_method")
        if pa is not None and pa.get("ok"):
            self._pf_save_pa(key, pa, r.get("pa_method"))
            self._bench_supersede("pa")
        elif pa is not None:
            say("LiDAR PA not saved: %s" % (pa.get("reason"),))
        if method in ("ir", "lidar"):
            fl = r.get("flow") or {}
            if fl.get("ok"):
                self._pf_save_flow(key, fl, method)
                self._bench_supersede("flow", key)
            else:
                say("LiDAR flow not saved: %s" % (fl.get("reason"),))
        bench = {}
        if r.get("pa_mode") == "both":
            bench["pa"] = pas
        if method == "both":
            bench["flow"] = flows
        if bench:
            self._pf_benchmark(key, t, bench)
        if r.get("html"):
            say("LiDAR calibration report: %s" % (r["html"],))

    def _pf_save_pa(self, key, pa, how):
        """Save a calibrated PA for this filament (filament_pa[key]; the
        exact key, START_PRINT's FILAMENT_APPLY finds it) and set it now."""
        saved = dict(self._saved().get("filament_pa") or {})
        saved[key] = round(pa["pa"], 4)
        self.gcode.run_script_from_command(
            "SET_PRESSURE_ADVANCE ADVANCE=%.4f\n"
            'SAVE_VARIABLE VARIABLE=filament_pa VALUE="%s"' % (
                pa["pa"], repr(saved).replace(" ", "")))
        self.gcode.respond_info(
            "LiDAR pressure advance: %.4f for %s (%s, saved for this"
            " filament, used from the next START_PRINT)" % (
                pa["pa"], key, how))

    BENCH_FILE = "flow_benchmark.json"
    BENCH_WHAT = (("pa", "PA", "LIDAR_PA_SAVE", lambda v: "%.4f" % v["pa"]),
                  ("flow", "flow", "LIDAR_FLOW_SAVE",
                   lambda v: "%.0f %%" % (v["flow"] * 100)))
    BENCH_HOW = (("ir", "IR", "camera"), ("lidar", "LIDAR", "LiDAR"))

    def _pf_benchmark(self, key, t, bench):
        """Keep the benchmark's results for LIDAR_PA_SAVE / LIDAR_FLOW_SAVE
        and ask in Fluidd which to save (Klipper's action:prompt; any
        screen: type the command)."""
        b = {"job": t["job"], "key": key, "results": bench, "saved": [],
             "filament_name": t.get("filament_name") or ""}
        self._bench_write(b)
        for what, label, cmd, fmt in self.BENCH_WHAT:
            if what not in bench:
                continue
            res = bench[what]
            self.gcode.respond_info(
                "LiDAR %s benchmark for %s: %s. Nothing saved: %s METHOD=IR"
                " or METHOD=LIDAR saves the one you trust." % (
                    label, key, ", ".join("%s %s" % (n, fmt(res[m]) if res.get(
                        m, {}).get("ok") else "no result")
                        for m, _, n in self.BENCH_HOW), cmd))
        self._bench_prompt(b)

    def _bench_write(self, b):
        with open(os.path.join(self.data_dir, self.BENCH_FILE), "w") as f:
            json.dump(b, f)

    def _bench_read(self):
        try:
            with open(os.path.join(self.data_dir, self.BENCH_FILE)) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _bench_supersede(self, what, key=None):
        """A normal calibration saved `what` (for filament key, flow): an
        older benchmark's value of it must not overwrite that later. (Runs
        before this job's own benchmark is written: the file is older.)"""
        b = self._bench_read()
        if not b or what not in (b.get("results") or {}):
            return
        if key is not None and self._key_new(b.get("key")) != key:
            return
        b["superseded"] = sorted(set(b.get("superseded", [])) | set([what]))
        try:
            self._bench_write(b)
        except OSError:
            pass

    def _bench_prompt(self, b):
        """The save prompt for what the benchmark measured and isn't saved
        yet; closed when nothing is left."""
        buttons = []
        for what, label, cmd, fmt in self.BENCH_WHAT:
            res = b["results"].get(what)
            if res is None or what in b["saved"] or what in b.get(
                    "superseded", []):
                continue
            for m, M, n in self.BENCH_HOW:
                if res.get(m, {}).get("ok"):
                    buttons.append("Save %s %s (%s)|%s METHOD=%s" % (
                        label, n, fmt(res[m]), cmd, M))
        if not buttons:
            self.gcode.run_script_from_command(
                'RESPOND TYPE=command MSG="action:prompt_end"')
            return
        g = ['RESPOND TYPE=command MSG="action:prompt_begin LiDAR benchmark'
             ' (%s)"' % (b["key"],)]
        g += ['RESPOND TYPE=command MSG="action:prompt_button %s|%s"' % (
            x, "primary" if i == 0 else "secondary")
            for i, x in enumerate(buttons)]
        g += ['RESPOND TYPE=command MSG="action:prompt_footer_button Close'
              '|RESPOND TYPE=command MSG=action:prompt_end"',
              'RESPOND TYPE=command MSG="action:prompt_show"']
        self.gcode.run_script_from_command("\n".join(g))

    def _bench_pick(self, gcmd, what):
        """(benchmark, chosen result) for LIDAR_PA_SAVE / LIDAR_FLOW_SAVE."""
        cmd = "LIDAR_%s_SAVE" % (what.upper(),)
        method = {"IR": "ir", "LIDAR": "lidar"}.get(
            gcmd.get("METHOD", "").upper())
        if method is None:
            raise gcmd.error("%s: METHOD=IR or METHOD=LIDAR" % (cmd,))
        b = self._bench_read()
        res = (b.get("results") or {}).get(what)
        if res is None:
            raise gcmd.error("%s: the last benchmark measured no %s (%s"
                             " METHOD=BOTH)" % (cmd, what, "LIDAR_%s_CALIBRATION"
                                                % (what.upper(),)))
        # a stale benchmark (old prompt button): refused, FORCE=1 saves
        if not gcmd.get_int("FORCE", 0):
            job = b.get("job")
            if what in b.get("superseded", []):
                raise gcmd.error(
                    "%s: a newer %s calibration was saved after benchmark %s;"
                    " not saved (FORCE=1 saves it anyway)" % (cmd, what, job))
            if what in b.get("saved", []):
                raise gcmd.error(
                    "%s: the %s of benchmark %s is already saved (FORCE=1"
                    " saves again)" % (cmd, what, job))
            last = str(self._saved().get("last_filament_name", "") or "")
            cur = self._pf_key({"filament_name": last})
            # the benchmark's key holds its nozzle (an old one: 0.4)
            bkey = self._key_new(b.get("key") or self._pf_key(b))
            if b.get("filament_name") and last and cur != bkey:
                raise gcmd.error(
                    "%s: benchmark %s was for %s, the filament now is %s;"
                    " not saved (FORCE=1 saves it anyway)" % (
                        cmd, job, bkey, cur))
        v = res.get(method) or {}
        if not v.get("ok"):
            raise gcmd.error("%s: the %s gave no %s in benchmark %s (%s)" % (
                cmd, method, what, b.get("job"), v.get("reason")))
        return b, method, v

    def _bench_saved(self, b, what):
        b["saved"] = sorted(set(b.get("saved", [])) | set([what]))
        self._bench_write(b)
        self._bench_prompt(b)

    def cmd_LIDAR_PA_SAVE(self, gcmd):
        b, method, v = self._bench_pick(gcmd, "pa")
        self._pf_save_pa(self._key_new(b["key"]), v,
                         {"ir": "camera", "lidar": "LiDAR"}[method])
        self._bench_saved(b, "pa")

    def cmd_LIDAR_FLOW_SAVE(self, gcmd):
        b, method, v = self._bench_pick(gcmd, "flow")
        self._pf_save_flow(self._key_new(b["key"]), v, method)
        self._bench_saved(b, "flow")

    # ------------------------------------------- Creality's PA test pattern
    desc_LIDAR_PA_CREALITY = "Print Creality's pressure advance test pattern"

    def cmd_LIDAR_PA_CREALITY(self, gcmd):
        eventtime = self.reactor.monotonic()
        state = self.printer.lookup_object("print_stats").get_status(
            eventtime)["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        temp = gcmd.get_float("EXTRUDER_TEMP", above=150.0)
        bed = gcmd.get_float("BED_TEMP", minval=0.0)
        chamber = gcmd.get_float("CHAMBER_TEMP", 0.0, minval=0.0)
        ox, oy = self._creality_place(gcmd)
        pa0 = gcmd.get_float("PA_START", 0.02, minval=0.0)
        pas = gcmd.get_float("PA_STEP", 0.004, above=0.0)
        g, grid = creality_pa_gcode(ox, oy, pa0, pas)
        toolhead = self.printer.lookup_object("toolhead")
        gcmd.respond_info(
            "Creality PA test at X%.0f-%.0f Y%.0f-%.0f, PA %.3f-%.3f" % (
                ox, ox + 27, oy, oy + 139, grid[0][0], grid[-1][-1]))
        # the object makes START_PRINT's adaptive mesh cover the frame
        self.gcode.run_script_from_command(
            "EXCLUDE_OBJECT_DEFINE RESET=1\n"
            "EXCLUDE_OBJECT_DEFINE NAME=creality_pa_test CENTER=%.1f,%.1f"
            " POLYGON=[[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f]]\n"
            "START_PRINT EXTRUDER_TEMP=%.0f BED_TEMP=%.0f CHAMBER_TEMP=%.0f" % (
                ox + 13.5, oy + 69.5, ox, oy, ox + 27, oy, ox + 27, oy + 139,
                ox, oy + 139, temp, bed, chamber))
        pa_was = toolhead.get_extruder().get_status(
            self.reactor.monotonic()).get("pressure_advance", 0.0)
        try:
            self.gcode.run_script_from_command("\n".join(
                ["M83", "G90", "SET_VELOCITY_LIMIT ACCEL=5000", "M106 S0"]
                + g + ["SET_PRESSURE_ADVANCE ADVANCE=%.4f" % (pa_was,)]))
        except Exception:
            self.gcode.run_script_from_command(
                "M221 S100\nSET_PRESSURE_ADVANCE ADVANCE=%.4f\n"
                "TURN_OFF_HEATERS\nEXCLUDE_OBJECT_DEFINE RESET=1" % (pa_was,))
            raise
        self.gcode.run_script_from_command(
            "END_PRINT\nEXCLUDE_OBJECT_DEFINE RESET=1")
        gcmd.respond_info(
            "Creality PA test done. PA per V (rows front to back, zig-zags"
            " left to right):\n" + "\n".join(
                "  " + "  ".join("%.3f" % v for v in row) for row in grid))

    # --------------------------------------------- LiDAR offset self-check
    desc_LIDAR_OFFSET_CALIBRATE = ("Print a small cross and measure where"
                                   " the LiDAR looks")

    def _scan_any(self, name, x, y0, y1, step, z):
        if self.mode == "dwell" and self.service:
            return self._scan_dwell(name, x, y0, y1, step, z)[0]
        return self._scan(name, x, y0, y1, step, z, self.captures)[0]

    def _cross_fit(self, name, test):
        if self.service:
            return self._svc({"cmd": "offset_analyze", "scan": name,
                              "test": test}, timeout=120.0)["result"]
        scan = self.scans.get(name)
        if scan is None:
            raise self.printer.command_error(
                "LiDAR: scan %s not in memory" % (name,))
        return cross_fit(scan, test, self._yield)

    def cmd_LIDAR_OFFSET_CALIBRATE(self, gcmd):
        if self._camera_ok():
            return self._offset_camera(gcmd)
        return self._offset_lidar(gcmd)

    def _offset_lidar(self, gcmd):
        """Without the helper's camera: a 2-layer cross scanned by the
        LiDAR at Z1 and Z2, saved from the LiDAR fit alone."""
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        temp = gcmd.get_float("EXTRUDER_TEMP", above=150.0)
        bed = gcmd.get_float("BED_TEMP", minval=0.0)
        chamber = gcmd.get_float("CHAMBER_TEMP", 0.0, minval=0.0)
        z1 = gcmd.get_float("Z1", 3.0, minval=2.0, maxval=5.0)
        z2 = gcmd.get_float("Z2", 5.0, minval=2.0, maxval=6.0)
        apply = gcmd.get_int("APPLY", 1)
        if z2 - z1 < 1.0:
            raise gcmd.error("LiDAR: Z2 must be at least 1mm above Z1")
        cx, cy = self._cross_place(gcmd, z1, z2)
        arm, lh, width, half = 10.0, 0.2, 0.6, self.CROSS_HALF
        test = {"cx": cx, "cy": cy, "arm": arm, "height": 2 * lh}
        toolhead = self.printer.lookup_object("toolhead")
        fil_area = getattr(toolhead.get_extruder(), "filament_area", 2.405)
        epm = lh * width / fil_area
        g = ["M83", "G90", "M106 S0"]
        for layer in (1, 2):
            z = layer * lh
            if layer == 2:
                g.append("M106 S128")
            # arm along X, then the arm along Y in two halves (no crossing
            # over the first arm with the nozzle down)
            for (xa, ya), (xb, yb) in (
                    ((cx - arm, cy), (cx + arm, cy)),
                    ((cx, cy - arm), (cx, cy - 2.0)),
                    ((cx, cy + 2.0), (cx, cy + arm))):
                ln = math.hypot(xb - xa, yb - ya)
                g += ["G0 Z%.2f F600" % (z + 1.0,),
                      "G0 X%.3f Y%.3f F9000" % (xa, ya),
                      "G0 Z%.2f F600" % (z,), "G1 E0.8 F2400",
                      "G1 X%.3f Y%.3f E%.5f F1200" % (xb, yb, ln * epm),
                      "G1 E-0.8 F2400"]
        g += ["G0 Z%.2f F600" % (z2,), "M106 S0",
              # cool down away from the scanned area, so nothing drips on it
              "G0 X%.3f Y%.3f F9000" % (cx, cy - half - 12.0),
              "M104 S150", "M106 S255",
              "TEMPERATURE_WAIT SENSOR=extruder MAXIMUM=155", "M106 S0"]
        gcmd.respond_info(
            "LiDAR offset check: cross at X%.0f Y%.0f, scans at Z%.1f and"
            " Z%.1f" % (cx, cy, z1, z2))
        # the object keeps the purge line out of the scanned area and makes
        # the adaptive mesh cover it
        self.gcode.run_script_from_command(
            "EXCLUDE_OBJECT_DEFINE RESET=1\n"
            "EXCLUDE_OBJECT_DEFINE NAME=lidar_offset_cross CENTER=%.1f,%.1f"
            " POLYGON=[[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f]]\n"
            "START_PRINT EXTRUDER_TEMP=%.0f BED_TEMP=%.0f CHAMBER_TEMP=%.0f" % (
                cx, cy, cx - half, cy - half - 2, cx + half, cy - half - 2,
                cx + half, cy + half + 2, cx - half, cy + half + 2,
                temp, bed, chamber))
        fits = []
        try:
            self.gcode.run_script_from_command("\n".join(g))
            for i, z in enumerate((z1, z2)):
                name = "offset_z%d" % (i + 1,)
                xo, yo = self._xo(z), self._yo(z)
                self._scan_any(name, cx, cy - half, cy + half, 0.2, z)
                fits.append((z, xo, yo, self._cross_fit(name, test)))
        except Exception:
            self.gcode.run_script_from_command(
                "TURN_OFF_HEATERS\nEXCLUDE_OBJECT_DEFINE RESET=1")
            raise
        self.gcode.run_script_from_command(
            "END_PRINT\nEXCLUDE_OBJECT_DEFINE RESET=1")
        res = offset_solve(fits, test, self.offset_z)
        res["old"] = [round(self.x_offset, 3), round(self.y_offset, 3),
                      round(self.x_per_z, 4), round(self.y_per_z, 4)]
        self.last_result = res
        try:
            with open(os.path.join(self.data_dir, "offset_result.json"),
                      "w") as f:
                json.dump(res, f)
        except OSError:
            pass
        for line in res["report"]:
            gcmd.respond_info(line)
        if not res["ok"]:
            raise gcmd.error("LiDAR offset: %s" % (res["reason"],))
        new = (res["x_offset"], res["y_offset"], res["x_per_z"],
               res["y_per_z"])
        if abs(new[0] - self.x_offset) > 5 or abs(new[1] - self.y_offset) > 5:
            raise gcmd.error("LiDAR offset: more than 5mm from the current"
                             " one, not applied (check the cross)")
        if not apply:
            return
        for (attr, var), v in zip(self.OFFSET_VARS, new):
            setattr(self, attr, v)
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=%s VALUE=%.4f" % (var, v))
        self.offset_source = "saved by LIDAR_OFFSET_CALIBRATE"
        self._module_save_current()
        gcmd.respond_info("LiDAR offset saved: X%.2f Y%.2f at Z%.1f, per mm"
                          " Z X%+.3f Y%+.3f" % (new[0], new[1],
                                                self.offset_z, new[2], new[3]))

    def _offset_camera(self, gcmd):
        """A 1-layer cross (0.2 mm, arms +-7 mm: taller steps confuse the
        module's line finder, the line ends are dim on dark plates), looked
        at by the LiDAR's camera at Z1 and Z2 (fill-light picture of the
        cross + laser picture, same pose; the helper finds where the profile's
        x = 0 on the laser line lies) and scanned by the LiDAR as a check
        (the helper finds the cross). Saved when camera and LiDAR agree
        within 0.15 mm; when the LiDAR fit fails (a thin white 1-layer cross
        is nearly invisible to it) the camera alone, within 1 mm of the
        current offsets."""
        state = self.printer.lookup_object("print_stats").get_status(
            self.reactor.monotonic())["state"]
        if state in ("printing", "paused"):
            raise gcmd.error("LiDAR: not while a print is running")
        temp = gcmd.get_float("EXTRUDER_TEMP", above=150.0)
        bed = gcmd.get_float("BED_TEMP", minval=0.0)
        chamber = gcmd.get_float("CHAMBER_TEMP", 0.0, minval=0.0)
        z1 = gcmd.get_float("Z1", 3.0, minval=2.0, maxval=5.0)
        z2 = gcmd.get_float("Z2", 5.0, minval=2.0, maxval=6.0)
        apply = gcmd.get_int("APPLY", 1)
        if z2 - z1 < 1.0:
            raise gcmd.error("LiDAR: Z2 must be at least 1mm above Z1")
        cx, cy = self._cross_place(gcmd, z1, z2)
        half = self.CROSS_HALF
        toolhead = self.printer.lookup_object("toolhead")
        fil_area = getattr(toolhead.get_extruder(), "filament_area", 2.405)
        plan = self._svc({"cmd": "offset_plan", "params": {
            "cx": cx, "cy": cy, "z1": z1, "z2": z2, "fil_area": fil_area}})
        test = plan["test"]
        self._check_reach(gcmd, plan["segments"], need_homed=False)
        for z in (z1, z2):
            self._check_reach(gcmd, [(cx, cy - half, cx, cy + half)], z=z,
                              need_homed=False)
        job = "offset-" + time.strftime("%Y%m%d-%H%M%S")
        gcmd.respond_info(
            "LiDAR offset check: 1-layer cross at X%.0f Y%.0f, photos and"
            " scans at Z%.1f and Z%.1f" % (cx, cy, z1, z2))
        # the object keeps the purge line out of the cross's area and makes
        # the adaptive mesh cover it
        self.gcode.run_script_from_command(
            "EXCLUDE_OBJECT_DEFINE RESET=1\n"
            "EXCLUDE_OBJECT_DEFINE NAME=lidar_offset_cross CENTER=%.1f,%.1f"
            " POLYGON=[[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f],[%.1f,%.1f]]\n"
            "START_PRINT EXTRUDER_TEMP=%.0f BED_TEMP=%.0f CHAMBER_TEMP=%.0f" % (
                cx, cy, cx - half, cy - half - 2, cx + half, cy - half - 2,
                cx + half, cy + half + 2, cx - half, cy + half + 2,
                temp, bed, chamber))
        fits, shots = [], []
        try:
            self.gcode.run_script_from_command("\n".join(plan["gcode"]))
            self._pf_goto(cx, cy, z1)
            ae = self._job_exposure()
            for i, z in enumerate((z1, z2)):
                xo, yo = self._xo(z), self._yo(z)
                self._pf_goto(cx, cy, z)
                for kind, light, laser, e in (("light", 1, 0, 2000),
                                              ("laser", 0, 1, ae["exposure"])):
                    self._svc({"cmd": "photo", "job": job,
                               "name": "z%d_%s" % (i + 1, kind), "x": cx,
                               "y": cy, "z": z, "exposure": e, "light": light,
                               "laser": laser}, timeout=60.0)
                shots.append({"z": z, "light": "z%d_light" % (i + 1,),
                              "laser": "z%d_laser" % (i + 1,),
                              "nozzle": [cx - xo, cy - yo]})
                name = "offset_z%d" % (i + 1,)
                self._scan_any(name, cx, cy - half, cy + half, 0.2, z)
                fits.append((z, xo, yo, self._cross_fit(name, test)))
        except Exception:
            self.gcode.run_script_from_command(
                "TURN_OFF_HEATERS\nEXCLUDE_OBJECT_DEFINE RESET=1")
            raise
        self.gcode.run_script_from_command(
            "END_PRINT\nEXCLUDE_OBJECT_DEFINE RESET=1")
        lid = offset_solve(fits, test, self.offset_z)
        cam = self._svc({"cmd": "offset_cam", "job": job, "test": test,
                         "photos": shots, "ref_z": self.offset_z},
                        timeout=120.0)
        res = {"camera": dict((k, v) for k, v in cam.items() if k != "ok"),
               "lidar": lid,
               "old": [round(self.x_offset, 3), round(self.y_offset, 3),
                       round(self.x_per_z, 4), round(self.y_per_z, 4)]}
        self.last_result = res
        try:
            with open(os.path.join(self.data_dir, "offset_result.json"),
                      "w") as f:
                json.dump(res, f)
        except OSError:
            pass
        for line in (cam.get("report") or []) + (lid.get("report") or []):
            gcmd.respond_info(line)
        if not cam.get("ok_cam", cam.get("ok")):
            raise gcmd.error("LiDAR offset: not saved (camera: %s, LiDAR: %s)"
                             % (cam.get("reason"), lid.get("reason") or "ok"))
        if lid.get("ok"):
            dx = abs(cam["x_offset"] - lid["x_offset"])
            dy = abs(cam["y_offset"] - lid["y_offset"])
            if dx > 0.15 or dy > 0.15:
                raise gcmd.error("LiDAR offset: camera and LiDAR disagree by"
                                 " X%.2f Y%.2f mm, not saved" % (dx, dy))
            check = "LiDAR within X%.2f Y%.2f" % (dx, dy)
        else:
            # a thin white 1-layer cross is nearly invisible to the LiDAR
            # (the laser light spreads inside the plastic): the camera alone,
            # if it stays within 1 mm of the current offsets
            dx = abs(cam["x_offset"] - self.x_offset)
            dy = abs(cam["y_offset"] - self.y_offset)
            if dx > 1.0 or dy > 1.0:
                raise gcmd.error(
                    "LiDAR offset: the LiDAR couldn't check it (%s) and the"
                    " camera is X%.2f Y%.2f mm from the current offsets, not"
                    " saved" % (lid.get("reason"), dx, dy))
            check = "camera only, the LiDAR couldn't see the cross"
        new = (cam["x_offset"], cam["y_offset"], cam["x_per_z"],
               cam["y_per_z"])
        if abs(new[0] - self.x_offset) > 5 or abs(new[1] - self.y_offset) > 5:
            raise gcmd.error("LiDAR offset: more than 5mm from the current"
                             " one, not applied (check the cross)")
        if not apply:
            return
        for (attr, var), v in zip(self.OFFSET_VARS, new):
            setattr(self, attr, v)
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=%s VALUE=%.4f" % (var, v))
        self.offset_source = "saved by LIDAR_OFFSET_CALIBRATE (camera)"
        self._module_save_current()
        gcmd.respond_info("LiDAR offset saved: X%.2f Y%.2f at Z%.1f, per mm"
                          " Z X%+.3f Y%+.3f (%s)" % (
                              new[0], new[1], self.offset_z, new[2], new[3],
                              check))


def creality_pa_gcode(ox, oy, pa0, pas):
    """Creality's PA test pattern, from Auto_pressure_advance_testpadvance.gcode
    (/etc/sysConfig/defData, firmware 1.3.5) which their LiDAR app prints and
    scans. Same moves, but absolute from the frame corner (ox, oy) instead of
    the file's G92 shifts, a Z hop between the boxes and no M205.

    Frame 27 x 139mm; five flow boxes at 140% flow; four zig-zags 2mm apart
    at 180mm/s, each V at its own PA: zig-zag k (left to right), V i (front
    to back) runs at pa0 + pas * (k + 4 * i). Returns (gcode lines, PA grid).
    """
    g = []

    def mv(x, y, e=None, f=1200.0, bx=0.0, by=0.0):
        cmd = "G1 X%.3f Y%.3f" % (ox + bx + x, oy + by + y)
        if e is not None:
            cmd += " E%.6f" % (e,)
        g.append(cmd + " F%.0f" % (f,))

    # frame
    g += ["G0 Z3 F600"]
    mv(0, 139, f=12000)
    g += ["G1 Z0.2 F600", "G1 E0.8 F2400"]
    for x, y, e in ((0, 0, 6.95), (27, 0, 1.35), (27, 0.4, 0.02),
                    (0.4, 0.4, 1.33), (0.4, 4.4, 0.2), (27, 4.4, 1.33),
                    (27, 139, 6.73), (0.4, 139, 1.33), (0.4, 10.4, 6.43),
                    (13.5, 10.4, 0.66), (13.5, 6.4, 0.2), (27, 6.4, 0.675)):
        mv(x, y, e)
    g += ["G1 E-0.8 F2400", "G0 Z3 F600"]
    # flow boxes (Creality's file moves its origin by X1 Y7 here)
    g += ["M221 S140", "SET_PRESSURE_ADVANCE ADVANCE=0.04"]
    # (start x, start y, opposite x, opposite y, E along x, E along y)
    boxes = [(10, 130, 25, 125, 0.75, 0.25)] + [
        (1, y, 12, y + 10, 0.5, 0.5) for y in (112.5, 87.5, 62.5, 37.5, 12.5)]
    for xa, ya, xb, yb, ex, ey in boxes:
        mv(xa, ya, f=18000, bx=1, by=7)
        g += ["G1 Z0.2 F600", "G1 E0.8 F2400"]
        mv(xb, ya, ex, bx=1, by=7)
        mv(xb, yb, ey, bx=1, by=7)
        mv(xa, yb, ex, bx=1, by=7)
        mv(xa, ya, ey, bx=1, by=7)
        g += ["G1 E-0.8 F2400", "G0 Z3 F600"]
    # zig-zags
    g += ["M221 S110"]
    grid = [[round(pa0 + pas * (k + 4 * i), 4) for k in range(4)]
            for i in range(5)]
    for k in range(4):
        bx = 1 + 2 * k
        g += ["SET_PRESSURE_ADVANCE ADVANCE=0.04"]
        mv(15, -7, f=18000, bx=bx, by=7)
        g += ["G1 E0.8 F2400", "G1 Z0.2 F600"]
        mv(15, 5, 0.6, bx=bx, by=7)
        for i in range(5):
            g.append("SET_PRESSURE_ADVANCE ADVANCE=%.4f" % (grid[i][k],))
            mv(2.5, 17.5 + 25 * i, 0.883883, 10800, bx=bx, by=7)
            mv(15.0, 30.0 + 25 * i, 0.883883, 10800, bx=bx, by=7)
        g.append("SET_PRESSURE_ADVANCE ADVANCE=0")
        mv(18, 130, 0.23, bx=bx, by=7)
        g += ["G1 E-0.8 F2400", "G0 Z3 F600"]
        mv(27, 130, f=18000, bx=bx, by=7)
        mv(27, -7, f=18000, bx=bx, by=7)
    g.append("M221 S100")
    return g, grid


def load_config(config):
    return Lidar(config)
