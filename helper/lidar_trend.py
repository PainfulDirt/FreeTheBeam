#!/usr/bin/env python3
# The LiDAR trend page: one HTML page with the LiDAR's calibration values
# over time, made on the helper computer by lidar_service.py's trend_page
# and written to trend.html in the service's data folder
# (/var/lib/k1-lidar/trend.html with helper/install.sh).
#
#   render(snapshots, logs, mesh) -> str
#     snapshots: [{"time", "vars"}], the saved lidar_* / fl_* variables as
#                LIDAR_TREND / LIDAR_PREFLIGHT sent them (trend/vars.jsonl)
#     logs:      {kind: [rec]}, the trend_log records (trend/<kind>.jsonl)
#     mesh:      {"xs", "ys", "matrix"} (the active probed mesh) or None
#
# Stdlib only; every text that comes from outside is escaped (html.escape).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import html
import json
import math
import time

from lidar_checks import zero_dist

# the variables the page draws: always kept in a snapshot (while it fits)
TREND_KEYS = ("lidar_x_offset", "lidar_y_offset", "lidar_zero_log",
              "fl_bias")
# other variables are kept only when this small (JSON bytes)
SMALL_VAR = 512
MAX_POINTS = 500          # the newest points of a series that are drawn
RECENT = 8                # records per kind in the "recent" tables
COLOURS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e",
           "#17becf", "#8c564b", "#e377c2")
W, H, PAD = 640, 180, 40  # chart size and margin (px)


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) \
        and math.isfinite(v)


def _esc(v):
    return html.escape(str(v), quote=True)


def _size(v):
    try:
        return len(json.dumps(v, sort_keys=True))
    except (TypeError, ValueError):
        return None


def snapshot_vars(variables, limit):
    """The part of the saved variables a snapshot keeps: the ones the page
    draws (TREND_KEYS) and any other of at most SMALL_VAR bytes of JSON;
    while the whole is over `limit` bytes, the others go first, the
    largest first, then the drawn ones (largest first)."""
    if not isinstance(variables, dict):
        return {}
    keep = {}
    for k, v in variables.items():
        n = _size(v) if isinstance(k, str) else None
        if n is not None and (k in TREND_KEYS or n <= SMALL_VAR):
            keep[k] = (n, v)
    order = sorted(keep, key=lambda k: (k in TREND_KEYS, -keep[k][0], k))
    snap = dict((k, nv[1]) for k, nv in keep.items())
    while order and _size(snap) > limit:
        del snap[order.pop(0)]
    return snap


def _time(v):
    """Seconds since the epoch of a record's time ("YYYY-MM-DD HH:MM:SS",
    with T or without the seconds, or a number); None when unreadable."""
    if _num(v):
        return float(v)
    if not isinstance(v, str):
        return None
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%dT%H:%M:%S", "%Y-%m-%d %H:%M",
                "%Y-%m-%dT%H:%M"):
        try:
            return time.mktime(time.strptime(v.strip(), fmt))
        except (ValueError, OverflowError):
            pass
    return None


def _series_from_snapshots(snapshots):
    """{chart: {key: [(t, value)]}} of the snapshots' variables."""
    out = {"x": {}, "y": {}, "zero": {}, "bias": {}}
    for s in snapshots if isinstance(snapshots, list) else ():
        if not isinstance(s, dict) or not isinstance(s.get("vars"), dict):
            continue
        t = _time(s.get("time"))
        if t is None:
            continue
        v = s["vars"]
        for chart, key in (("x", "lidar_x_offset"), ("y", "lidar_y_offset")):
            if _num(v.get(key)):
                out[chart].setdefault(key, []).append((t, float(v[key])))
        z = zero_dist(v.get("lidar_zero_log"))
        if z is not None and math.isfinite(z):
            out["zero"].setdefault("zero", []).append((t, z))
        bias = v.get("fl_bias")
        if isinstance(bias, dict):
            for plate, table in bias.items():
                if not isinstance(table, dict):
                    continue
                for fkey, b in table.items():
                    if _num(b):
                        out["bias"].setdefault(
                            "%s / %s" % (plate, fkey), []).append(
                                (t, float(b)))
    return out


def _records(logs, kind):
    recs = logs.get(kind) if isinstance(logs, dict) else None
    return [r for r in recs if isinstance(r, dict)] \
        if isinstance(recs, list) else []


def _series_from_preflight(logs):
    out = {"module_temp": [], "coverage": []}
    for r in _records(logs, "preflight"):
        t = _time(r.get("date"))
        if t is None:
            continue
        for key, src in (("module_temp", "temp"), ("coverage", "coverage")):
            if _num(r.get(src)):
                out[key].append((t, float(r[src])))
    return out


def _day(t):
    return time.strftime("%Y-%m-%d", time.localtime(t))


def chart(title, series, unit=""):
    """An SVG line chart: series {key: [(t, value)]}, one polyline each
    (data-key = its key), or "no data yet"."""
    series = dict((k, sorted(p)[-MAX_POINTS:]) for k, p in series.items()
                  if p)
    out = ['<section><h2>%s</h2>' % (_esc(title),)]
    if not series:
        out.append('<p class="empty">no data yet</p></section>')
        return "".join(out)
    pts = [p for ps in series.values() for p in ps]
    t0, t1 = min(p[0] for p in pts), max(p[0] for p in pts)
    v0, v1 = min(p[1] for p in pts), max(p[1] for p in pts)
    if t1 - t0 < 1.0:
        t0, t1 = t0 - 3600.0, t1 + 3600.0
    if v1 - v0 < 1e-6:
        pad = max(abs(v0) * 0.01, 0.001)
        v0, v1 = v0 - pad, v1 + pad

    def xy(t, v):
        return (PAD + (t - t0) / (t1 - t0) * (W - 2 * PAD),
                H - PAD / 2 - (v - v0) / (v1 - v0) * (H - PAD))
    out.append('<svg width="%d" height="%d" viewBox="0 0 %d %d">' % (
        W, H, W, H))
    out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none"'
               ' stroke="#ccc"/>' % (PAD, PAD / 2, W - 2 * PAD, H - PAD))
    out.append('<text x="2" y="%d" class="ax">%s</text>' % (
        PAD / 2 + 10, _esc("%.4g%s" % (v1, unit))))
    out.append('<text x="2" y="%d" class="ax">%s</text>' % (
        H - PAD / 2, _esc("%.4g%s" % (v0, unit))))
    out.append('<text x="%d" y="%d" class="ax">%s</text>' % (
        PAD, H - 4, _esc(_day(t0))))
    out.append('<text x="%d" y="%d" class="ax" text-anchor="end">%s</text>'
               % (W - PAD, H - 4, _esc(_day(t1))))
    legend = []
    for i, key in enumerate(sorted(series)):
        col = COLOURS[i % len(COLOURS)]
        ps = [xy(t, v) for t, v in series[key]]
        out.append('<polyline data-key="%s" fill="none" stroke="%s"'
                   ' stroke-width="1.5" points="%s"><title>%s</title>'
                   '</polyline>' % (
                       _esc(key), col,
                       " ".join("%.1f,%.1f" % p for p in ps), _esc(key)))
        for (x, y), (t, v) in zip(ps, series[key]):
            out.append('<circle cx="%.1f" cy="%.1f" r="2" fill="%s"><title>'
                       '%s</title></circle>' % (x, y, col, _esc(
                           "%s %s: %.4g%s" % (
                               time.strftime("%Y-%m-%d %H:%M",
                                             time.localtime(t)),
                               key, v, unit))))
        legend.append('<span style="color:%s">&#9632;</span> %s' % (
            col, _esc(key)))
    out.append('</svg><p class="legend">%s</p></section>' % (
        " &nbsp; ".join(legend),))
    return "".join(out)


def _mesh_section(mesh, heat_svg):
    out = ['<section><h2>Active mesh</h2>']
    try:
        xs, ys, m = mesh["xs"], mesh["ys"], mesh["matrix"]
        vals = [[float(v) if _num(v) else None for v in row] for row in m]
        seen = [v for row in vals for v in row if v is not None]
        if not seen or len(xs) < 1 or len(ys) < 1:
            raise ValueError("empty")
        mean = sum(seen) / len(seen)
        vals = [[None if v is None else v - mean for v in row]
                for row in vals]
        lim = max(0.05, max(abs(v - mean) for v in seen))
        step = float(xs[1]) - float(xs[0]) if len(xs) > 1 else 10.0
        if not step > 0:
            raise ValueError("step")
        if heat_svg is None:
            from lidar_service import _heat_svg as heat_svg
        out.append(heat_svg(vals, float(xs[0]), float(ys[0]), step, lim,
                            _esc("%dx%d points, range %.3f mm (blue low,"
                                 " red high, +-%.3f mm)" % (
                                     len(xs), len(ys),
                                     max(seen) - min(seen), lim))))
    except (TypeError, ValueError, KeyError, IndexError):
        out.append('<p class="empty">no mesh yet</p>')
    out.append('</section>')
    return "".join(out)


KINDS = ("preflight", "soak", "plate", "purge", "layer")


def _recent(logs):
    out = ['<section><h2>Recent checks</h2>']
    any_rec = False
    for kind in KINDS:
        recs = _records(logs, kind)[-RECENT:]
        if not recs:
            continue
        any_rec = True
        out.append('<h3>%s</h3><table>' % (_esc(kind),))
        for r in reversed(recs):
            rest = dict((k, v) for k, v in r.items() if k != "date")
            try:
                text = json.dumps(rest, sort_keys=True)
            except (TypeError, ValueError):
                text = repr(rest)
            if len(text) > 300:
                text = text[:300] + "..."
            out.append('<tr><td>%s</td><td><code>%s</code></td></tr>' % (
                _esc(r.get("date", "")), _esc(text)))
        out.append('</table>')
    if not any_rec:
        out.append('<p class="empty">no data yet</p>')
    out.append('</section>')
    return "".join(out)


STYLE = (
    "body{font-family:sans-serif;margin:1em;max-width:700px}"
    "h2{font-size:1.1em;margin:1.2em 0 .3em}"
    "h3{font-size:1em;margin:.8em 0 .2em}"
    ".ax{font-size:10px;fill:#555}.empty{color:#888}"
    ".legend{font-size:.85em;margin:.2em 0}"
    "table{border-collapse:collapse;font-size:.8em}"
    "td{border-top:1px solid #ddd;padding:2px 6px;vertical-align:top}")


def render(snapshots, logs, mesh, heat_svg=None):
    """The whole page. heat_svg: lidar_service._heat_svg (passed by the
    service; imported from lidar_service when None)."""
    s = _series_from_snapshots(snapshots)
    pf = _series_from_preflight(logs)
    parts = [
        '<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
        '<title>LiDAR trend</title><style>%s</style></head><body>'
        % (STYLE,),
        '<h1>LiDAR trend</h1><p>made %s</p>' % (
            _esc(time.strftime("%Y-%m-%d %H:%M")),),
        chart("LiDAR X offset (lidar_x_offset)", s["x"], " mm"),
        chart("LiDAR Y offset (lidar_y_offset)", s["y"], " mm"),
        chart("Zero distance (lidar_zero_log median)", s["zero"], " mm"),
        chart("First-layer bias (fl_bias, plate / filament)", s["bias"],
              " mm"),
        chart("Pre-flight module temperature",
              {"module_temp": pf["module_temp"]}, " C"),
        chart("Pre-flight coverage", {"coverage": pf["coverage"]}),
    ]
    if mesh is not None:
        parts.append(_mesh_section(mesh, heat_svg))
    else:
        parts.append('<section><h2>Active mesh</h2><p class="empty">no mesh'
                     ' yet</p></section>')
    parts.append(_recent(logs))
    parts.append('</body></html>\n')
    return "".join(parts)
