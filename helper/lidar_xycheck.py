"""LIDAR_XY_CHECK's calculation: how evenly an X/Y motor really moves the head,
from photos of the bare plate (LiDAR module camera). Runs in lidar_service.py
on the helper, never on the printer (numpy, PIL).

Two photos a few mm apart see the same bumps of the plate, so how far the
picture moved is how far the head moved. The light moves with the camera and
the glints change with it: only neighbouring photos match (2-3 mm; 6 mm
spoils the result). Added up they give the head's track along one row; a
running straight line comes off it, because slow changes of the camera height
(0.02 mm = 0.08 % of the scale) look the same as slow position errors.

Seen: bad spots of a belt, a pulley out of true, the difference between
arriving from the two sides. Not seen: absolute scale, skew, anything longer
than about 90 mm of belt. Measured on one K1 Max on 2026-12-31; the limits
below come from it and are provisional.
"""
import html
import os
import queue
import threading

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

MM_PX = 0.0194          # mm per px at the module's working distance
TILE = 256
MIN_TILES = 8           # tiles that must agree on one shift
GOOD_Q, GOOD_TILES = 0.45, 12       # the exposure is good enough
HALF = 45.0             # mm of belt, half width of the running line
NOISE_MAX = 10.0        # um: more = no verdict
BAD_MAX = 0.05          # share of pairs without a match: more = no verdict
SPOT_MIN, SPOT_NOISE = 25.0, 5.0    # um; times the noise
# a spot stands out of the row's own ripple (pulleys: a wave every ~40 mm of
# belt, tops of 20-34 um): its top against the 90 % mark of the rest. The belt
# spot of 2026-12-31: 2.1, the highest plain tops of 2027-01-01: 1.5 and 1.6
STAND_OUT = 1.75
PULLEY_MARK = 20.0      # um; a good pulley makes 5-10
SAME = 10.0             # um rms between two runs


# --- matching two photos -----------------------------------------------------
def load(path):
    from PIL import Image
    with Image.open(path) as im:
        return np.asarray(im.convert("L"), np.float32)


def prepare(img):
    """High-pass + local contrast, so the light's bright spot, which moves
    with the camera, doesn't pull the match towards zero."""
    f = np.fft.rfft2(img)
    n = np.fft.fftfreq(img.shape[0])[:, None]
    m = np.fft.rfftfreq(img.shape[1])[None]
    q = -2.0 * np.pi ** 2 * (n * n + m * m)

    def blur(ft, s):
        return np.fft.irfft2(ft * np.exp(q * s * s), img.shape)
    hp = blur(f, 1.2) - blur(f, 12.0)
    sd = np.sqrt(np.maximum(blur(np.fft.rfft2(hp * hp), 40.0), 0.0))
    return (hp / (sd + 0.5)).astype(np.float32)


_WIN = np.outer(np.hanning(TILE), np.hanning(TILE)).astype(np.float32)


def tile_shift(a, b, reach):
    """(rows, cols, quality) of tile b against a, |shift| <= reach px."""
    a, b = (a - a.mean()) * _WIN, (b - b.mean()) * _WIN
    norm = float(np.sqrt((a * a).sum() * (b * b).sum()))
    if norm <= 0:
        return 0.0, 0.0, 0.0
    c = np.fft.irfft2(np.fft.rfft2(b) * np.fft.rfft2(a).conj(), a.shape)
    c = np.roll(c / norm, (reach + 1, reach + 1), (0, 1))
    c = c[:2 * reach + 3, :2 * reach + 3]
    r, q = np.unravel_index(c[1:-1, 1:-1].argmax(), (2 * reach + 1,) * 2)
    r, q = r + 1, q + 1

    def sub(lo, mid, hi):
        d = lo - 2 * mid + hi
        return 0.0 if d >= 0 else 0.5 * (lo - hi) / d
    return (r - reach - 1 + sub(c[r - 1, q], c[r, q], c[r + 1, q]),
            q - reach - 1 + sub(c[r, q - 1], c[r, q], c[r, q + 1]),
            float(c[r, q]))


def pair_shift(a, b, guess, reach=40, step=192, min_q=0.25):
    """How far the picture moved from a to b (prepared photos): {"d": (rows,
    cols) px at the picture's centre, "n": tiles that agree, "q": their
    quality} or None. guess = the expected shift. The shift differs over the
    picture (perspective, rotation): a plane through the tiles, read at the
    centre."""
    h, w = a.shape
    gr, gc = int(round(guess[0])), int(round(guess[1]))
    pts = []
    for r in range(max(0, -gr), min(h, h - gr) - TILE + 1, step):
        for c in range(max(0, -gc), min(w, w - gc) - TILE + 1, step):
            dr, dc, q = tile_shift(
                a[r:r + TILE, c:c + TILE],
                b[r + gr:r + gr + TILE, c + gc:c + gc + TILE], reach)
            if q >= min_q and max(abs(dr), abs(dc)) < reach:
                pts.append((r + gr / 2.0 + TILE / 2 - h / 2.0,
                            c + gc / 2.0 + TILE / 2 - w / 2.0,
                            gr + dr, gc + dc, q))
    if len(pts) < MIN_TILES:
        return None
    p = np.array(pts)
    keep = np.abs(p[:, 2:4] - np.median(p[:, 2:4], 0)).max(1) < 12
    M = np.c_[np.ones(len(p)), p[:, 0] / 600, p[:, 1] / 800]
    for _ in range(6):
        if keep.sum() < MIN_TILES:
            return None
        k = np.linalg.lstsq(M[keep] * p[keep, 4:5],
                            p[keep, 2:4] * p[keep, 4:5], rcond=None)[0]
        e = np.hypot(*(p[:, 2:4] - M @ k).T)
        keep = e < max(0.3, 3.0 * float(np.median(e[keep])))
    n = int(keep.sum())
    if n < MIN_TILES:
        return None
    return {"d": (float(k[0, 0]), float(k[0, 1])), "n": n,
            "q": float(np.median(p[keep, 4]))}


def first_shift(a, b, px, diagonal):
    """pair_shift without knowing how the module is mounted: every quarter
    turn is tried (px = expected length; diagonal: the row runs at 45 degrees
    to the printer's axes). The best one or None."""
    v = px * 0.5 ** 0.5
    ways = [(v, v), (v, -v), (-v, v), (-v, -v)] if diagonal else \
        [(px, 0), (-px, 0), (0, px), (0, -px)]
    found = [p for p in (pair_shift(a, b, g) for g in ways) if p]
    return max(found, key=lambda p: p["n"] * p["q"]) if found else None


# --- judging one row ---------------------------------------------------------
def _robust(v):
    return 1.4826 * float(np.median(np.abs(v - np.median(v))))


def local(u, v, half=HALF):
    """v minus its running straight line over +-half mm of belt."""
    out = np.empty(len(u))
    for i, a in enumerate(u):
        m = np.abs(u - a) <= half
        k = np.exp(-0.5 * ((u[m] - a) / (half / 2.0)) ** 2)
        M = np.c_[np.ones(int(m.sum())), u[m] - a]
        out[i] = np.linalg.lstsq(M * k[:, None], v[m] * k, rcond=None)[0][0]
    return v - out


def find_spots(u, v, limit, raw=None):
    """At least 2 neighbouring photos beyond limit on the same side (one
    photo between them may be below it): [{"at", "depth" (um), "from",
    "to"}], deepest first. The depth is measured in raw (the track before the
    running line came off, which a spot pulls towards itself: half the depth
    was lost) against the straight line through the belt beside the spot."""
    raw = v if raw is None else raw
    idx = [i for i in range(len(u)) if abs(v[i]) > limit]
    runs = []
    for i in idx:
        if runs and i - runs[-1][-1] <= 2 and v[i] * v[runs[-1][-1]] > 0:
            runs[-1].append(i)
        else:
            runs.append([i])
    out = []
    for r in runs:
        if len(r) < 2 or min(b - a for a, b in zip(r, r[1:])) > 1:
            continue
        lo, hi = float(u[r[0]]), float(u[r[-1]])
        rest = np.abs(v[(u < lo - 15) | (u > hi + 15)])
        if len(rest) and np.abs(v[r]).max() < STAND_OUT * np.percentile(
                rest, 90):
            continue
        at = float(np.average(u[r], weights=np.abs(v[r])))
        # a spot is wider than its part beyond the limit
        side = ((u < lo - 10) | (u > hi + 10)) & (u > lo - HALF) \
            & (u < hi + HALF)
        e = raw[r]
        if side.sum() >= 4:
            M = np.c_[np.ones(len(u)), u - at]
            e = (raw - M @ np.linalg.lstsq(M[side], raw[side],
                                           rcond=None)[0])[r]
        out.append({"at": round(at, 1), "from": round(lo, 1),
                    "to": round(hi, 1),
                    "depth": round(float(e[np.argmax(np.abs(e))]), 1)})
    return sorted(out, key=lambda s: -abs(s["depth"]))


def sine(u, v, period, spots=()):
    """Amplitude (um) of a sine with this period, the spots left out; None
    when fewer than 1.5 turns are left."""
    m = np.ones(len(u), bool)
    for s in spots:
        m &= (u < s["from"] - 10) | (u > s["to"] + 10)
    if m.sum() < 10 or (np.ptp(u[m]) < 1.5 * period):
        return None
    a = 2 * np.pi * u[m] / period
    k = np.linalg.lstsq(np.c_[np.ones(len(a)), np.cos(a), np.sin(a)], v[m],
                        rcond=None)[0]
    return round(float(np.hypot(k[1], k[2])), 1)


def analyse(row, shifts, rev=()):
    """One row's verdict. row: {"motor", "label", "k", "belt", "period"};
    shifts: (rows, cols) px from each photo to the next, None = no match;
    rev: [(photo index, shift from it to the photo of the same spot reached
    from the other side or None)]. Lengths in um of belt."""
    u = np.array(row["belt"], float)
    good = [s for s in shifts if s is not None]
    bad = len(shifts) - len(good)
    out = {"motor": row["motor"], "label": row["label"], "period": row.get(
        "period"), "photos": len(u), "bad": bad, "ok": False, "spots": [],
        "pulley": None, "direction": None, "belt": [round(float(b), 3)
                                                    for b in u]}
    if len(good) < max(10, len(shifts) // 2):
        out["why"] = ("%d of %d photos did not match their neighbour: plate"
                      " empty and clean?" % (bad, len(shifts)))
        return out
    med = np.median(np.array(good), 0)
    pos = np.vstack([[0.0, 0.0], np.cumsum(
        [med if s is None else s for s in shifts], 0)])
    s = (u - u[0]) / row["k"]                       # the head's way, mm
    M = np.c_[np.ones(len(s)), s]
    k = np.linalg.lstsq(M, pos, rcond=None)[0]
    scale = float(np.hypot(*k[1]))                  # px per mm
    t = k[1] / scale
    e = (pos - M @ k) / scale * 1000.0 * row["k"]
    along = e @ t
    v = local(u, along)
    w = local(u, e @ np.array([-t[1], t[0]]))
    noise = _robust(w)
    limit = max(SPOT_MIN, SPOT_NOISE * noise)
    spots = find_spots(u, v, limit, along)
    plain = np.ones(len(u), bool)
    for x in spots:
        plain &= (u < x["from"] - 15) | (u > x["to"] + 15)
    d = [float(np.dot(r, t)) / scale * 1000.0 * row["k"]
         for _, r in rev if r is not None]
    out.update(px_mm=round(scale, 2), noise=round(noise, 1),
               limit=round(limit, 1), spots=spots,
               even=round(float(np.abs(v[plain]).max()), 1)
               if plain.any() else None,
               v=[round(float(x), 1) for x in v],
               w=[round(float(x), 1) for x in w])
    if row.get("period"):
        out["pulley"] = sine(u, v, float(row["period"]), spots)
    if len(d) >= 3:
        out["direction"] = {"um": round(float(np.median(d)), 1),
                            "scatter": round(_robust(np.array(d)), 1),
                            "n": len(d)}
    if noise > NOISE_MAX:
        out["why"] = ("the noise is %.3f mm (%.3f at most): too little"
                      " texture on this plate, or something is loose" % (
                          noise / 1000.0, NOISE_MAX / 1000.0))
    elif bad > BAD_MAX * len(shifts):
        out["why"] = ("%d of %d photos did not match their neighbour: plate"
                      " empty and clean?" % (bad, len(shifts)))
    else:
        out["ok"] = True
    return out


def compare(res, prev):
    """The earlier run of the same motor against this one: {"date", "same",
    "rms", "max", "at"} (um), None when they can't be compared (no verdict,
    another belt range)."""
    if not (prev and prev.get("ok") and res.get("ok")
            and prev.get("label") == res["label"]):
        return None
    u, v = np.array(res["belt"]), np.array(res["v"])
    pu, pv = np.array(prev["belt"]), np.array(prev["v"])
    m = (u >= pu[0]) & (u <= pu[-1])
    if m.sum() < 0.6 * len(u):
        return None
    d = v[m] - np.interp(u[m], pu, pv)
    i = int(np.argmax(np.abs(d)))
    rms = float(np.sqrt((d ** 2).mean()))
    # a spot that came or went is a small part of the row: the rms alone
    # would call it the same
    gone = find_spots(u[m], d, max(res["limit"], prev["limit"]))
    return {"date": prev.get("date", "?"), "rms": round(rms, 1),
            "same": not gone and rms <= max(
                SAME, 2.0 * max(res["noise"], prev["noise"])),
            "max": round(float(d[i]), 1), "at": round(float(u[m][i]), 1)}


def line(res):
    """The console line of one motor."""
    head = "XY check motor %s: " % (res["motor"],)
    if not res["ok"]:
        return head + "no verdict: " + res["why"]
    s = res["spots"]
    if s:
        what = "%d spot%s, %s (belt: look there and at every idler it" \
            " passes)" % (len(s), "" if len(s) == 1 else "s", ", ".join(
                "%.2f mm at %s %.0f" % (abs(x["depth"]) / 1000.0,
                                        res["label"], x["at"])
                for x in s[:3]))
        if res.get("even"):
            what += ", elsewhere even within %.3f mm" % (
                res["even"] / 1000.0,)
    else:
        what = "no bad spot, even within %.3f mm" % (res["even"] / 1000.0,)
    out = [what]
    if res["pulley"] is not None:
        out.append("pulley %.3f mm: %s" % (
            res["pulley"] / 1000.0, "fine" if res["pulley"] < PULLEY_MARK
            else "runs out of true, or its teeth hold dirt"))
    if res["direction"]:
        out.append("other direction %.2f mm" % (
            abs(res["direction"]["um"]) / 1000.0,))
    out.append("noise %.3f mm" % (res["noise"] / 1000.0,))
    c = res.get("before")
    if c:
        out.append("same as on %s" % (c["date"],) if c["same"] else
                   "changed since %s by up to %.2f mm at %s %.0f" % (
                       c["date"], abs(c["max"]) / 1000.0, res["label"],
                       c["at"]))
    return head + "; ".join(out)


# --- the page ----------------------------------------------------------------
def _nice(v):
    for s in (10, 20, 25, 50, 100, 200, 500, 1000):
        if v / s <= 4:
            return s
    return 2000


def _chart(res, prev):
    """SVG: the deviation along the belt, the earlier run in grey."""
    W, H, L, R, T, B = 860, 300, 54, 14, 18, 40
    u, v = res["belt"], res["v"]
    old = [(a, b) for a, b in zip(prev["belt"], prev["v"])
           if u[0] <= a <= u[-1]] if prev and prev.get("v") else []
    top = max([abs(x) for x in v] + [abs(b) for _, b in old]
              + [1.3 * res["limit"]]) * 1.12
    st = _nice(top)

    def x(a):
        return L + (a - u[0]) / (u[-1] - u[0]) * (W - L - R)

    def y(b):
        return T + (top - b) / (2 * top) * (H - T - B)
    o = ['<svg viewBox="0 0 %d %d" role="img" aria-label="Deviation along the'
         ' belt, motor %s">' % (W, H, html.escape(res["motor"]))]
    o.append('<rect class="band" x="%.1f" y="%.1f" width="%.1f" height='
             '"%.1f"/>' % (L, y(res["limit"]), W - L - R,
                           y(-res["limit"]) - y(res["limit"])))
    g = -int(top // st) * st
    while g <= top:
        o.append('<line class="%s" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/><text'
                 ' x="%d" y="%.1f" text-anchor="end">%.2f</text>' % (
                     "zero" if g == 0 else "grid", L, W - R, y(g), y(g),
                     L - 6, y(g) + 4, g / 1000.0))
        g += st
    a = 50 * int(-(-u[0] // 50))
    while a <= u[-1]:
        o.append('<text x="%.1f" y="%d" text-anchor="middle">%d</text>' % (
            x(a), H - B + 18, a))
        a += 50
    o.append('<text x="%.1f" y="%d" text-anchor="middle">%s (mm)</text>' % (
        (L + W - R) / 2.0, H - 5, html.escape(res["label"])))

    def path(pts):
        return "M" + "L".join("%.1f %.1f" % (x(p), y(q)) for p, q in pts)
    if len(old) > 1:
        o.append('<path class="old" d="%s"/>' % (path(old),))
    o.append('<path class="now" d="%s"/>' % (path(zip(u, v)),))
    for s in res["spots"][:3]:
        i = min(range(len(u)), key=lambda j: (
            not s["from"] <= u[j] <= s["to"], -abs(v[j])))
        o.append('<circle class="spot" cx="%.1f" cy="%.1f" r="5"/><text class='
                 '"name" x="%.1f" y="%.1f">%s %.0f: %.2f mm</text>' % (
                     x(u[i]), y(v[i]), min(x(u[i]) + 10, W - 150),
                     y(v[i]) + 4, html.escape(res["label"]), s["at"],
                     abs(s["depth"]) / 1000.0))
    for p, q in zip(u, v):              # tooltips
        o.append('<circle class="hit" cx="%.1f" cy="%.1f" r="7"><title>%s'
                 ' %.0f: %+.3f mm</title></circle>' % (
                     x(p), y(q), html.escape(res["label"]), p, q / 1000.0))
    return "".join(o) + "</svg>"


_CSS = """:root{color-scheme:light dark;--bg:#fcfcfb;--ink:#0b0b0b;--dim:#52514e;
--grid:#e1e0d9;--now:#2a78d6;--old:#a5a49c;--spot:#d03b3b;--band:#f0efec}
@media (prefers-color-scheme:dark){:root{--bg:#1a1a19;--ink:#fff;--dim:#c3c2b7;
--grid:#2c2c2a;--now:#3987e5;--old:#7a7972;--band:#242422}}
body{font:15px/1.5 system-ui,sans-serif;background:var(--bg);color:var(--ink);
max-width:900px;margin:24px auto;padding:0 16px}
svg{width:100%;height:auto}text{fill:var(--dim);font-size:12px}
.name{fill:var(--ink);font-weight:600}.grid{stroke:var(--grid)}
.zero{stroke:var(--dim)}.band{fill:var(--band)}
.now,.old{fill:none;stroke:var(--now);stroke-width:2;stroke-linejoin:round}
.old{stroke:var(--old)}.spot{fill:none;stroke:var(--spot);stroke-width:2.5}
.hit{fill:transparent}.key{color:var(--dim)}
.key i{display:inline-block;width:18px;height:3px;margin:0 6px 3px 12px}
"""


def page(run, prevs):
    """The HTML page of a run: {"date", "results"}; prevs: {motor: the
    earlier result it was compared with}."""
    out = []
    for r in run["results"]:
        p = prevs.get(r["motor"])
        out.append("<h2>Motor %s (%s)</h2><p>%s</p>" % (
            html.escape(r["motor"]), html.escape(r.get("stepper") or ""),
            html.escape(line(r))))
        if not r.get("v"):
            continue
        key = '<i style="background:var(--now)"></i>this run'
        if p and p.get("v"):
            key += '<i style="background:var(--old)"></i>%s' % (
                html.escape(str(p.get("date", "before"))),)
        out.append('<p class="key">Deviation in mm of belt%s</p>%s' % (
            key, _chart(r, p)))
    return """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width"><title>XY check %s</title>
<style>%s</style></head><body><h1>XY check %s</h1>%s
<h2>What it means</h2><ul>
<li><b>Spot</b>: the motor turns evenly there but the head doesn't follow: dirt
or damage on the belt, or an idler. The number is the motor's position: move the
head to a place with the same number and mark the belt at the motor pulley and
at the idlers. On a CoreXY printer motor A stands at X+Y, motor B at X-Y, and
the head is off by half of the value in X and half in Y. The depth is measured
from the belt on both sides of the spot, so it is more than the curve shows: the
curve has slow changes taken out.</li>
<li><b>Pulley</b>: an error that comes back with every turn of the motor.</li>
<li><b>Other direction</b>: where the head stops when it arrives from the other
side. Belt tension, friction and play make it; there is no limit for it yet.</li>
<li>The grey band is what counts as normal. All limits come from one printer
(K1 Max) and are provisional. Not measured: scale, skew, slow changes over more
than about 90 mm.</li>
<li>A test box on that printer showed no visible flaw from a 0.09 mm spot: look
at your prints before you change parts.</li></ul></body></html>""" % (
        html.escape(run["date"]), _CSS, html.escape(run["date"]),
        "".join(out))


# --- the running job ---------------------------------------------------------
class Job:
    """One LIDAR_XY_CHECK: the photos come in while the head moves on, a
    worker thread matches each with its neighbour. rows: analyse()'s dicts
    plus "step" (mm of the head between two photos)."""

    def __init__(self, name, rows, diagonal, loader=load):
        self.name, self.rows, self.diagonal = name, rows, diagonal
        self.loader = loader
        self.tests = {}                 # exposure -> {0: path, 1: path}
        self.files = {}                 # (row, index) -> path
        self.shifts = [[None] * (len(r["belt"]) - 1) for r in rows]
        self.rev = [[] for _ in rows]
        self.error = None
        self._vec = [None] * len(rows)  # px of one step, once known
        self._last = (None, None)       # (key, prepared photo)
        self._q = queue.Queue()
        threading.Thread(target=self._work, daemon=True).start()

    def _px(self, row):
        return self.rows[row]["step"] / MM_PX

    def test(self, exposure, n, path):
        """Test photo n (0, 1: one step apart) at an exposure."""
        self.tests.setdefault(exposure, {})[n] = path

    def exposure(self):
        """The first tested exposure whose two photos match well: {"exposure",
        "q", "tiles"}; ValueError when none does."""
        best = None
        for e, paths in self.tests.items():
            if 0 not in paths or 1 not in paths:
                continue
            a, b = (prepare(self.loader(paths[n])) for n in (0, 1))
            m = first_shift(a, b, self._px(0), self.diagonal)
            if m and (best is None or m["q"] > best["q"]):
                best = {"exposure": e, "q": round(m["q"], 2), "tiles": m["n"]}
            if m and m["q"] >= GOOD_Q and m["n"] >= GOOD_TILES:
                return {"exposure": e, "q": round(m["q"], 2),
                        "tiles": m["n"]}
        raise ValueError("too little texture on this plate for the camera (%s)"
                         % ("no match at all" if best is None else
                            "best match %.2f with %d tiles at exposure %d, %.2f"
                            " with %d needed" % (
                                best["q"], best["tiles"], best["exposure"],
                                GOOD_Q, GOOD_TILES)))

    def add(self, row, kind, i, path):
        """A photo of the row: kind "fwd" (in order) or "rev" (the same spot
        from the other side)."""
        if not (0 <= row < len(self.rows)
                and 0 <= i < len(self.rows[row]["belt"])
                and kind in ("fwd", "rev")):
            raise ValueError("no such photo in this job")
        if kind == "fwd":
            self.files[row, i] = path
        self._q.put((row, kind, i, path))

    def _get(self, row, i):
        if self._last[0] != (row, i):
            self._last = ((row, i), prepare(self.loader(self.files[row, i])))
        return self._last[1]

    def _match(self, row, kind, i, path):
        if kind == "rev":
            m = pair_shift(prepare(self.loader(self.files[row, i])),
                           prepare(self.loader(path)), (0.0, 0.0))
            self.rev[row].append((i, m and m["d"]))
            return
        if i == 0 or (row, i - 1) not in self.files:
            return
        a, b = self._get(row, i - 1), prepare(self.loader(path))
        self._last = ((row, i), b)
        if self._vec[row] is None:
            m = first_shift(a, b, self._px(row), self.diagonal)
        else:
            m = pair_shift(a, b, self._vec[row])
        if m:
            self.shifts[row][i - 1] = m["d"]
            if self._vec[row] is None and m["n"] >= GOOD_TILES:
                self._vec[row] = m["d"]

    def _work(self):
        while True:
            item = self._q.get()
            try:
                if item is None:
                    return
                if self.error is None:
                    self._match(*item)
            except Exception as e:      # reported by the next request
                self.error = "%s: %s" % (type(e).__name__, e)
            finally:
                self._q.task_done()

    def waiting(self):
        return self._q.unfinished_tasks

    def close(self):
        self._q.put(None)

    def finish(self):
        """All photos matched -> the rows' verdicts. Blocks."""
        self._q.join()
        self.close()
        if self.error:
            raise ValueError(self.error)
        return [dict(analyse(r, self.shifts[n], self.rev[n]),
                     stepper=r.get("stepper"))
                for n, r in enumerate(self.rows)]
